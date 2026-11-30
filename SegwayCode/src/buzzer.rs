// Buzzer: a passive piezo on core 0 that plays a short tune for each event, so the robot can
// say what it is doing without the web page.
//
// Events come from two places, and neither involves the control core:
//   - `notify(Signal)`, for core 0 code (boot, WiFi). Sets a bit in an atomic, never blocks.
//   - the buzzer thread itself, watching SHARED.status (calibration done, mode changes) and
//     SHARED.link (server link up/lost), the same state the control core publishes anyway.
//
//   Signal       when                                      tune
//   Boot         firmware started                          rising C-E-G-C arpeggio
//   Ready        gyro calibrated, the robot may be moved   two short high beeps
//   WifiUp       WiFi connected                            two notes up
//   WifiLost     WiFi dropped                              two notes down
//   ServerUp     first successful exchange with the server three quick notes up
//   ServerLost   no exchange for BUZZER_LINK_LOST_MS       three quick notes down
//   Armed        enabled, waiting to be lifted upright     one medium beep
//   Balancing    balancing started                         two quick high notes up
//   Disabled     motors switched off from the web page     one low beep
//   Fallen       tipped over, motors off                   slow falling "wah-wah", repeats
//   Fault        IMU or motor failure, latched             high-low siren, repeats
//
// Fallen and Fault repeat every BUZZER_ALARM_REPEAT until the mode changes.
//
// The tone is an LEDC PWM (timer 1, channel 2; the motors use timer 0) at 50 % duty, its
// frequency set per note. A broken buzzer only logs: it must never stop the robot.

use std::sync::atomic::{AtomicU32, Ordering};
use std::thread;
use std::time::{Duration, Instant};

use esp_idf_svc::hal::cpu::{self, Core};
use esp_idf_svc::hal::gpio::AnyOutputPin;
use esp_idf_svc::hal::ledc::config::{Resolution, TimerConfig};
use esp_idf_svc::hal::ledc::{CHANNEL2, LedcDriver, LedcTimerDriver, LowSpeed, TIMER1};
use esp_idf_svc::hal::units::Hertz;
use esp_idf_svc::sys::EspError;

use crate::config::{
    BUZZER_ALARM_REPEAT, BUZZER_ENABLED, BUZZER_LINK_LOST_MS, BUZZER_POLL, BUZZER_PRIORITY,
    BUZZER_STACK, BUZZER_VOLUME,
};
use crate::rtos;
use crate::shared::{Mode, SHARED};

/// The peripherals the buzzer owns. Filled in by the PIN BLOCK in main.rs.
pub struct BuzzerHw {
    pub timer: TIMER1<'static>,
    pub channel: CHANNEL2<'static>,
    pub pin: AnyOutputPin<'static>,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Signal {
    Boot,
    Ready,
    WifiUp,
    WifiLost,
    ServerUp,
    ServerLost,
    Armed,
    Balancing,
    Disabled,
    Fallen,
    Fault,
}

/// Order pending signals are played in: alarms first, then the rest as they would happen.
const ORDER: [Signal; 11] = [
    Signal::Fault,
    Signal::Fallen,
    Signal::Boot,
    Signal::Ready,
    Signal::WifiUp,
    Signal::WifiLost,
    Signal::ServerUp,
    Signal::ServerLost,
    Signal::Armed,
    Signal::Balancing,
    Signal::Disabled,
];

/// Signals waiting to be played, one bit per `Signal`.
static PENDING: AtomicU32 = AtomicU32::new(0);

/// Queue a signal. Never blocks; a signal already waiting is played once.
pub fn notify(signal: Signal) {
    PENDING.fetch_or(1 << signal as u32, Ordering::Relaxed);
}

/// (Hz, ms); 0 Hz is a rest.
type Note = (u32, u64);

// Note frequencies, Hz
const D4: u32 = 294;
const G4: u32 = 392;
const C5: u32 = 523;
const D5: u32 = 587;
const E5: u32 = 659;
const G5: u32 = 784;
const A5: u32 = 880;
const B5: u32 = 988;
const C6: u32 = 1047;
const D6: u32 = 1175;
const E6: u32 = 1319;
const G6: u32 = 1568;

fn tune(signal: Signal) -> &'static [Note] {
    match signal {
        Signal::Boot => &[(C5, 100), (E5, 100), (G5, 100), (C6, 200)],
        Signal::Ready => &[(A5, 80), (0, 80), (A5, 80)],
        Signal::WifiUp => &[(E5, 120), (A5, 160)],
        Signal::WifiLost => &[(A5, 120), (E5, 160)],
        Signal::ServerUp => &[(G5, 80), (B5, 80), (D6, 140)],
        Signal::ServerLost => &[(D6, 80), (B5, 80), (G5, 140)],
        Signal::Armed => &[(C6, 150)],
        Signal::Balancing => &[(E6, 70), (G6, 120)],
        Signal::Disabled => &[(C5, 200)],
        Signal::Fallen => &[(G4, 300), (D4, 500)],
        Signal::Fault => &[
            (A5, 150),
            (D5, 150),
            (A5, 150),
            (D5, 150),
            (A5, 150),
            (D5, 150),
        ],
    }
}

/// Silence after every note, so repeated notes are heard as separate beeps.
const GAP: Duration = Duration::from_millis(15);

/// Start the buzzer thread on core 0. Errors are only logged: the robot runs without it.
pub fn spawn(hw: BuzzerHw) {
    if !BUZZER_ENABLED {
        return;
    }
    let spawned = rtos::spawn_pinned(
        c"buzzer",
        Core::Core0,
        BUZZER_PRIORITY,
        BUZZER_STACK,
        move || {
            log::info!("Buzzer running on {:?}", cpu::core());
            match Player::new(hw) {
                Ok(player) => run(player),
                Err(e) => log::error!("Buzzer setup failed, no sounds: {e:?}"),
            }
        },
    );
    if let Err(e) = spawned {
        log::error!("Buzzer thread failed to start, no sounds: {e:?}");
    }
}

fn run(mut player: Player) {
    let mut watch = Watch::new();
    loop {
        watch.poll();
        let pending = PENDING.swap(0, Ordering::Relaxed);
        for signal in ORDER {
            if pending & (1 << signal as u32) != 0 {
                log::info!("Buzzer: {signal:?}");
                player.play(tune(signal));
            }
        }
        thread::sleep(BUZZER_POLL);
    }
}

/// Turns changes in the control core's status and the server link into signals.
struct Watch {
    mode: Mode,
    link_up: bool,
    /// When the current alarm (Fallen/Fault) was last raised.
    last_alarm: Instant,
}

impl Watch {
    fn new() -> Self {
        Self {
            mode: Mode::Calibrating,
            link_up: false,
            last_alarm: Instant::now(),
        }
    }

    fn poll(&mut self) {
        let link_up = SHARED.link.is_alive(BUZZER_LINK_LOST_MS);
        if link_up != self.link_up {
            notify(if link_up {
                Signal::ServerUp
            } else {
                Signal::ServerLost
            });
            self.link_up = link_up;
        }

        let mode = SHARED.status.read().mode;
        if mode != self.mode {
            let signal = match (self.mode, mode) {
                // Leaving calibration: the gyro bias is measured, the robot may be moved
                (Mode::Calibrating, Mode::Disabled) => Some(Signal::Ready),
                (Mode::Calibrating, _) => {
                    notify(Signal::Ready);
                    signal_for(mode)
                }
                _ => signal_for(mode),
            };
            if let Some(signal) = signal {
                notify(signal);
            }
            self.mode = mode;
            self.last_alarm = Instant::now();
        } else if matches!(mode, Mode::Fallen | Mode::Fault)
            && self.last_alarm.elapsed() >= BUZZER_ALARM_REPEAT
        {
            notify(signal_for(mode).unwrap_or(Signal::Fault));
            self.last_alarm = Instant::now();
        }
    }
}

fn signal_for(mode: Mode) -> Option<Signal> {
    match mode {
        Mode::Calibrating => None,
        Mode::Disabled => Some(Signal::Disabled),
        Mode::Armed => Some(Signal::Armed),
        Mode::Balancing => Some(Signal::Balancing),
        Mode::Fallen => Some(Signal::Fallen),
        Mode::Fault => Some(Signal::Fault),
    }
}

/// Square wave on the buzzer pin.
struct Player {
    timer: LedcTimerDriver<'static, LowSpeed>,
    pwm: LedcDriver<'static>,
    on_duty: u32,
    /// Only the first error is logged, a broken buzzer would otherwise flood the console.
    failed: bool,
}

impl Player {
    fn new(hw: BuzzerHw) -> Result<Self, EspError> {
        // 10 bits from the 80 MHz clock covers about 80 Hz..78 kHz
        let timer = LedcTimerDriver::new(
            hw.timer,
            &TimerConfig::new()
                .frequency(Hertz(2000))
                .resolution(Resolution::Bits10),
        )?;
        // Starts at duty 0: silent
        let pwm = LedcDriver::new(hw.channel, &timer, hw.pin)?;
        let on_duty = (pwm.get_max_duty() as f32 * BUZZER_VOLUME.clamp(0.0, 0.5)) as u32;
        Ok(Self {
            timer,
            pwm,
            on_duty,
            failed: false,
        })
    }

    fn play(&mut self, notes: &[Note]) {
        for &(hz, ms) in notes {
            let result = if hz == 0 {
                self.pwm.set_duty(0)
            } else {
                self.timer
                    .set_frequency(Hertz(hz))
                    .and_then(|()| self.pwm.set_duty(self.on_duty))
            };
            if let Err(e) = result {
                if !self.failed {
                    log::error!("Buzzer: {e:?}");
                    self.failed = true;
                }
            }
            thread::sleep(Duration::from_millis(ms));
            let _ = self.pwm.set_duty(0);
            thread::sleep(GAP);
        }
    }
}
