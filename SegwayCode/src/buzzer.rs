// Buzzer: a passive piezo on core 0. It plays a short tune for each status event, so the robot
// can say what it is doing without the web page, and the notes and melodies sent from the
// server's /piano page (comm::sound).
//
// Status events come from two places, and neither involves the control core:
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
// Fallen and Fault repeat every BUZZER_ALARM_REPEAT until the mode changes, and cut off any
// music. The other tunes wait until the music is idle (music.rs decides what sounds when).
//
// The tone is an LEDC PWM (timer 1, channel 2; the motors use timer 0) at 50 % duty, its
// frequency set per note, so one note at a time: chords are played as an arpeggio (music.rs,
// PIANO_ARP_MS). A broken buzzer only logs: it must never
// stop the robot.

use std::sync::atomic::{AtomicU32, Ordering};
use std::sync::mpsc::{Receiver, RecvTimeoutError};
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
    BUZZER_STACK, BUZZER_VOLUME, PIANO_ARP_MS, PIANO_IDLE_MS, PIANO_JITTER_MS, PIANO_MAX_NOTE_MS,
    PIANO_RESYNC_MS,
};
use crate::music::{Limits, Music, Note, Sequencer};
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

/// Cut off the music and play at once.
const ALARMS: [Signal; 2] = [Signal::Fault, Signal::Fallen];
/// The others, played one at a time in this order once the music is idle.
const ORDER: [Signal; 9] = [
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

const fn bit(signal: Signal) -> u32 {
    1 << signal as u32
}

/// Queue a signal. Never blocks; a signal already waiting is played once.
pub fn notify(signal: Signal) {
    PENDING.fetch_or(bit(signal), Ordering::Relaxed);
}

// Note frequencies, Hz
const D4: u16 = 294;
const G4: u16 = 392;
const C5: u16 = 523;
const D5: u16 = 587;
const E5: u16 = 659;
const G5: u16 = 784;
const A5: u16 = 880;
const B5: u16 = 988;
const C6: u16 = 1047;
const D6: u16 = 1175;
const E6: u16 = 1319;
const G6: u16 = 1568;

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

/// Silence after every status tune note, so repeated notes are heard as separate beeps.
const GAP_MS: u64 = 15;

const LIMITS: Limits = Limits {
    jitter_ms: PIANO_JITTER_MS,
    max_note_ms: PIANO_MAX_NOTE_MS,
    resync_ms: PIANO_RESYNC_MS,
    idle_ms: PIANO_IDLE_MS,
    arp_ms: PIANO_ARP_MS,
};

/// Start the buzzer thread on core 0, playing status tunes and the `music` from comm::sound.
/// Errors are only logged: the robot runs without it.
pub fn spawn(hw: BuzzerHw, music: Receiver<Music>) {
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
                Ok(player) => run(player, music),
                Err(e) => log::error!("Buzzer setup failed, no sounds: {e:?}"),
            }
        },
    );
    if let Err(e) = spawned {
        log::error!("Buzzer thread failed to start, no sounds: {e:?}");
    }
}

fn run(mut player: Player, music: Receiver<Music>) {
    let start = Instant::now();
    let now = || start.elapsed().as_millis() as u64;
    let poll_ms = BUZZER_POLL.as_millis() as u64;
    let mut sequencer = Sequencer::new(LIMITS);
    let mut watch = Watch::new();
    let mut next_watch = 0;
    // False once comm::sound is gone: then only status tunes play
    let mut listening = true;

    loop {
        let t = now();
        if t >= next_watch {
            watch.poll();
            next_watch = t + poll_ms;
        }
        start_signal(&mut sequencer, t);
        let (hz, next) = sequencer.tick(t);
        player.set(hz);

        // Sleep until the sound changes, a message comes or the next status check
        let until = next.map_or(next_watch, |n| n.min(next_watch));
        let wait = Duration::from_millis(until.saturating_sub(t).max(1));
        if listening {
            match music.recv_timeout(wait) {
                Ok(m) => {
                    if let Music::Melody(steps) = &m {
                        log::info!("Buzzer: melody, {} steps", steps.len());
                    }
                    sequencer.music(m, now());
                }
                Err(RecvTimeoutError::Timeout) => {}
                Err(RecvTimeoutError::Disconnected) => listening = false,
            }
        } else {
            thread::sleep(wait);
        }
    }
}

/// Start the most urgent pending status tune, if it may play now.
fn start_signal(sequencer: &mut Sequencer, now: u64) {
    let pending = PENDING.load(Ordering::Relaxed);
    if pending == 0 {
        return;
    }
    let first = |list: &[Signal]| list.iter().copied().find(|&s| pending & bit(s) != 0);
    if let Some(alarm) = first(&ALARMS) {
        PENDING.fetch_and(!bit(alarm), Ordering::Relaxed);
        log::info!("Buzzer: {alarm:?}");
        sequencer.alarm(tune(alarm), GAP_MS, now);
    } else if sequencer.ready_for_signal(now)
        && let Some(signal) = first(&ORDER)
    {
        PENDING.fetch_and(!bit(signal), Ordering::Relaxed);
        log::info!("Buzzer: {signal:?}");
        sequencer.tune(tune(signal), GAP_MS, now);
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

/// The LEDC timer can't divide its clock down much below this.
const MIN_TONE_HZ: u32 = 80;

/// Square wave on the buzzer pin.
struct Player {
    timer: LedcTimerDriver<'static, LowSpeed>,
    pwm: LedcDriver<'static>,
    on_duty: u32,
    /// What it is playing now, None = silent.
    current: Option<u16>,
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
            current: None,
            failed: false,
        })
    }

    /// Sound `hz` (None = silence). Only touches the hardware when it changes.
    fn set(&mut self, hz: Option<u16>) {
        if hz == self.current {
            return;
        }
        self.current = hz;
        let result = match hz {
            None => self.pwm.set_duty(0),
            Some(hz) => {
                // Too low for the timer: an octave up sounds like the same note
                let mut hz = hz.max(1) as u32;
                while hz < MIN_TONE_HZ {
                    hz *= 2;
                }
                self.timer
                    .set_frequency(Hertz(hz))
                    .and_then(|()| self.pwm.set_duty(self.on_duty))
            }
        };
        if let Err(e) = result
            && !self.failed
        {
            log::error!("Buzzer: {e:?}");
            self.failed = true;
        }
    }
}
