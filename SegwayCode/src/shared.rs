// Everything the two cores share, and the only way they talk to each other.
//
//   core 0 (networking)                         core 1 (control)
//   setpoints::run  --SHARED.commands------->   reads the latest Command every tick
//   setpoints::run  --SHARED.lqr------------>   LQR gains, designed on core 0 from the tuning
//   any HTTP success --SHARED.link---------->   decides if the commands are still fresh
//   telemetry::run  <--SHARED.status---------   once-per-second summary (for logging on core 0)
//   telemetry::run  <--mpsc::sync_channel----   Telemetry samples (created in main.rs)
//   comm::leds      <--SHARED.wall-----------   latest validated ToF wall distance (LED modes)
//
// Rule: nothing here may block the control loop. It only uses try_lock / atomics / try_send.

use std::sync::atomic::{AtomicU32, Ordering};
use std::sync::{Mutex, PoisonError, TryLockError};

use serde::{Deserialize, Deserializer, Serialize};

use crate::control::lqr::{Gains, Tuning};
use crate::control::wall::WallResult;
use crate::rtos;

pub static SHARED: Shared = Shared {
    commands: Mailbox::new(Command::OFF),
    lqr: Mailbox::new(Gains::NONE),
    status: Mailbox::new(Status::BOOT),
    link: Link::new(),
    wall: WallReading::new(),
};

pub struct Shared {
    /// Written by core 0 when the server sends a new command, read by core 1 every tick.
    pub commands: Mailbox<Command>,
    /// LQR gains for the current tuning. Written by core 0 at boot and whenever the server's
    /// tuning changes (the Riccati solver takes milliseconds of f64 math, too slow for the
    /// control tick), read by core 1 every tick.
    pub lqr: Mailbox<Gains>,
    /// Written by core 1 about once per second and on mode changes, read by core 0.
    pub status: Mailbox<Status>,
    /// Core 0 marks every successful exchange with the server.
    pub link: Link,
    /// Core 1 stores every validated ToF wall distance, core 0 shows it on the LED strip.
    pub wall: WallReading,
}

// ---------------------------------------------------------------------------------------------
// Messages
// ---------------------------------------------------------------------------------------------

/// What the server wants the robot to do. Body of `GET /device/segway`.
/// Missing fields default to zero/false, so the server can grow this one field at a time.
#[derive(Debug, Clone, Copy, PartialEq, Deserialize)]
#[serde(default)]
pub struct Command {
    /// Increases on every change on the server, used for the long-poll.
    pub version: u64,
    /// Motors may run. Turning this off always stops them (the robot will fall).
    pub enabled: bool,
    /// Pitch that counts as upright (center of mass not above the axle, IMU not level). Kept
    /// when the link to the server is lost.
    #[serde(deserialize_with = "f32_via_f64")]
    pub trim_deg: f32,
    /// Driving: forward speed (+) or backward (-). Zeroed when the link is lost.
    #[serde(deserialize_with = "f32_via_f64")]
    pub speed_mps: f32,
    /// Driving: turn rate, positive turns left. Zeroed when the link is lost.
    #[serde(deserialize_with = "f32_via_f64")]
    pub yaw_rate_dps: f32,
    /// LQR weights, the gains are designed from them on core 0.
    pub lqr: Tuning,
    /// Whether the controller's Kalman filter uses the ToF wall distance for position. Off, the
    /// position is dead-reckoned; the ToF is still measured and sent in the telemetry. Missing
    /// means on.
    pub use_tof: bool,
}

impl Command {
    pub const OFF: Self = Self {
        version: 0,
        enabled: false,
        trim_deg: 0.0,
        speed_mps: 0.0,
        yaw_rate_dps: 0.0,
        lqr: Tuning::DEFAULT,
        use_tof: true,
    };
}

impl Default for Command {
    /// What missing JSON fields default to: off, with the ToF in use.
    fn default() -> Self {
        Self::OFF
    }
}

/// The control loop's safety state.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum Mode {
    /// Measuring the gyro bias at startup, keep the robot still.
    Calibrating,
    /// `enabled` is off, motors in standby.
    Disabled,
    /// Enabled, waiting to be lifted to within ENGAGE_DEG of upright.
    Armed,
    Balancing,
    /// Tipped past FALL_DEG, motors off. Lift it upright again to re-engage.
    Fallen,
    /// IMU stopped answering or a motor write failed. Latched until `enabled` is turned off.
    Fault,
}

/// One control tick, sent to the server for plotting and offline analysis.
/// Body of `POST /device/telemetry` is `{"samples": [Telemetry, ...]}`.
#[derive(Debug, Clone, Copy, Serialize)]
pub struct Telemetry {
    /// Microseconds since boot, when the IMU sample was read.
    pub t_us: i64,
    pub mode: Mode,
    pub pitch_deg: f32,
    pub pitch_rate_dps: f32,
    pub yaw_rate_dps: f32,
    /// Heading: the yaw rate integrated every tick since boot, positive = turned left. Not
    /// wrapped, so turns add up; drifts slowly with the gyro bias.
    pub yaw_deg: f32,
    /// The trim: the pitch that counts as upright.
    pub target_deg: f32,
    /// Duty actually sent to the motors, -1..1.
    pub u_left: f32,
    pub u_right: f32,
    /// Raw sensor-frame readings (g and deg/s, gyro bias not removed), for EKF work later.
    pub accel: [f32; 3],
    pub gyro: [f32; 3],
    /// Time the control code took this tick.
    pub loop_us: u16,
    /// Measured control loop rate (= IMU sample rate) since the previous telemetry sample.
    pub rate_hz: f32,
    /// Telemetry samples dropped just before this one because the uploader was behind.
    pub dropped: u16,
    /// Whether the commands were fresh (see LINK_TIMEOUT_MS).
    pub link_ok: bool,
    /// Version of the Command acted on this tick, so the server can tell when a change arrived.
    pub cmd_version: u64,
    /// Whether the controller used the ToF (Command::use_tof).
    pub use_tof: bool,

    // Latest ToF wall measurement (control/wall.rs). Repeats until the next one arrives
    // (~40 Hz vs 50 Hz telemetry): a new one has a new `tof_t_us`.
    /// Middle of the measurement window, microseconds since boot. 0 = none yet.
    pub tof_t_us: i64,
    /// Raw range of the target used (or the nearest one if none qualified).
    pub tof_range_mm: Option<i16>,
    /// ST range status of that target, 0 = valid, 255 = none.
    pub tof_status: u8,
    pub tof_sigma_mm: f32,
    pub tof_signal_mcps: f32,
    /// Mean pitch during the measurement, used for the correction.
    pub tof_pitch_deg: f32,
    /// Horizontal distance from the wheel axle to the wall. None (null) when rejected.
    pub tof_x_m: Option<f32>,
    /// "valid" or why the measurement was rejected.
    pub tof_result: WallResult,

    // The controller's Kalman filter and reference (null while not balancing).
    /// Axle position since balancing started, m.
    pub kf_x_m: Option<f32>,
    pub kf_v_mps: Option<f32>,
    /// Pitch relative to the trim.
    pub kf_pitch_deg: Option<f32>,
    /// Wall position along the ToF axis in the same frame as kf_x_m, once the ToF pinned it.
    pub kf_wall_m: Option<f32>,
    /// Where the driving command wants the robot.
    pub ref_x_m: Option<f32>,
    pub ref_v_mps: Option<f32>,
}

/// Control loop health, logged by core 0 so the control thread never waits on the console.
#[derive(Debug, Clone, Copy)]
pub struct Status {
    pub mode: Mode,
    pub pitch_deg: f32,
    /// Shortest and longest time between IMU samples during the last period.
    pub dt_min_us: u32,
    pub dt_max_us: u32,
    /// Longest time the control code took during the last period.
    pub loop_max_us: u32,
    /// Totals since boot.
    pub imu_errors: u32,
    pub telemetry_dropped: u32,
    pub link_ok: bool,
    /// ToF sensor running, measurements per second and the share accepted as wall distance,
    /// during the last period.
    pub tof_up: bool,
    pub tof_hz: f32,
    pub tof_valid_pct: u8,
}

impl Status {
    pub const BOOT: Self = Self {
        mode: Mode::Calibrating,
        pitch_deg: 0.0,
        dt_min_us: 0,
        dt_max_us: 0,
        loop_max_us: 0,
        imu_errors: 0,
        telemetry_dropped: 0,
        link_ok: false,
        tof_up: false,
        tof_hz: 0.0,
        tof_valid_pct: 0,
    };
}

/// serde_json's own f32 parsing crashes the Xtensa LLVM backend of the esp toolchain
/// (rustc 1.97: "Cannot select: XtensaISD::PCREL_WRAPPER"), so floats are parsed as f64.
pub(crate) fn f32_via_f64<'de, D: Deserializer<'de>>(deserializer: D) -> Result<f32, D::Error> {
    f64::deserialize(deserializer).map(|v| v as f32)
}

// ---------------------------------------------------------------------------------------------
// Primitives
// ---------------------------------------------------------------------------------------------

/// Holds the latest value of `T`, newer writes replace older ones.
///
/// The lock is held only for the copy, a few microseconds. The real-time side uses the `try_`
/// methods: if the other core holds the lock right now it keeps its previous value (reader) or
/// skips this update (writer) instead of waiting.
pub struct Mailbox<T: Copy> {
    slot: Mutex<T>,
}

impl<T: Copy> Mailbox<T> {
    pub const fn new(value: T) -> Self {
        Self {
            slot: Mutex::new(value),
        }
    }

    /// Blocking write, for the networking side.
    pub fn publish(&self, value: T) {
        *self.slot.lock().unwrap_or_else(PoisonError::into_inner) = value;
    }

    /// Blocking read, for the networking side.
    pub fn read(&self) -> T {
        *self.slot.lock().unwrap_or_else(PoisonError::into_inner)
    }

    /// Non-blocking write. Returns false if the slot was busy and the value was not stored.
    pub fn try_publish(&self, value: T) -> bool {
        match self.slot.try_lock() {
            Ok(mut slot) => {
                *slot = value;
                true
            }
            Err(TryLockError::Poisoned(p)) => {
                *p.into_inner() = value;
                true
            }
            Err(TryLockError::WouldBlock) => false,
        }
    }

    /// Non-blocking read. None if the slot is busy right now.
    pub fn try_read(&self) -> Option<T> {
        match self.slot.try_lock() {
            Ok(slot) => Some(*slot),
            Err(TryLockError::Poisoned(p)) => Some(*p.into_inner()),
            Err(TryLockError::WouldBlock) => None,
        }
    }
}

/// Heartbeat from the networking side: when it last heard from the server.
pub struct Link {
    /// `rtos::now_ms()` of the last success, 0 = never.
    alive_ms: AtomicU32,
}

impl Link {
    pub const fn new() -> Self {
        Self {
            alive_ms: AtomicU32::new(0),
        }
    }

    pub fn mark_alive(&self) {
        // 0 means never, so a success in the very first millisecond is stored as 1
        self.alive_ms
            .store(rtos::now_ms().max(1), Ordering::Relaxed);
    }

    pub fn is_alive(&self, timeout_ms: u32) -> bool {
        let last = self.alive_ms.load(Ordering::Relaxed);
        last != 0 && rtos::now_ms().wrapping_sub(last) < timeout_ms
    }
}

/// The latest validated wall distance and when it was measured. Two atomics, so the control
/// loop never waits; a reader may see a new distance with the previous time, which is harmless.
pub struct WallReading {
    /// f32 bits, m.
    distance: AtomicU32,
    /// `rtos::now_ms()` of the reading, 0 = never.
    at_ms: AtomicU32,
}

impl WallReading {
    pub const fn new() -> Self {
        Self {
            distance: AtomicU32::new(0),
            at_ms: AtomicU32::new(0),
        }
    }

    pub fn store(&self, distance_m: f32) {
        self.distance.store(distance_m.to_bits(), Ordering::Relaxed);
        self.at_ms.store(rtos::now_ms().max(1), Ordering::Relaxed);
    }

    /// The distance, if one was measured within `max_age_ms`.
    pub fn latest(&self, max_age_ms: u32) -> Option<f32> {
        let at = self.at_ms.load(Ordering::Relaxed);
        (at != 0 && rtos::now_ms().wrapping_sub(at) < max_age_ms)
            .then(|| f32::from_bits(self.distance.load(Ordering::Relaxed)))
    }
}
