// Every tuning constant in one place. Pins are not here, they are in the PIN BLOCK in main.rs.
//
// Units: the control code works in SI (radians, rad/s, seconds). Degrees only appear at the
// edges (server commands, telemetry, these constants) because they are easier to read.

use std::time::Duration;

use crate::control::controller::Limits;
use crate::control::kalman::Noise;
use crate::control::model::{Params, box_inertia, disc_inertia};

// ---------------------------------------------------------------------------------------------
// Control loop timing
// ---------------------------------------------------------------------------------------------

/// The MPU-6050 data-ready interrupt clocks the loop: rate = 1 kHz / (1 + div) with the DLPF on.
/// 4 -> 200 Hz.
pub const MPU_SAMPLE_DIV: u8 = 4;
pub const LOOP_HZ: f32 = 1000.0 / (1 + MPU_SAMPLE_DIV as u32) as f32;
/// dt used for the very first sample, and the upper clamp after missed samples.
pub const NOMINAL_DT: f32 = 1.0 / LOOP_HZ;
pub const MAX_DT: f32 = 4.0 * NOMINAL_DT;

/// Data-ready fires every 5 ms, not seeing it for this long counts as an IMU error.
pub const INT_TIMEOUT: Duration = Duration::from_millis(20);
/// This many IMU errors in a row (timeouts or I2C failures) -> Fault, motors off.
pub const MAX_IMU_ERRORS: u32 = 20;

// ---------------------------------------------------------------------------------------------
// IMU (MPU-6050)
// ---------------------------------------------------------------------------------------------

/// MPU-6050 maximum I2C clock.
pub const I2C_BAUDRATE_HZ: u32 = 400_000;
/// DLPF_CFG register value. 3 = 44 Hz bandwidth, about 4.9 ms delay. The controller predicts
/// over this delay (CONTROL_LIMITS.sensor_delay = 1 sample); host_tests show that setting holds
/// for 1..7 ms. For DLPF_CFG 0/1 (<= 2 ms) use sensor_delay 0 instead.
pub const MPU_DLPF_CFG: u8 = 3;

/// How the board is mounted: which sensor axis points forward, left and up on the robot.
/// From these:  pitch (forward lean positive) = atan2(-a_forward, a_up)
///              pitch rate                    = gyro_left
/// Verify by tilting the robot forward: pitch_deg in the logs/telemetry must go positive.
pub const IMU_FORWARD: Axis = Axis::PosX;
pub const IMU_LEFT: Axis = Axis::PosY;
pub const IMU_UP: Axis = Axis::PosZ;
/// The sensor axis that is vertical on the robot: yaw rate (turning left positive) = gyro_yaw.
/// The board is mounted on its side (see PITCH_OFFSET_DEG), so this is X, not IMU_UP: gravity
/// reads on X when upright (ax ~ +1 g). Verify by turning the robot left by hand: yaw_rate_dps
/// and yaw_deg must go positive.
pub const IMU_YAW: Axis = Axis::PosX;

/// Added to the accelerometer's pitch angle. The sensor is mounted on its side, so it reads
/// about +90 deg when the robot is upright; this brings upright back to 0. If it reads -90 deg
/// upright instead, use +90. Small leftovers (the robot isn't balanced on center) belong in the
/// target angle on the web page, not here.
pub const PITCH_OFFSET_DEG: f32 = 100.0;

/// Complementary filter time constant. Below this the accelerometer wins, above it the gyro.
pub const COMP_FILTER_TAU_S: f32 = 0.5;

/// Gyro bias calibration at startup: average this many samples (2 s) with the robot still...
pub const CAL_SAMPLES: u32 = 400;
/// ...and retry if any axis has a standard deviation above this (someone moved it).
pub const CAL_MAX_STD_DPS: f32 = 1.0;

// ---------------------------------------------------------------------------------------------
// Safety
// ---------------------------------------------------------------------------------------------

/// Start balancing only when enabled and within this angle of the target (lift it upright).
pub const ENGAGE_DEG: f32 = 5.0;
/// Past this the robot has fallen: motors off until it is lifted back into the engage window.
pub const FALL_DEG: f32 = 45.0;
/// No successful exchange with the server for this long -> speed/turn commands are zeroed.
/// The robot keeps balancing (and holds its position), cutting the motors would make it fall.
pub const LINK_TIMEOUT_MS: u32 = 1000;
/// Clamps on the driving command and the trim from the server.
pub const MAX_SPEED_MPS: f32 = 0.3;
pub const MAX_YAW_RATE_DPS: f32 = 90.0;
pub const MAX_TRIM_DEG: f32 = 10.0;

// ---------------------------------------------------------------------------------------------
// Robot model (control/model.rs), from the segway-math branch with its unit mistakes fixed.
// ---------------------------------------------------------------------------------------------

const TOTAL_MASS_KG: f64 = 0.4651;
/// One wheel.
const WHEEL_MASS_KG: f64 = 0.028;
const BODY_MASS_KG: f64 = TOTAL_MASS_KG - 2.0 * WHEEL_MASS_KG;
const WHEEL_DIAMETER_M: f64 = 0.045_65;
const WHEEL_WIDTH_M: f64 = 0.0175;
/// Distance between the wheel centres: measured 105 mm across the outer faces of the wheels,
/// minus one wheel width. (Runs up to 053 used 94 mm, so 76.5 mm between the centres.)
const WHEEL_TRACK_M: f64 = 0.105 - WHEEL_WIDTH_M;
/// Wheel axle to the body's centre of mass.
const COM_HEIGHT_M: f64 = 0.0594;
/// Body as a box: depth (x), width (y), height (z), from the final CAD model (CAD/GADGET
/// model.stl) without the sensor compartments, which make it 35.5 mm deep.
/// (Runs up to 053 used 26 x 83.5 x 170 mm.)
const BODY_DEPTH_M: f64 = 0.0285;
const BODY_WIDTH_M: f64 = 0.065;
const BODY_HEIGHT_M: f64 = 0.1784;

pub const ROBOT: Params = Params {
    body_mass: BODY_MASS_KG,
    wheel_mass: WHEEL_MASS_KG,
    com_height: COM_HEIGHT_M,
    wheel_radius: WHEEL_DIAMETER_M / 2.0,
    track: WHEEL_TRACK_M,
    body_iyy: box_inertia(BODY_MASS_KG, BODY_DEPTH_M, BODY_HEIGHT_M),
    body_izz: box_inertia(BODY_MASS_KG, BODY_DEPTH_M, BODY_WIDTH_M),
    body_ixx: box_inertia(BODY_MASS_KG, BODY_WIDTH_M, BODY_HEIGHT_M),
    wheel_spin_inertia: disc_inertia(WHEEL_MASS_KG, WHEEL_DIAMETER_M / 2.0, WHEEL_WIDTH_M).0,
    wheel_yaw_inertia: disc_inertia(WHEEL_MASS_KG, WHEEL_DIAMETER_M / 2.0, WHEEL_WIDTH_M).1,
    // Joy-it COM-MOTOR03: N20-size metal gear motor, 6 V, 300 rpm (~160 mA), at the wheel.
    // 300 rpm at 6 V gives Ke ≈ 6 V / 31.4 rad/s ≈ 0.19, and Kt = Ke in SI units.
    ke: 0.191,
    kt: 0.191,
    // !!! MEASURE: winding resistance (multimeter across the motor, turn the shaft a little
    // between readings and take the lowest), or 9 V / stall current. Motors like this stall at
    // about 0.5-0.6 A at 6 V, so ~10 Ω. The branch's 4.4 Ω made the motors ~3x too strong
    rm: 10.0,
    // !!! ESTIMATE: a ~100:1 spur gearbox
    gear_efficiency: 0.8,
    bf: 0.001,
    // !!! ESTIMATE: N20 rotor ~5e-9 kg m² × (~100:1)². Of the order of the whole robot's
    // inertia at the wheel (~1.2e-4 per wheel), so it slows the motors' response noticeably
    rotor_inertia: 5e-5,
    g: 9.81,
};

/// Wheel radius = axle height, also used by the ToF geometry.
pub const WHEEL_RADIUS_M: f32 = (WHEEL_DIAMETER_M / 2.0) as f32;
/// TB6612 motor supply: duty = volts / supply.
pub const MOTOR_SUPPLY_V: f32 = 9.0;
// ---------------------------------------------------------------------------------------------
// LQR + Kalman filter (control/controller.rs). The LQR weights (lqr::Tuning) come from the
// server; lqr::Tuning::DEFAULT is used until then and for invalid values.
// ---------------------------------------------------------------------------------------------

pub const CONTROL_LIMITS: Limits = Limits {
    max_volts: MOTOR_SUPPLY_V,
    // Speed and yaw rate references ramp at most this fast (m/s², rad/s²)
    ref_accel: 0.5,
    ref_yaw_accel: 6.0,
    // The position reference stays within this of the estimate (anti-windup)
    max_ref_lead: 0.15,
    // The MPU-6050's low-pass filter (MPU_DLPF_CFG 3: ~4.9 ms) makes readings one sample old
    sensor_delay: 1,
};

/// Kalman filter noise: process as densities, measurements as standard deviations.
/// (Tuned in host_tests/controller.rs, see robust_to_motor_errors.)
pub const KF_NOISE: Noise = Noise {
    // Motor model error as a voltage per wheel: V + fraction of the applied voltage
    motor_volts: 2.0,
    motor_gain: 3.0,
    // Other unmodelled accelerations (floor, bumps), rad/s per sqrt(s)
    wheel_rate: 1.0,
    pitch_rate: 1.0,
    // The wall barely moves, m per sqrt(s)
    wall: 0.001,
    // rad/s
    gyro: 0.02,
    // Complementary-filter pitch, rad
    pitch: 0.02,
    // 1 deg/s
    yaw_rate: 0.0175,
    tof_min: 0.003,
};

// ---------------------------------------------------------------------------------------------
// Motors (TB6612FNG). Left motor = channel A, right motor = channel B.
// ---------------------------------------------------------------------------------------------

/// 20 kHz is above hearing range; 80 MHz / 20 kHz leaves room for 10 bits (1024 steps).
pub const PWM_FREQUENCY_HZ: u32 = 20_000;
/// Positive duty must drive the robot forward. Flip these instead of rewiring.
pub const MOTOR_LEFT_INVERT: bool = false;
pub const MOTOR_RIGHT_INVERT: bool = false;
/// Motor friction as duty, [left, right][forward, backward]: any nonzero command to a wheel
/// is mapped into [deadband, 1] with that wheel's entry for its direction, 0.0 disables the
/// compensation. Measured with the motor-deadband-test branch, wheels in the air (2026-12-14,
/// median of 3 ramps):
///
/// |       | starts turning (fwd / back) | a turning wheel stops (fwd / back) |
/// |-------|-----------------------------|------------------------------------|
/// | left  | 0.073 / 0.057               | 0.044 / 0.041                      |
/// | right | 0.058 / 0.062               | 0.037 / 0.039                      |
///
/// Each entry is the stop value plus 0.004. The stop value is the one to use: the Kalman
/// filter's model assumes the voltage the LQR asks for is what turns the wheel, which holds
/// once it is turning (host_tests measured_friction_compensation). The 0.004 is the margin
/// the earlier shared value had (0.045 against the largest stop value): on the floor, under
/// load, it needs a little more. One shared value gave the right wheel 0.007 more than its
/// friction forward and the left almost nothing, so small commands turned the robot, and in a
/// slow turn one wheel could stay stuck while the robot pivoted round it (runs 022-024).
///
/// Without compensation the robot hunts back and forth around the spot the ToF holds it to
/// (runs 016/017, host_tests deadband_compensation_stops_tof_hunting). A little too much is
/// harmless with the ToF on, but makes the ToF-off dead reckoning drift. The Kalman filter is
/// told the volts the LQR asked for, not the compensated ones.
///
/// This only evens out friction. On the floor the left wheel is also about 10 % stronger in
/// proportion to the command, in both directions (runs 014-021: forward duty yaws right,
/// backward duty yaws left), which an offset can't remove.
pub const MOTOR_DEADBAND: [[f32; 2]; 2] = [[0.048, 0.045], [0.041, 0.043]];

// ---------------------------------------------------------------------------------------------
// Wall distance (VL53L4CX ToF looking along x). See control/wall.rs for the geometry.
// ---------------------------------------------------------------------------------------------

/// Sensor above the floor with the robot upright. (The robot pitches around the wheel axle,
/// WHEEL_RADIUS_M above the floor.)
pub const TOF_HEIGHT_M: f32 = 0.17;
/// Sensor forward of the axle with the robot upright (negative = behind it).
pub const TOF_X_OFFSET_M: f32 = 0.0;
/// true: the sensor looks forward (+x, the direction a forward lean drives). false: backward.
pub const TOF_FACING_FORWARD: bool = false;
/// Half of the VL53L4CX's 18 deg field of view.
pub const TOF_HALF_FOV_DEG: f32 = 9.0;

/// Time per measurement. ST allows about 8..200 ms; longer is less noisy. 20 ms gives about
/// 40 Hz (plus the readout time between measurements).
pub const TOF_TIMING_BUDGET_US: u32 = 20_000;
pub const TOF_I2C_BAUDRATE_HZ: u32 = 400_000;

/// Rejection limits. A target closer than (1 - margin) x the range where the floor enters
/// the cone is a wall.
pub const TOF_FLOOR_MARGIN: f32 = 0.1;
pub const TOF_MAX_SIGMA_MM: f32 = 15.0;
pub const TOF_MIN_SIGNAL_MCPS: f32 = 0.5;
/// Leaning further than this: no measurement.
pub const TOF_MAX_PITCH_DEG: f32 = 20.0;
/// Pitch changing more than this during one measurement: the beam swept, no measurement.
pub const TOF_MAX_PITCH_SPREAD_DEG: f32 = 2.0;
/// A jump bigger than speed * dt + margin waits for the next measurement to confirm it.
pub const TOF_MAX_SPEED_MPS: f32 = 1.5;
pub const TOF_JUMP_MARGIN_M: f32 = 0.05;
/// No new measurement for this long while the sensor should be running -> stale.
pub const TOF_STALE_MS: u32 = 200;

/// IMU samples of pitch kept for matching ToF measurement windows: 64 at 200 Hz = 320 ms.
pub const PITCH_HISTORY: usize = 64;
const _: () = assert!(
    (TOF_TIMING_BUDGET_US as f32) * LOOP_HZ / 1e6 < PITCH_HISTORY as f32,
    "PITCH_HISTORY must cover a whole ToF measurement"
);

// ---------------------------------------------------------------------------------------------
// Threads
// ---------------------------------------------------------------------------------------------

/// Above everything else that could end up on core 1 (FreeRTOS max is 24).
pub const CONTROL_PRIORITY: u8 = 20;
/// The control loop holds the Kalman filter's matrices and their temporaries.
pub const CONTROL_STACK: usize = 16384;
/// ToF readout thread, also on core 1 but below the control loop, which preempts it on every
/// IMU sample. ST's histogram processing needs a large stack (high-water mark is logged).
pub const TOF_PRIORITY: u8 = 10;
pub const TOF_STACK: usize = 16384;
pub const NET_TX_PRIORITY: u8 = 5;
pub const NET_TX_STACK: usize = 8192;
/// Below the networking threads, above the piano poller: it keeps the notes' rhythm.
pub const BUZZER_PRIORITY: u8 = 4;
pub const BUZZER_STACK: usize = 4096;
/// Piano poller (comm::sound), mostly waiting on its long-poll.
pub const SOUND_PRIORITY: u8 = 3;
pub const SOUND_STACK: usize = 8192;

// ---------------------------------------------------------------------------------------------
// Buzzer (buzzer.rs): passive piezo on core 0, a tune per event
// ---------------------------------------------------------------------------------------------

/// false = silent (the thread isn't started).
pub const BUZZER_ENABLED: bool = true;
/// PWM duty while a note sounds, 0..0.5. 0.5 (a square wave) is the loudest a piezo gets.
pub const BUZZER_VOLUME: f32 = 0.5;
/// How often the buzzer thread checks for new events.
pub const BUZZER_POLL: Duration = Duration::from_millis(50);
/// No exchange with the server for this long counts as lost (longer than LINK_TIMEOUT_MS so a
/// slow request doesn't beep).
pub const BUZZER_LINK_LOST_MS: u32 = 3000;
/// Fallen and Fault repeat their tune this often until the mode changes.
pub const BUZZER_ALARM_REPEAT: Duration = Duration::from_secs(5);

// Piano (comm::sound -> music.rs): notes and melodies from the server's /piano page
/// Piano events waiting for the buzzer thread.
pub const MUSIC_CHANNEL_CAP: usize = 32;
/// Live notes are delayed this much beyond their network delay, so jitter doesn't change the
/// rhythm they were played in, ms.
pub const PIANO_JITTER_MS: u64 = 40;
/// After this much quiet the live timing starts over (a slower or faster network), ms.
pub const PIANO_RESYNC_MS: u64 = 2000;
/// A live note left on this long turns off (a page closed mid-note), ms.
pub const PIANO_MAX_NOTE_MS: u64 = 10_000;
/// Status tunes wait until the piano has been quiet this long, ms.
pub const PIANO_IDLE_MS: u64 = 1000;
/// Chord notes take turns this fast (the buzzer plays one tone at a time), ms. 20 ms is the
/// classic "chiptune" arpeggio: heard as a chord, with a buzz.
pub const PIANO_ARP_MS: u64 = 20;
/// Longest melody, 8 bytes per step in RAM. The server has the same limit.
pub const MAX_MELODY_STEPS: usize = 4000;

// ---------------------------------------------------------------------------------------------
// LED strip (led.rs, comm::leds): WS2812 on A7, driven by the server's LED strip page
// ---------------------------------------------------------------------------------------------

/// false = the strip isn't driven (the thread isn't started).
pub const LED_ENABLED: bool = true;
/// The server holds the LED long-poll open for up to 25 s, so this must be longer.
pub const LED_HTTP_TIMEOUT: Duration = Duration::from_secs(35);
/// Largest frame accepted: the server's 1024 LEDs as JSON.
pub const LED_MAX_BODY: usize = 32 * 1024;
/// Both LED threads: mostly waiting (on the long-poll, or between redraws).
pub const LED_PRIORITY: u8 = 3;
/// Poller ("net-led") and drawer ("led") stacks.
pub const LED_STACK: usize = 8192;
pub const LED_RENDER_STACK: usize = 6144;
/// How often the wall distance modes redraw (the ToF measures at ~40 Hz). A 460-LED write
/// takes ~14 ms; unchanged frames aren't written.
pub const LED_RENDER_INTERVAL: Duration = Duration::from_millis(50);
/// A wall distance older than this counts as no reading (the strip shows one dim red LED), ms.
pub const LED_WALL_MAX_AGE_MS: u32 = 1000;

// ---------------------------------------------------------------------------------------------
// Networking / telemetry
// ---------------------------------------------------------------------------------------------

/// Every Nth control tick is sent as telemetry: 200 Hz / 4 = 50 Hz.
pub const TELEMETRY_DECIMATION: u32 = 4;
/// 5 s of telemetry at 50 Hz, covers an upload that takes a while.
pub const TELEMETRY_CHANNEL_CAP: usize = 256;
pub const UPLOAD_INTERVAL: Duration = Duration::from_millis(250);
/// Samples per POST (12 arrive per UPLOAD_INTERVAL), and how many unsent samples to keep while
/// the server is unreachable (5 s). The batch buffer is reserved once, MAX_BATCH x
/// MAX_SAMPLE_JSON; a batch that doesn't fit is dropped rather than growing it.
pub const MAX_BATCH: usize = 25;
pub const MAX_PENDING: usize = 250;
/// Room for one sample as JSON, bytes. A sample is about 900; this leaves room for long numbers.
pub const MAX_SAMPLE_JSON: usize = 1400;
/// How often the networking core logs the control loop's status summary.
pub const STATUS_LOG_INTERVAL: Duration = Duration::from_secs(1);

/// The server holds a long-poll open for up to 10 s, so this must be longer.
pub const LONG_POLL_TIMEOUT: Duration = Duration::from_secs(15);
pub const UPLOAD_TIMEOUT: Duration = Duration::from_secs(5);
pub const RETRY_DELAY: Duration = Duration::from_secs(2);

// ---------------------------------------------------------------------------------------------

/// A sensor axis with a sign, see IMU_FORWARD.
#[derive(Debug, Clone, Copy)]
#[allow(dead_code)] // only the variants picked above are used, the rest are for other mountings
pub enum Axis {
    PosX,
    PosY,
    PosZ,
    NegX,
    NegY,
    NegZ,
}

impl Axis {
    /// The component of a sensor-frame vector along this axis.
    pub fn pick(self, v: [f32; 3]) -> f32 {
        match self {
            Axis::PosX => v[0],
            Axis::PosY => v[1],
            Axis::PosZ => v[2],
            Axis::NegX => -v[0],
            Axis::NegY => -v[1],
            Axis::NegZ => -v[2],
        }
    }
}
