// The control core (core 1). Owns the IMU and the motors and runs the balance loop, clocked by
// the MPU-6050's data-ready interrupt (LOOP_HZ).
//
// Each tick:  wait for INT -> read IMU -> complementary filter (safety FSM, telemetry)
//             -> latest Command and LQR gains -> safety FSM
//             -> Controller (Kalman filter + LQR, controller.rs) -> volts -> duty -> TB6612
//             -> telemetry (every Nth tick)
//
// The tick also turns the latest ToF measurement (tof thread, same core, lower priority) into a
// wall distance using the pitch history (wall.rs), and sends it along with the telemetry.
//
// Real-time rules for everything called from `ControlLoop::tick`:
// - never block on the other core: only try_lock / atomics / try_send (see shared.rs)
// - no logging: a console line takes milliseconds; core 0 logs the Status summary instead
// - no heap allocation

pub mod controller;
mod estimator;
mod imu;
pub mod kalman;
pub mod linalg;
pub mod lqr;
pub mod model;
mod motors;
pub mod tof;
pub mod wall;

use std::num::NonZeroU32;
use std::sync::mpsc::{SyncSender, TrySendError};
use std::thread;
use std::time::Duration;

use esp_idf_svc::hal::cpu::{self, Core};
use esp_idf_svc::hal::delay::TickType;
use esp_idf_svc::hal::gpio::{
    AnyIOPin, AnyInputPin, AnyOutputPin, Input, InterruptType, PinDriver, Pull,
};
use esp_idf_svc::hal::i2c::{I2C0, I2cConfig, I2cDriver};
use esp_idf_svc::hal::ledc::{CHANNEL0, CHANNEL1, TIMER0};
use esp_idf_svc::hal::task::notification::Notification;
use esp_idf_svc::hal::units::Hertz;
use esp_idf_svc::sys::{EspError, TickType_t};

use crate::config::*;
use crate::rtos;
use crate::shared::{Command, Mode, SHARED, Status, Telemetry};

use controller::{ControlInput, Controller, Lqr, Measurements};
use estimator::{ComplementaryFilter, Estimator, GyroCalibration};
use imu::{ImuSample, Mpu6050};
use motors::{Channel, Tb6612};
use lqr::Gains;
use model::Model;
use tof::TOF_RAW;
use wall::{Geometry, Limits, PitchWindow, WallFilter, WallMeasurement, WallResult};

/// The peripherals the control core owns. Filled in by the PIN BLOCK in main.rs and moved into
/// the control thread, which creates the drivers itself so their interrupt handlers are
/// installed on core 1 (ESP-IDF allocates an interrupt on the core that installs it).
pub struct ControlHw {
    pub i2c: I2C0<'static>,
    pub imu_sda: AnyIOPin<'static>,
    pub imu_scl: AnyIOPin<'static>,
    /// MPU-6050 INT (data ready).
    pub imu_int: AnyInputPin<'static>,

    pub pwm_timer: TIMER0<'static>,
    pub left_pwm_channel: CHANNEL0<'static>,
    pub right_pwm_channel: CHANNEL1<'static>,
    /// TB6612 PWMA / AIN1 / AIN2 (left motor).
    pub left_pwm: AnyOutputPin<'static>,
    pub left_in1: AnyOutputPin<'static>,
    pub left_in2: AnyOutputPin<'static>,
    /// TB6612 PWMB / BIN1 / BIN2 (right motor).
    pub right_pwm: AnyOutputPin<'static>,
    pub right_in1: AnyOutputPin<'static>,
    pub right_in2: AnyOutputPin<'static>,
    pub motor_stby: AnyOutputPin<'static>,
}

/// Robot state estimate, SI units.
#[derive(Debug, Clone, Copy, Default)]
pub struct State {
    /// Lean from upright in rad, positive = leaning forward.
    pub pitch: f32,
    /// rad/s, positive = tipping forward.
    pub pitch_rate: f32,
    /// rad/s, positive = turning left.
    pub yaw_rate: f32,
}

/// Duty sent to the motors, -1..1, positive = forward.
#[derive(Debug, Clone, Copy, Default)]
pub struct MotorOutput {
    pub left: f32,
    pub right: f32,
}

/// Start the control thread on core 1. Returns once it is spawned; it runs forever.
pub fn spawn(hw: ControlHw, telemetry: SyncSender<Telemetry>, model: Model) -> anyhow::Result<()> {
    rtos::spawn_pinned(
        c"control",
        Core::Core1,
        CONTROL_PRIORITY,
        CONTROL_STACK,
        move || {
            log::info!("Control thread running on {:?}", cpu::core());
            // Only returns on a setup error. The motor driver has been dropped by then, which
            // releases STBY and the TB6612's internal pull-down puts it in standby
            if let Err(e) = run(hw, telemetry, model) {
                log::error!("Control thread stopped, motors off: {e:?}");
                SHARED.status.publish(Status {
                    mode: Mode::Fault,
                    ..SHARED.status.read()
                });
            }
        },
    )?;
    Ok(())
}

fn run(hw: ControlHw, telemetry: SyncSender<Telemetry>, model: Model) -> anyhow::Result<()> {
    // Motors first, so they are in standby while everything else starts up
    let timer = motors::pwm_timer(hw.pwm_timer)?;
    let left = Channel::new(
        hw.left_pwm_channel,
        &timer,
        hw.left_pwm,
        hw.left_in1,
        hw.left_in2,
        MOTOR_LEFT_INVERT,
    )?;
    let right = Channel::new(
        hw.right_pwm_channel,
        &timer,
        hw.right_pwm,
        hw.right_in1,
        hw.right_in2,
        MOTOR_RIGHT_INVERT,
    )?;
    let motors = Tb6612::new(timer, hw.motor_stby, left, right)?;

    let i2c = I2cDriver::new(
        hw.i2c,
        hw.imu_sda,
        hw.imu_scl,
        &I2cConfig::new().baudrate(Hertz(I2C_BAUDRATE_HZ)),
    )?;
    let mut mpu = Mpu6050::new(i2c);
    let mut attempts = 0u32;
    while let Err(e) = mpu.init() {
        if attempts % 10 == 0 {
            log::error!("MPU-6050 not responding ({e}), check SDA/SCL/power. Retrying...");
        }
        attempts += 1;
        thread::sleep(Duration::from_millis(500));
    }
    log::info!("MPU-6050 ready, sampling at {LOOP_HZ} Hz");

    let mut sampler = Sampler::new(mpu, hw.imu_int)?;

    log::info!("Calibrating gyro, keep the robot still...");
    let bias = calibrate_gyro(&mut sampler);
    log::info!(
        "Gyro bias [{:.2}, {:.2}, {:.2}] deg/s",
        bias[0],
        bias[1],
        bias[2]
    );

    // Swap in another controller here (see controller::Controller)
    let tof_facing = if TOF_FACING_FORWARD { 1.0 } else { -1.0 };
    let mut control = ControlLoop::new(
        motors,
        ComplementaryFilter::new(bias),
        Lqr::new(&model, KF_NOISE, tof_facing, CONTROL_LIMITS),
        telemetry,
    );
    loop {
        control.tick(sampler.next());
    }
}

/// Average the gyro while the robot is still. Retries until the readings are steady.
fn calibrate_gyro(sampler: &mut Sampler) -> [f32; 3] {
    let mut errors = 0u32;
    loop {
        let mut cal = GyroCalibration::default();
        while cal.count() < CAL_SAMPLES {
            match sampler.next() {
                Ok(sample) => cal.add(sample.gyro),
                Err(e) => {
                    if errors % 50 == 0 {
                        log::warn!("IMU error during gyro calibration: {e}");
                    }
                    errors += 1;
                }
            }
        }

        let std = cal.max_std();
        if std <= CAL_MAX_STD_DPS {
            return cal.mean();
        }
        log::warn!("Robot moved during gyro calibration (std {std:.2} deg/s), retrying");
    }
}

// ---------------------------------------------------------------------------------------------
// IMU sampling, clocked by the data-ready interrupt
// ---------------------------------------------------------------------------------------------

enum SampleError {
    /// No data-ready pulse within INT_TIMEOUT: INT wire loose, or the sensor reset.
    IntTimeout,
    Bus(EspError),
}

impl std::fmt::Display for SampleError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            SampleError::IntTimeout => write!(f, "no data-ready interrupt, check the INT wire"),
            SampleError::Bus(e) => write!(f, "I2C read failed: {e}"),
        }
    }
}

struct Sampler {
    mpu: Mpu6050<'static>,
    int: PinDriver<'static, Input>,
    notification: Notification,
    timeout: TickType_t,
}

impl Sampler {
    /// Must be called on the control thread: the notification wakes the thread that created
    /// it, and the GPIO interrupt service is installed on the core that subscribes first.
    fn new(mpu: Mpu6050<'static>, int_pin: AnyInputPin<'static>) -> Result<Self, EspError> {
        let notification = Notification::new();
        let notifier = notification.notifier();

        let mut int = PinDriver::input(int_pin, Pull::Down)?;
        int.set_interrupt_type(InterruptType::PosEdge)?;
        // SAFETY: notifying a task is ISR-safe, and Drop unsubscribes before the notified
        // task (this thread) can end.
        unsafe {
            int.subscribe(move || {
                notifier.notify_and_yield(NonZeroU32::MIN);
            })?;
        }

        Ok(Self {
            mpu,
            int,
            notification,
            timeout: TickType::from(INT_TIMEOUT).ticks(),
        })
    }

    /// Block until the next sample is ready and read it.
    fn next(&mut self) -> Result<ImuSample, SampleError> {
        // The driver disables the interrupt each time it fires
        self.int.enable_interrupt().map_err(SampleError::Bus)?;
        if self.notification.wait(self.timeout).is_none() {
            return Err(SampleError::IntTimeout);
        }
        self.mpu.read().map_err(SampleError::Bus)
    }
}

impl Drop for Sampler {
    fn drop(&mut self) {
        let _ = self.int.unsubscribe();
    }
}

// ---------------------------------------------------------------------------------------------
// The loop
// ---------------------------------------------------------------------------------------------

struct ControlLoop<E: Estimator, C: Controller> {
    motors: Tb6612<'static>,
    estimator: E,
    controller: C,
    telemetry: SyncSender<Telemetry>,

    mode: Mode,
    /// Latest command and LQR gains from core 0, kept when the mailbox is busy.
    cmd: Command,
    gains: Gains,
    state: State,
    /// Heading integrated from the yaw rate, rad (see Telemetry::yaw_deg).
    yaw: f32,
    link_ok: bool,
    /// What the motors were last set to, fed to the estimator next tick.
    applied: MotorOutput,
    /// Volts the controller asked for last tick, before the deadband compensation: what the
    /// wheels actually get once static friction has taken its share, so what the Kalman
    /// filter's model must be driven with (the compensated duty would make it run ahead).
    requested: [f32; 2],
    last_t_us: Option<i64>,
    imu_errors_in_row: u32,
    tick: u32,
    /// Telemetry samples dropped since the last one that got through.
    dropped: u16,
    /// IMU time of the previous telemetry sample, sent or dropped, for the measured loop rate.
    last_telemetry_t_us: Option<i64>,
    stats: Stats,

    /// Recent pitch, to match ToF measurement windows.
    pitch_history: PitchHistory,
    wall_filter: WallFilter,
    /// Latest processed ToF measurement.
    wall: WallMeasurement,
    /// `seq` of the last ToF measurement processed.
    tof_seq: u32,
    tof_up: bool,
    /// IMU time when the last new ToF measurement arrived, for the stale check.
    tof_last_new_us: i64,
}

/// Collected between two Status publishes.
struct Stats {
    dt_min_us: u32,
    dt_max_us: u32,
    loop_max_us: u32,
    imu_errors: u32,
    telemetry_dropped: u32,
    /// ToF measurements processed / accepted since the period started (at `period_start_us`).
    tof_samples: u32,
    tof_valid: u32,
    period_start_us: i64,
}

impl<E: Estimator, C: Controller> ControlLoop<E, C> {
    fn new(
        motors: Tb6612<'static>,
        estimator: E,
        controller: C,
        telemetry: SyncSender<Telemetry>,
    ) -> Self {
        let mut this = Self {
            motors,
            estimator,
            controller,
            telemetry,
            mode: Mode::Disabled,
            cmd: Command::OFF,
            gains: Gains::NONE,
            state: State::default(),
            yaw: 0.0,
            link_ok: false,
            applied: MotorOutput::default(),
            requested: [0.0; 2],
            last_t_us: None,
            imu_errors_in_row: 0,
            tick: 0,
            dropped: 0,
            last_telemetry_t_us: None,
            stats: Stats {
                dt_min_us: u32::MAX,
                dt_max_us: 0,
                loop_max_us: 0,
                imu_errors: 0,
                telemetry_dropped: 0,
                tof_samples: 0,
                tof_valid: 0,
                period_start_us: rtos::now_us(),
            },
            pitch_history: PitchHistory::new(),
            wall_filter: wall_filter(),
            wall: WallMeasurement::none(WallResult::SensorDown),
            tof_seq: 0,
            tof_up: false,
            tof_last_new_us: 0,
        };
        this.publish_status();
        this
    }

    fn tick(&mut self, sample: Result<ImuSample, SampleError>) {
        let imu = match sample {
            Ok(sample) => {
                self.imu_errors_in_row = 0;
                sample
            }
            Err(_) => {
                // Skip this tick, the motors keep their last duty. Too many in a row and the
                // estimate can't be trusted any more.
                self.stats.imu_errors += 1;
                self.imu_errors_in_row += 1;
                if self.imu_errors_in_row >= MAX_IMU_ERRORS && self.mode != Mode::Fault {
                    self.set_mode(Mode::Fault);
                    self.stop_motors();
                }
                return;
            }
        };
        let start_us = rtos::now_us();

        let dt = match self.last_t_us {
            Some(last) => {
                let dt_us = (imu.t_us - last).max(0) as u32;
                self.stats.dt_min_us = self.stats.dt_min_us.min(dt_us);
                self.stats.dt_max_us = self.stats.dt_max_us.max(dt_us);
                (dt_us as f32 * 1e-6).min(MAX_DT)
            }
            None => NOMINAL_DT,
        };
        self.last_t_us = Some(imu.t_us);

        self.state = self.estimator.update(&imu, self.applied, dt);
        let state = self.state;
        self.yaw += state.yaw_rate * dt;
        self.pitch_history.push(imu.t_us, state.pitch);
        let wall = self.update_wall(imu.t_us);

        // Latest command and gains from core 0. If one is being written right now, keep the
        // previous
        if let Some(cmd) = SHARED.commands.try_read() {
            self.cmd = cmd;
        }
        if let Some(gains) = SHARED.lqr.try_read() {
            if gains != self.gains {
                self.controller.set_gains(&gains);
                self.gains = gains;
            }
        }

        // Lost link: stop driving but keep balancing in place (cutting the motors drops it)
        self.link_ok = SHARED.link.is_alive(LINK_TIMEOUT_MS);
        let trim = self.cmd.trim_deg.clamp(-MAX_TRIM_DEG, MAX_TRIM_DEG).to_radians();
        let (speed, yaw_rate) = if self.link_ok {
            (
                self.cmd.speed_mps.clamp(-MAX_SPEED_MPS, MAX_SPEED_MPS),
                self.cmd.yaw_rate_dps.clamp(-MAX_YAW_RATE_DPS, MAX_YAW_RATE_DPS).to_radians(),
            )
        } else {
            (0.0, 0.0)
        };
        let target = trim;
        let meas = Measurements {
            pitch: state.pitch,
            pitch_rate: state.pitch_rate,
            yaw_rate: state.yaw_rate,
            // With the ToF off the wall distance is still measured (telemetry, LEDs) but the
            // controller dead-reckons. Turned back on, the Kalman filter re-latches the wall
            wall: if self.cmd.use_tof { wall } else { None },
            wall_age_s: (imu.t_us - self.wall.t_us).max(0) as f32 * 1e-6,
        };

        let next = self.next_mode(&state, target);
        if next != self.mode {
            if next == Mode::Balancing {
                self.controller.reset(&meas, trim);
            }
            self.set_mode(next);
        }

        if self.mode == Mode::Balancing {
            let input = ControlInput {
                meas,
                applied: self.requested,
                steps: ((dt / NOMINAL_DT).round() as u32).clamp(1, 4),
                speed,
                yaw_rate,
                trim,
            };
            let volts = self.controller.update(&input);
            let out = MotorOutput {
                left: shape_duty(volts[0] / MOTOR_SUPPLY_V, MOTOR_DEADBAND[0]),
                right: shape_duty(volts[1] / MOTOR_SUPPLY_V, MOTOR_DEADBAND[1]),
            };
            match self.motors.drive(out.left, out.right) {
                Ok(()) => {
                    self.applied = out;
                    self.requested = volts.map(|v| v.clamp(-MOTOR_SUPPLY_V, MOTOR_SUPPLY_V));
                }
                Err(_) => {
                    self.set_mode(Mode::Fault);
                    self.stop_motors();
                }
            }
        } else {
            self.stop_motors();
        }

        let loop_us = (rtos::now_us() - start_us).max(0) as u32;
        self.stats.loop_max_us = self.stats.loop_max_us.max(loop_us);

        self.tick = self.tick.wrapping_add(1);
        if self.tick % TELEMETRY_DECIMATION == 0 {
            self.send_telemetry(&imu, target, loop_us);
        }
        if self.tick % LOOP_HZ as u32 == 0 {
            self.publish_status();
        }
    }

    /// The safety state machine, see shared::Mode.
    fn next_mode(&self, state: &State, target: f32) -> Mode {
        if !self.cmd.enabled {
            // Also the only way out of Fault
            return Mode::Disabled;
        }
        // Engage only with gains to balance with (core 0 designs them at boot)
        let upright = (state.pitch - target).abs() < ENGAGE_DEG.to_radians();
        match self.mode {
            Mode::Fault => Mode::Fault,
            Mode::Balancing if state.pitch.abs() > FALL_DEG.to_radians() => Mode::Fallen,
            Mode::Balancing => Mode::Balancing,
            _ if upright && self.controller.ready() => Mode::Balancing,
            Mode::Fallen => Mode::Fallen,
            Mode::Calibrating | Mode::Disabled | Mode::Armed => Mode::Armed,
        }
    }

    fn set_mode(&mut self, mode: Mode) {
        self.mode = mode;
        // Core 0 logs mode changes from the status. If the slot is busy the next periodic
        // publish carries it
        self.publish_status();
    }

    fn stop_motors(&mut self) {
        // A failing stop leaves nothing better to do; STBY is set low first inside stop()
        let _ = self.motors.stop();
        self.applied = MotorOutput::default();
        self.requested = [0.0; 2];
    }

    fn send_telemetry(&mut self, imu: &ImuSample, target: f32, loop_us: u32) {
        // Exactly TELEMETRY_DECIMATION ticks since the previous one, so this averages over them
        let rate_hz = match self.last_telemetry_t_us {
            Some(last) if imu.t_us > last => {
                TELEMETRY_DECIMATION as f32 * 1e6 / (imu.t_us - last) as f32
            }
            _ => LOOP_HZ,
        };
        self.last_telemetry_t_us = Some(imu.t_us);
        let est = (self.mode == Mode::Balancing).then(|| self.controller.estimate());
        let sample = Telemetry {
            t_us: imu.t_us,
            mode: self.mode,
            pitch_deg: self.state.pitch.to_degrees(),
            pitch_rate_dps: self.state.pitch_rate.to_degrees(),
            yaw_rate_dps: self.state.yaw_rate.to_degrees(),
            yaw_deg: self.yaw.to_degrees(),
            target_deg: target.to_degrees(),
            u_left: self.applied.left,
            u_right: self.applied.right,
            accel: imu.accel,
            gyro: imu.gyro,
            loop_us: loop_us.min(u16::MAX as u32) as u16,
            rate_hz,
            dropped: self.dropped,
            link_ok: self.link_ok,
            cmd_version: self.cmd.version,
            use_tof: self.cmd.use_tof,
            tof_t_us: self.wall.t_us,
            tof_range_mm: self.wall.range_mm,
            tof_status: self.wall.status,
            tof_sigma_mm: self.wall.sigma_mm,
            tof_signal_mcps: self.wall.signal_mcps,
            tof_pitch_deg: self.wall.pitch.to_degrees(),
            tof_x_m: self.wall.x_m,
            tof_result: self.wall.result,
            kf_x_m: est.map(|e| e.x),
            kf_v_mps: est.map(|e| e.v),
            kf_pitch_deg: est.map(|e| e.pitch.to_degrees()),
            kf_wall_m: est.and_then(|e| e.wall),
            ref_x_m: est.map(|e| e.ref_x),
            ref_v_mps: est.map(|e| e.ref_v),
        };
        match self.telemetry.try_send(sample) {
            Ok(()) => self.dropped = 0,
            Err(TrySendError::Full(_)) => {
                self.dropped = self.dropped.saturating_add(1);
                self.stats.telemetry_dropped += 1;
            }
            // Uploader thread is gone, nothing to do about it from here
            Err(TrySendError::Disconnected(_)) => {}
        }
    }

    /// Pick up a new ToF measurement, if there is one, and turn it into a wall distance.
    /// Returns it (distance from the axle and sigma, m) when it is new and valid.
    fn update_wall(&mut self, now_us: i64) -> Option<(f32, f32)> {
        let mut new = None;
        // If the tof thread is writing right now, look again next tick
        if let Some(raw) = TOF_RAW.try_read() {
            if !raw.up {
                self.tof_up = false;
                self.wall = WallMeasurement::none(WallResult::SensorDown);
            } else {
                if !self.tof_up {
                    self.tof_up = true;
                    self.tof_last_new_us = now_us;
                }
                if raw.seq != self.tof_seq {
                    self.tof_seq = raw.seq;
                    self.tof_last_new_us = now_us;
                    let budget = raw.budget_us as i64;
                    let start = raw.t_end_us - budget;
                    let pitch = self.pitch_history.window(start, raw.t_end_us);
                    let targets = &raw.targets[..raw.count as usize];
                    self.wall = self.wall_filter.evaluate(start + budget / 2, targets, pitch);
                    self.stats.tof_samples += 1;
                    if let (WallResult::Valid, Some(x)) = (self.wall.result, self.wall.x_m) {
                        self.stats.tof_valid += 1;
                        // For the LED strip's distance modes (core 0), two atomic stores
                        SHARED.wall.store(x);
                        new = Some((x, self.wall.sigma_mm / 1000.0));
                    }
                }
            }
        }

        let stale = now_us - self.tof_last_new_us > TOF_STALE_MS as i64 * 1000;
        if self.tof_up && stale && self.wall.result != WallResult::Stale {
            self.wall.x_m = None;
            self.wall.result = WallResult::Stale;
        }
        new
    }

    fn publish_status(&mut self) {
        let now_us = self.last_t_us.unwrap_or_else(rtos::now_us);
        let period_us = now_us - self.stats.period_start_us;
        let published = SHARED.status.try_publish(Status {
            mode: self.mode,
            pitch_deg: self.state.pitch.to_degrees(),
            dt_min_us: if self.stats.dt_min_us == u32::MAX {
                0
            } else {
                self.stats.dt_min_us
            },
            dt_max_us: self.stats.dt_max_us,
            loop_max_us: self.stats.loop_max_us,
            imu_errors: self.stats.imu_errors,
            telemetry_dropped: self.stats.telemetry_dropped,
            link_ok: self.link_ok,
            tof_up: self.tof_up,
            tof_hz: if period_us > 0 {
                self.stats.tof_samples as f32 * 1e6 / period_us as f32
            } else {
                0.0
            },
            tof_valid_pct: (self.stats.tof_valid * 100)
                .checked_div(self.stats.tof_samples)
                .unwrap_or(0) as u8,
        });
        if published {
            // Start a new measuring period, the totals keep counting
            self.stats.dt_min_us = u32::MAX;
            self.stats.dt_max_us = 0;
            self.stats.loop_max_us = 0;
            self.stats.tof_samples = 0;
            self.stats.tof_valid = 0;
            self.stats.period_start_us = now_us;
        }
    }
}

fn wall_filter() -> WallFilter {
    WallFilter::new(
        Geometry {
            axle_height_m: WHEEL_RADIUS_M,
            arm_m: TOF_HEIGHT_M - WHEEL_RADIUS_M,
            x_offset_m: TOF_X_OFFSET_M,
            facing: if TOF_FACING_FORWARD { 1.0 } else { -1.0 },
            half_fov: TOF_HALF_FOV_DEG.to_radians(),
        },
        Limits {
            floor_margin: TOF_FLOOR_MARGIN,
            max_sigma_mm: TOF_MAX_SIGMA_MM,
            min_signal_mcps: TOF_MIN_SIGNAL_MCPS,
            max_pitch: TOF_MAX_PITCH_DEG.to_radians(),
            max_pitch_spread: TOF_MAX_PITCH_SPREAD_DEG.to_radians(),
            max_speed_mps: TOF_MAX_SPEED_MPS,
            jump_margin_m: TOF_JUMP_MARGIN_M,
        },
    )
}

/// The last PITCH_HISTORY pitch estimates with their IMU timestamps. Fixed size, no allocation.
struct PitchHistory {
    samples: [(i64, f32); PITCH_HISTORY],
    next: usize,
    len: usize,
}

impl PitchHistory {
    fn new() -> Self {
        Self {
            samples: [(0, 0.0); PITCH_HISTORY],
            next: 0,
            len: 0,
        }
    }

    fn push(&mut self, t_us: i64, pitch: f32) {
        self.samples[self.next] = (t_us, pitch);
        self.next = (self.next + 1) % PITCH_HISTORY;
        self.len = (self.len + 1).min(PITCH_HISTORY);
    }

    /// Mean, min and max pitch of the samples taken in `from_us..=to_us`, None if there are none
    /// (the window is older than the history, or the loop just started).
    fn window(&self, from_us: i64, to_us: i64) -> Option<PitchWindow> {
        let mut sum = 0.0;
        let mut n = 0;
        let mut min = f32::INFINITY;
        let mut max = f32::NEG_INFINITY;
        for &(t, pitch) in &self.samples[..self.len] {
            if (from_us..=to_us).contains(&t) {
                sum += pitch;
                n += 1;
                min = min.min(pitch);
                max = max.max(pitch);
            }
        }
        (n > 0).then(|| PitchWindow {
            mean: sum / n as f32,
            min,
            max,
        })
    }
}

/// Clamp to -1..1 and map any nonzero duty into [deadband, 1] so small corrections still move
/// the wheel. `deadband` is this wheel's [forward, backward] entry of MOTOR_DEADBAND.
fn shape_duty(u: f32, deadband: [f32; 2]) -> f32 {
    let u = u.clamp(-1.0, 1.0);
    let db = deadband[usize::from(u < 0.0)];
    if db > 0.0 && u != 0.0 {
        u.signum() * (db + (1.0 - db) * u.abs())
    } else {
        u
    }
}
