// Balance and drive control: an LQR (lqr.rs) on the state the Kalman filter (kalman.rs)
// estimates from the model of model.rs.
//
// The LQR regulates [θL, θR, θb, ωL, ωR, ωb] towards a reference that the driving command moves:
// a forward speed v and a yaw rate r become wheel speeds ω = (v ∓ r L/2)/lw, integrated into
// wheel angles. Releasing the buttons stops the reference, so the robot holds that spot, and
// the ToF keeps the position estimate tied to the room. A feed-forward voltage covers the
// back-EMF of the commanded wheel speed so the feedback only has to correct errors.
//
// Sensor delay: the MPU-6050's low-pass filter makes every reading about one sample old, and
// the loop is fast enough (the motors accelerate the wheels hard) that this destabilises it
// (host_tests: tolerates_sensor_delay). So the filter estimates the state at the time the
// sensors saw it, using the voltages applied back then, and the LQR acts on that estimate
// predicted forward through the voltages applied since (a Smith-predictor-like compensation).
//
// `Controller` is the seam for other controllers (e.g. a nonlinear one): implement it and swap
// it in control/mod.rs.
//
// Pure, no crate imports (host-tested through host_tests/controller.rs).

use super::kalman::{Kalman, Noise, TofUpdate};
use super::lqr::Gains;
use super::model::{Model, NU, NX};

/// Sensor readings for one control tick. Angles in rad, rates in rad/s.
#[derive(Debug, Clone, Copy, Default)]
pub struct Measurements {
    /// Complementary-filter pitch (gyro + accelerometer).
    pub pitch: f32,
    /// Gyro, bias removed.
    pub pitch_rate: f32,
    pub yaw_rate: f32,
    /// A new valid ToF wall distance from the axle (m) and its standard deviation (m).
    pub wall: Option<(f32, f32)>,
    /// How long before the IMU reading the ToF measured it, s (mid-point of its timing budget).
    pub wall_age_s: f32,
}

#[derive(Debug, Clone, Copy)]
pub struct ControlInput {
    pub meas: Measurements,
    /// Volts applied to [left, right] since the previous update.
    pub applied: [f32; NU],
    /// Nominal sample periods since the previous update (1 unless IMU samples were lost).
    pub steps: u32,
    /// Driving command: forward speed (m/s) and yaw rate (rad/s, positive = left).
    pub speed: f32,
    pub yaw_rate: f32,
    /// Pitch that counts as upright (IMU mounting, centre of mass off the axle), rad.
    pub trim: f32,
}

/// What the controller believes, for telemetry.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct Estimate {
    /// Axle position since balancing started, m.
    pub x: f32,
    pub v: f32,
    /// Pitch relative to the trim, rad.
    pub pitch: f32,
    /// Wall position along the ToF axis, once the ToF has pinned it down.
    pub wall: Option<f32>,
    pub ref_x: f32,
    pub ref_v: f32,
}

pub trait Controller {
    /// New gains (from the server's tuning). May arrive while balancing.
    fn set_gains(&mut self, gains: &Gains);
    /// Whether it can balance at all (has valid gains).
    fn ready(&self) -> bool;
    /// Called every time balancing starts.
    fn reset(&mut self, meas: &Measurements, trim: f32);
    /// Motor voltages [left, right] for this tick.
    fn update(&mut self, input: &ControlInput) -> [f32; NU];
    fn estimate(&self) -> Estimate;
}

/// Limits on what the controller asks for.
#[derive(Debug, Clone, Copy)]
pub struct Limits {
    /// Motor supply, the largest voltage there is.
    pub max_volts: f32,
    /// How fast the speed and yaw rate references may change.
    pub ref_accel: f32,
    pub ref_yaw_accel: f32,
    /// The position reference stays this close to the estimate, so a blocked robot doesn't
    /// wind up a large position error and race off when released.
    pub max_ref_lead: f32,
    /// How many samples old the sensor readings are (0..=MAX_DELAY).
    pub sensor_delay: usize,
}

/// Longest sensor delay that can be compensated, samples.
pub const MAX_DELAY: usize = 3;

#[derive(Debug, Clone, Copy, Default)]
struct Reference {
    v: f32,
    r: f32,
    /// Wheel angle references.
    theta: [f32; NU],
    /// Wheel speed references.
    omega: [f32; NU],
}

pub struct Lqr {
    kalman: Kalman,
    gains: Gains,
    limits: Limits,
    dt: f32,
    wheel_radius: f32,
    track: f32,
    volts_per_wheel_rate: f32,
    reference: Reference,
    /// Voltages applied during the last samples, newest first.
    history: [[f32; NU]; MAX_DELAY + 1],
    /// The estimate predicted to now, what the LQR acts on.
    now: [f32; NX],
    /// Result of the last ToF update, for diagnostics.
    pub last_tof: Option<TofUpdate>,
}

impl Lqr {
    pub fn new(model: &Model, noise: Noise, tof_facing: f32, limits: Limits) -> Self {
        Self {
            kalman: Kalman::new(model, noise, tof_facing),
            gains: Gains::NONE,
            limits,
            dt: model.dt as f32,
            wheel_radius: model.params.wheel_radius as f32,
            track: model.params.track as f32,
            volts_per_wheel_rate: model.volts_per_wheel_rate() as f32,
            reference: Reference::default(),
            history: [[0.0; NU]; MAX_DELAY + 1],
            now: [0.0; NX],
            last_tof: None,
        }
    }

    fn update_reference(&mut self, speed: f32, yaw_rate: f32, dt: f32, estimate: &[f32; NX]) {
        let l = &self.limits;
        let r = &mut self.reference;
        r.v = approach(r.v, speed, l.ref_accel * dt);
        r.r = approach(r.r, yaw_rate, l.ref_yaw_accel * dt);
        let half_track = self.track / 2.0;
        r.omega = [
            (r.v - r.r * half_track) / self.wheel_radius,
            (r.v + r.r * half_track) / self.wheel_radius,
        ];
        let lead = l.max_ref_lead / self.wheel_radius;
        for i in 0..NU {
            r.theta[i] = (r.theta[i] + r.omega[i] * dt).clamp(estimate[i] - lead, estimate[i] + lead);
        }
    }
}

impl Controller for Lqr {
    fn set_gains(&mut self, gains: &Gains) {
        self.gains = *gains;
    }

    fn ready(&self) -> bool {
        self.gains.valid
    }

    fn reset(&mut self, meas: &Measurements, trim: f32) {
        self.kalman.reset(meas.pitch - trim, meas.pitch_rate);
        self.reference = Reference::default();
        self.history = [[0.0; NU]; MAX_DELAY + 1];
        self.now = self.kalman.model_state();
        self.last_tof = None;
    }

    fn update(&mut self, input: &ControlInput) -> [f32; NU] {
        let steps = input.steps.clamp(1, 4);
        let delay = self.limits.sensor_delay.min(MAX_DELAY);
        // The filter lives `delay` samples in the past: it advances with the voltage that was
        // applied then
        for _ in 0..steps {
            self.history.rotate_right(1);
            self.history[0] = input.applied;
            self.kalman.predict(self.history[delay]);
        }
        let m = &input.meas;
        self.kalman.update_pitch_rate(m.pitch_rate);
        self.kalman.update_pitch(m.pitch - input.trim);
        self.kalman.update_yaw_rate(m.yaw_rate);
        if let Some((distance, sigma)) = m.wall {
            // The filter lives `delay` samples in the past already
            let age = ((m.wall_age_s / self.dt).round().max(0.0) as usize).saturating_sub(delay);
            self.last_tof = Some(self.kalman.update_wall(distance, sigma, age));
        }

        // Predict to now through the voltages applied since
        let mut full = self.kalman.state();
        for i in (0..delay).rev() {
            full = self.kalman.propagate(&full, self.history[i]);
        }
        let x = [full[0], full[1], full[2], full[3], full[4], full[5]];
        self.now = x;
        self.update_reference(input.speed, input.yaw_rate, self.dt * steps as f32, &x);
        if !self.gains.valid {
            return [0.0; NU];
        }

        let r = &self.reference;
        let error = [
            x[0] - r.theta[0],
            x[1] - r.theta[1],
            x[2],
            x[3] - r.omega[0],
            x[4] - r.omega[1],
            x[5],
        ];
        let mut u = [0.0; NU];
        for (i, out) in u.iter_mut().enumerate() {
            let mut v = self.volts_per_wheel_rate * r.omega[i];
            for (j, e) in error.iter().enumerate() {
                v -= self.gains.k[(i, j)] * e;
            }
            *out = v.clamp(-self.limits.max_volts, self.limits.max_volts);
        }
        u
    }

    fn estimate(&self) -> Estimate {
        let r = &self.reference;
        let x = &self.now;
        Estimate {
            x: self.wheel_radius * (x[0] + x[1]) / 2.0,
            v: self.wheel_radius * (x[3] + x[4]) / 2.0,
            pitch: x[2],
            wall: self.kalman.wall(),
            ref_x: self.wheel_radius * (r.theta[0] + r.theta[1]) / 2.0,
            ref_v: r.v,
        }
    }
}

/// Move `from` towards `to` by at most `step`.
fn approach(from: f32, to: f32, step: f32) -> f32 {
    from + (to - from).clamp(-step, step)
}
