// Kalman filter on the model of model.rs: estimates the wheel angles and speeds the robot can't
// measure (no encoders), and the pitch and pitch rate the LQR feeds back.
//
// State [θL, θR, θb, ωL, ωR, ωb, X_wall]: the model's six, plus the position of the wall the ToF
// sees (along its axis), a near-constant random walk. Prediction uses the discrete model with
// the voltage actually applied. Measurements, each a scalar update (no matrix inverse):
//
//   gyro pitch rate   ωb
//   pitch             the complementary filter's (gyro + accelerometer) pitch, θb
//   yaw rate          (lw/L)(ωR - ωL)
//   ToF               X_wall - f lw(θL+θR)/2   (f = +1 facing forward), when a valid one arrives
//
// Robustness to the motor model, which is the least certain part (model.rs, mistake 10):
//
// - Pitch and pitch rate come from the IMU alone and are trusted far more than the model. The
//   first version fed the raw accelerometer in as θb - ẍ/g with the acceleration ẍ predicted
//   from the motor voltage: when the motors were weaker than modelled, the missing acceleration
//   was read as forward lean, more lean asked for more voltage, and the robot fell over.
//
// - Process noise is mostly an unknown motor torque: Bd Σ Bdᵀ with a per-wheel voltage error
//   σ = motor_volts + motor_gain·|u|. Every motor error (torque constant, gearbox, rotor
//   inertia, back-EMF) is a torque between wheel and body, and the sum of the three equations
//   of motion has no motor terms in it at all (the angular momentum about the wheel contact
//   changes only by gravity). With the noise in that direction, when the gyro sees the body
//   move differently than predicted, the filter moves the wheel speeds in the proportion this
//   motor-free relation dictates, so the wheel estimate follows the real motors.
//
// The ToF update is gated at 3 sigma; after several outliers in a row the robot is looking at
// a different wall (it turned), and X_wall is re-latched instead of dragging the position.
//
// f32 throughout (the ESP32-S3 has a single precision FPU). Pure, no crate imports.

use super::linalg::Mat;
use super::model::{Model, NU, NX};

/// Filter states: the model's plus the wall position.
pub const NK: usize = NX + 1;
pub const WALL: usize = NX;

/// ToF outliers in a row before the wall is re-latched.
const RELATCH_AFTER: u8 = 5;
/// Measurements further than this many standard deviations from the prediction are dropped.
const GATE_SIGMA: f32 = 3.0;

/// Noise levels. Process noise as densities (per √s), measurement noise as standard deviations.
#[derive(Debug, Clone, Copy)]
pub struct Noise {
    /// Motor error as a voltage on each wheel, V per sample: a constant part plus a fraction of
    /// the voltage applied (the motor constants are uncertain by a factor).
    pub motor_volts: f32,
    pub motor_gain: f32,
    /// Other unmodelled wheel and body accelerations (bumps, floor), rad/s per √s.
    pub wheel_rate: f32,
    pub pitch_rate: f32,
    /// How fast the wall may move, m per √s.
    pub wall: f32,
    /// rad/s
    pub gyro: f32,
    /// Complementary-filter pitch, rad.
    pub pitch: f32,
    /// rad/s
    pub yaw_rate: f32,
    /// Lower bound on the ToF's own sigma, m.
    pub tof_min: f32,
}

/// What happened to a ToF measurement.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TofUpdate {
    Used,
    /// Too far from the prediction, ignored.
    Outlier,
    /// Several outliers in a row: taken as a new wall.
    Relatched,
}

pub struct Kalman {
    ad: Mat<NK, NK, f32>,
    bd: Mat<NK, NU, f32>,
    qd: Mat<NK, NK, f32>,
    h_gyro: [f32; NK],
    h_pitch: [f32; NK],
    h_yaw: [f32; NK],
    h_tof: [f32; NK],
    noise: Noise,
    wheel_radius: f32,
    facing: f32,

    x: [f32; NK],
    p: Mat<NK, NK, f32>,
    tof_outliers: u8,
}

impl Kalman {
    /// `tof_facing`: +1 the ToF looks forward, -1 back.
    pub fn new(model: &Model, noise: Noise, tof_facing: f32) -> Self {
        let p = &model.params;
        let (lw, track, dt) = (p.wheel_radius, p.track, model.dt);

        let mut ad = Mat::<NK, NK>::identity();
        ad.set_block(0, 0, &model.ad);
        let mut bd = Mat::<NK, NU>::zeros();
        bd.set_block(0, 0, &model.bd);

        let mut qd = Mat::<NK, NK>::zeros();
        // Tiny terms on the angles keep P positive definite
        for i in 0..3 {
            qd[(i, i)] = 1e-10;
        }
        for i in [3, 4] {
            qd[(i, i)] = (noise.wheel_rate as f64).powi(2) * dt;
        }
        qd[(5, 5)] = (noise.pitch_rate as f64).powi(2) * dt;
        qd[(WALL, WALL)] = (noise.wall as f64).powi(2) * dt;

        let mut h_gyro = [0.0; NK];
        h_gyro[5] = 1.0;
        let mut h_pitch = [0.0; NK];
        h_pitch[2] = 1.0;
        let mut h_yaw = [0.0; NK];
        h_yaw[3] = -(lw / track) as f32;
        h_yaw[4] = (lw / track) as f32;
        let mut h_tof = [0.0; NK];
        h_tof[0] = -tof_facing * lw as f32 / 2.0;
        h_tof[1] = -tof_facing * lw as f32 / 2.0;
        h_tof[WALL] = 1.0;

        let mut kalman = Self {
            ad: ad.cast(),
            bd: bd.cast(),
            qd: qd.cast(),
            h_gyro,
            h_pitch,
            h_yaw,
            h_tof,
            noise,
            wheel_radius: lw as f32,
            facing: tof_facing,
            x: [0.0; NK],
            p: Mat::zeros(),
            tof_outliers: 0,
        };
        kalman.reset(0.0, 0.0);
        kalman
    }

    /// Start over: wheels at zero (the position reference), pitch as measured, wall unknown.
    pub fn reset(&mut self, pitch: f32, pitch_rate: f32) {
        self.x = [0.0, 0.0, pitch, 0.0, 0.0, pitch_rate, 0.0];
        let pitch_sd = 3f32.to_radians();
        let rate_sd = 10f32.to_radians();
        self.p = Mat::diag([
            1e-6,
            1e-6,
            pitch_sd * pitch_sd,
            0.01,
            0.01,
            rate_sd * rate_sd,
            // Unknown wall: the first ToF measurement sets it
            4.0,
        ]);
        self.tof_outliers = 0;
    }

    /// Advance one sample period with the voltage `u` applied during it.
    pub fn predict(&mut self, u: [f32; NU]) {
        self.x = self.propagate(&self.x, u);
        self.p = self.ad * self.p * self.ad.transpose() + self.qd;
        // Motor torque error, in the direction each motor's voltage acts
        for (w, &volts) in u.iter().enumerate() {
            let sd = self.noise.motor_volts + self.noise.motor_gain * volts.abs();
            let var = sd * sd;
            for i in 0..NK {
                for j in 0..NK {
                    self.p[(i, j)] += var * self.bd[(i, w)] * self.bd[(j, w)];
                }
            }
        }
        self.p.symmetrize();
    }

    /// The model one sample period ahead of `x` with `u` applied (no covariance).
    pub fn propagate(&self, x: &[f32; NK], u: [f32; NU]) -> [f32; NK] {
        let mut next = [0.0; NK];
        for (r, out) in next.iter_mut().enumerate() {
            let mut v = 0.0;
            for c in 0..NK {
                v += self.ad[(r, c)] * x[c];
            }
            for c in 0..NU {
                v += self.bd[(r, c)] * u[c];
            }
            *out = v;
        }
        next
    }

    pub fn state(&self) -> [f32; NK] {
        self.x
    }

    /// Gyro pitch rate, rad/s.
    pub fn update_pitch_rate(&mut self, rate: f32) {
        let (h, r) = (self.h_gyro, self.noise.gyro);
        self.update(&h, 0.0, rate, r * r, None);
    }

    /// Complementary-filter pitch (trim removed), rad.
    pub fn update_pitch(&mut self, pitch: f32) {
        let (h, r) = (self.h_pitch, self.noise.pitch);
        self.update(&h, 0.0, pitch, r * r, None);
    }

    /// Gyro yaw rate, rad/s (positive turning left).
    pub fn update_yaw_rate(&mut self, rate: f32) {
        let (h, r) = (self.h_yaw, self.noise.yaw_rate);
        self.update(&h, 0.0, rate, r * r, None);
    }

    /// Wall distance from the axle along the ToF axis, m, and the sensor's sigma.
    pub fn update_wall(&mut self, distance: f32, sigma: f32) -> TofUpdate {
        let h = self.h_tof;
        let sd = sigma.max(self.noise.tof_min);
        if self.update(&h, 0.0, distance, sd * sd, Some(GATE_SIGMA)) {
            self.tof_outliers = 0;
            return TofUpdate::Used;
        }
        self.tof_outliers += 1;
        if self.tof_outliers < RELATCH_AFTER {
            return TofUpdate::Outlier;
        }
        // A different wall: move the wall, keep the robot where it is
        self.tof_outliers = 0;
        self.x[WALL] = distance + self.facing * self.position();
        for i in 0..NK {
            self.p[(WALL, i)] = 0.0;
            self.p[(i, WALL)] = 0.0;
        }
        self.p[(WALL, WALL)] = sd * sd;
        TofUpdate::Relatched
    }

    /// Scalar measurement y = h x + offset + noise(r). Returns false if gated out.
    fn update(&mut self, h: &[f32; NK], offset: f32, y: f32, r: f32, gate: Option<f32>) -> bool {
        let mut predicted = offset;
        for i in 0..NK {
            predicted += h[i] * self.x[i];
        }
        let innovation = y - predicted;

        // P hᵀ (= (h P)ᵀ, P is symmetric)
        let mut ph = [0.0f32; NK];
        for (r_i, out) in ph.iter_mut().enumerate() {
            for c in 0..NK {
                *out += self.p[(r_i, c)] * h[c];
            }
        }
        let mut s = r;
        for i in 0..NK {
            s += h[i] * ph[i];
        }
        if !(s > 0.0) {
            return false;
        }
        if let Some(g) = gate {
            if innovation * innovation > g * g * s {
                return false;
            }
        }

        for i in 0..NK {
            let k = ph[i] / s;
            self.x[i] += k * innovation;
            for j in 0..NK {
                self.p[(i, j)] -= k * ph[j];
            }
        }
        self.p.symmetrize();
        true
    }

    /// The model's six states, for the LQR.
    pub fn model_state(&self) -> [f32; NX] {
        [self.x[0], self.x[1], self.x[2], self.x[3], self.x[4], self.x[5]]
    }

    /// Axle position, m, along the forward direction.
    pub fn position(&self) -> f32 {
        self.wheel_radius * (self.x[0] + self.x[1]) / 2.0
    }

    /// Wall position along the ToF axis, None until a measurement has pinned it down.
    pub fn wall(&self) -> Option<f32> {
        (self.p[(WALL, WALL)] < 0.01).then_some(self.x[WALL])
    }
}
