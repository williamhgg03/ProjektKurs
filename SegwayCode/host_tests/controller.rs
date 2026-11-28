// Host tests for the balance controller: the model, the LQR design, the Kalman filter and the
// controller, against a nonlinear simulation of the robot. The firmware can't run `cargo test`
// (it is built for the ESP32), so this file pulls the pure modules in by path and is compiled
// on its own:
//
//   rustc --edition 2024 --test -O host_tests/controller.rs -o /tmp/controller && /tmp/controller
//   (add `-- --nocapture` to see the gains and simulation summaries)
//
// The plant is the full nonlinear model of the segway-math branch (segway_simulation.m), with
// the missing centripetal term restored (model.rs, mistake 7), integrated with RK4 at 1 kHz.
// The controller runs at 200 Hz with simulated gyro, accelerometer, yaw and ToF noise and the
// 9 V supply limit, like on the robot.

#![allow(dead_code)]

mod control;
#[path = "../src/config.rs"]
mod config;

use control::controller::{ControlInput, Controller, Lqr, Measurements};
use control::linalg::Mat;
use control::lqr::{self, Tuning};
use control::model::{Model, Params};

const DT: f64 = 0.005;
const SUBSTEPS: usize = 5;
const WALL_AT: f64 = 1.0;
/// MPU-6050 above the axle, for the simulated accelerometer.
const IMU_HEIGHT_M: f64 = 0.05;

fn model() -> Model {
    Model::new(&config::ROBOT, DT).unwrap()
}

fn controller(model: &Model) -> Lqr {
    let mut c = Lqr::new(model, config::KF_NOISE, 1.0, config::CONTROL_LIMITS);
    c.set_gains(&lqr::design(model, &Tuning::DEFAULT).unwrap());
    c
}

// ---------------------------------------------------------------------------------------------
// Nonlinear plant
// ---------------------------------------------------------------------------------------------

/// [θL, θR, θb, ωL, ωR, ωb, x, y, φ]
type Plant = [f64; 9];

/// segway_simulation.m's segwayODE with the centripetal term fixed. Returns ẏ and q̈.
fn plant_derivative(p: &Params, y: &Plant, v: [f64; 2]) -> (Plant, [f64; 3]) {
    let (thb, oml, omr, omb, phi) = (y[2], y[3], y[4], y[5], y[8]);
    let (s, c) = thb.sin_cos();
    let (mb, lb, lw, l) = (p.body_mass, p.com_height, p.wheel_radius, p.track);
    let (km, cm) = (p.km(), p.cm());

    let ql = km * v[0] - cm * (oml - omb);
    let qr = km * v[1] - cm * (omr - omb);
    let qb = -ql - qr;

    let d = omr - oml;
    let k = p.body_ixx * s * s + p.body_izz * c * c;
    let cc = mb * lb * lw / 2.0 * c;
    let a = mb * lb * lb + p.body_iyy;
    let h = lw * lw / (l * l) * (mb * lb * lb * s * s + k + 2.0 * p.wheel_yaw_inertia);
    let coupling = 2.0 * lw * lw / (l * l) * d * omb * s * c * (mb * lb * lb + p.body_ixx - p.body_izz);
    let j = p.wheel_mass * lw * lw + p.wheel_spin_inertia;
    let b = mb * lw * lw / 4.0;
    // The motor rotors turn with the wheel relative to the body
    let jm = p.rotor_inertia;
    let m = Mat::from_rows([
        [b + j + h + jm, b - h, cc - jm],
        [b - h, b + j + h + jm, cc - jm],
        [cc - jm, cc - jm, a + 2.0 * jm],
    ]);

    // The term segway_simulation.m left out
    let centripetal = mb * lb * lw / 2.0 * omb * omb * s;
    let yaw_body = lw * lw / (l * l) * (mb * lb * lb + p.body_ixx - p.body_izz) * d * d * s * c;
    let gravity = mb * p.g * lb * s;
    let rhs = Mat::from_rows([
        [ql + coupling + centripetal],
        [qr - coupling + centripetal],
        [qb + yaw_body + gravity],
    ]);
    let qdd = m.inverse().unwrap() * rhs;
    let qdd = [qdd[(0, 0)], qdd[(1, 0)], qdd[(2, 0)]];

    let forward = lw / 2.0 * (oml + omr);
    (
        [
            oml,
            omr,
            omb,
            qdd[0],
            qdd[1],
            qdd[2],
            forward * phi.cos(),
            forward * phi.sin(),
            lw / l * (omr - oml),
        ],
        qdd,
    )
}

fn rk4(p: &Params, y: &Plant, v: [f64; 2], h: f64) -> Plant {
    let add = |a: &Plant, b: &Plant, k: f64| -> Plant { std::array::from_fn(|i| a[i] + k * b[i]) };
    let k1 = plant_derivative(p, y, v).0;
    let k2 = plant_derivative(p, &add(y, &k1, h / 2.0), v).0;
    let k3 = plant_derivative(p, &add(y, &k2, h / 2.0), v).0;
    let k4 = plant_derivative(p, &add(y, &k3, h), v).0;
    std::array::from_fn(|i| y[i] + h / 6.0 * (k1[i] + 2.0 * k2[i] + 2.0 * k3[i] + k4[i]))
}

/// What the accelerometer's atan2 pitch reads: gravity plus the IMU's own acceleration.
fn accel_pitch(p: &Params, y: &Plant, qdd: [f64; 3], imu_height: f64) -> f64 {
    let (th, omb) = (y[2], y[5]);
    let (s, c) = th.sin_cos();
    let axle = p.wheel_radius / 2.0 * (qdd[0] + qdd[1]);
    let ax = axle + imu_height * (qdd[2] * c - omb * omb * s);
    let az = -imu_height * (qdd[2] * s + omb * omb * c);
    let f_fwd = ax * c - (az + p.g) * s;
    let f_up = ax * s + (az + p.g) * c;
    (-f_fwd).atan2(f_up)
}

/// xorshift + Box-Muller, deterministic.
struct Rng(u64);

impl Rng {
    fn uniform(&mut self) -> f64 {
        self.0 ^= self.0 << 13;
        self.0 ^= self.0 >> 7;
        self.0 ^= self.0 << 17;
        (self.0 >> 11) as f64 / (1u64 << 53) as f64
    }
    fn gauss(&mut self, sd: f64) -> f64 {
        let (u1, u2) = (self.uniform().max(1e-12), self.uniform());
        sd * (-2.0 * u1.ln()).sqrt() * (2.0 * std::f64::consts::PI * u2).cos()
    }
}

struct Scenario {
    plant: Params,
    initial_pitch_deg: f64,
    seconds: f64,
    tof: bool,
    /// Sensor readings this many ms old (the MPU-6050's low-pass filter delays 2..5 ms).
    delay_ms: usize,
    /// (from s, speed m/s, yaw rate rad/s)
    commands: Vec<(f64, f32, f32)>,
    controller: Option<Lqr>,
    /// The motors get this fraction of the commanded voltage (battery sag, driver losses).
    motor_gain: f64,
}

impl Scenario {
    fn new(initial_pitch_deg: f64, seconds: f64) -> Self {
        Self {
            plant: config::ROBOT,
            initial_pitch_deg,
            seconds,
            tof: true,
            // What the MPU-6050's low-pass filter does on the robot
            delay_ms: 5,
            commands: vec![],
            controller: None,
            motor_gain: 1.0,
        }
    }
}

#[derive(Debug, Default)]
struct Sample {
    t: f64,
    pitch: f64,
    x: f64,
    v: f64,
    heading: f64,
    volts: [f32; 2],
    est_x: f32,
    est_v: f32,
    est_pitch: f32,
}

fn simulate(mut sc: Scenario) -> Vec<Sample> {
    let model = model();
    let mut ctrl = sc.controller.take().unwrap_or_else(|| controller(&model));
    let mut noise = Rng(0x9E37_79B9_7F4A_7C15);
    let p = sc.plant;
    let mut y: Plant = [0.0; 9];
    y[2] = sc.initial_pitch_deg.to_radians();

    // The firmware's complementary filter (estimator.rs) on the simulated gyro and
    // accelerometer. The accelerometer sees the robot's acceleration as tilt, and vibration
    // It runs long before balancing starts, so it starts settled
    let alpha = config::COMP_FILTER_TAU_S as f64 / (config::COMP_FILTER_TAU_S as f64 + DT);
    let mut comp: Option<f64> = Some(y[2]);
    let mut meas = |y: &Plant, qdd: [f64; 3], noise: &mut Rng, wall: Option<(f32, f32)>| {
        let rate = y[5] + noise.gauss(0.5f64.to_radians());
        let accel = accel_pitch(&p, y, qdd, IMU_HEIGHT_M) + noise.gauss(5f64.to_radians());
        let pitch = match comp {
            None => accel,
            Some(prev) => alpha * (prev + rate * DT) + (1.0 - alpha) * accel,
        };
        comp = Some(pitch);
        Measurements {
            pitch: pitch as f32,
            pitch_rate: rate as f32,
            yaw_rate: (p.wheel_radius / p.track * (y[4] - y[3]) + noise.gauss(1f64.to_radians())) as f32,
            wall,
        }
    };

    let qdd0 = plant_derivative(&p, &y, [0.0; 2]).1;
    ctrl.reset(&meas(&y, qdd0, &mut noise, None), 0.0);

    let mut volts = [0.0f32; 2];
    let mut out = Vec::new();
    // Plant state and accelerations every 1 ms, newest last, for delayed readings
    let mut past: std::collections::VecDeque<(Plant, [f64; 3])> = std::collections::VecDeque::new();
    let ticks = (sc.seconds / DT) as usize;
    for tick in 0..ticks {
        let t = tick as f64 * DT;
        let v = [volts[0] as f64 * sc.motor_gain, volts[1] as f64 * sc.motor_gain];
        let h = DT / SUBSTEPS as f64;
        for _ in 0..SUBSTEPS {
            y = rk4(&p, &y, v, h);
            past.push_back((y, plant_derivative(&p, &y, v).1));
            if past.len() > 20 {
                past.pop_front();
            }
        }
        let (seen, qdd) = past[past.len() - 1 - sc.delay_ms.min(past.len() - 1)];
        // ToF at 40 Hz (every 5th tick), the axle distance wall.rs produces
        let wall = (sc.tof && tick % 5 == 0)
            .then(|| ((WALL_AT - y[6] + noise.gauss(0.003)) as f32, 0.003));
        let (speed, yaw_rate) = sc
            .commands
            .iter()
            .rev()
            .find(|c| t >= c.0)
            .map_or((0.0, 0.0), |c| (c.1, c.2));

        let input = ControlInput {
            meas: meas(&seen, qdd, &mut noise, wall),
            applied: volts,
            steps: 1,
            speed,
            yaw_rate,
            trim: 0.0,
        };
        volts = ctrl.update(&input);
        let est = ctrl.estimate();
        out.push(Sample {
            t: t + DT,
            pitch: y[2].to_degrees(),
            x: y[6],
            v: p.wheel_radius / 2.0 * (y[3] + y[4]),
            heading: y[8].to_degrees(),
            volts,
            est_x: est.x,
            est_v: est.v,
            est_pitch: est.pitch.to_degrees(),
        });
        if y[2].abs() > 1.0 {
            break; // fell over
        }
    }
    out
}

fn after(trace: &[Sample], t: f64) -> impl Iterator<Item = &Sample> {
    trace.iter().filter(move |s| s.t >= t)
}

fn max_abs(it: impl Iterator<Item = f64>) -> f64 {
    it.fold(0.0, |m, v| m.max(v.abs()))
}

fn summary(name: &str, trace: &[Sample]) {
    let last = trace.last().unwrap();
    println!(
        "{name}: t {:.2} s, pitch {:+.2} deg, x {:+.3} m (est {:+.3}), v {:+.3} m/s, heading {:+.1} deg, max |V| {:.2}",
        last.t,
        last.pitch,
        last.x,
        last.est_x,
        last.v,
        last.heading,
        max_abs(trace.iter().flat_map(|s| s.volts.map(|v| v as f64)))
    );
}

// ---------------------------------------------------------------------------------------------
// Tests
// ---------------------------------------------------------------------------------------------

#[test]
fn inverse_and_product() {
    let m = Mat::from_rows([[4.0, 7.0, 2.0], [3.0, 6.0, 1.0], [2.0, 5.0, 3.0]]);
    let inv = m.inverse().unwrap();
    let err = (m * inv - Mat::identity()).norm_inf();
    assert!(err < 1e-12, "{err}");
    assert!(Mat::from_rows([[1.0, 2.0], [2.0, 4.0]]).inverse().is_none());
}

#[test]
fn zero_order_hold_matches_fine_integration() {
    let m = model();
    let x0 = Mat::from_rows([[0.1], [-0.2], [0.05], [1.0], [0.5], [-0.3]]);
    let u = Mat::from_rows([[2.0], [-1.0]]);
    // RK4 with 1000 steps as the reference
    let f = |x: Mat<6, 1>| m.a * x + m.b * u;
    let n = 1000;
    let h = DT / n as f64;
    let mut x = x0;
    for _ in 0..n {
        let k1 = f(x);
        let k2 = f(x + k1.scale(h / 2.0));
        let k3 = f(x + k2.scale(h / 2.0));
        let k4 = f(x + k3.scale(h));
        x = x + (k1 + k2.scale(2.0) + k3.scale(2.0) + k4).scale(h / 6.0);
    }
    let zoh = m.ad * x0 + m.bd * u;
    let err = (zoh - x).norm_inf();
    assert!(err < 1e-9, "{err}");
}

#[test]
fn riccati_solution_is_right() {
    let m = model();
    let (q, r) = Tuning::DEFAULT.weights(&m);
    let p = lqr::solve_dare(&m.ad, &m.bd, &q, &r).unwrap();
    let (a, b) = (m.ad, m.bd);
    let bt = b.transpose();
    let s = (r + bt * p * b).inverse().unwrap();
    let rhs = q + a.transpose() * p * a - a.transpose() * p * b * s * bt * p * a;
    let residual = (rhs - p).norm_inf() / p.norm_inf();
    assert!(residual < 1e-9, "{residual}");

    // Same as plain Riccati iteration (slow, fine on a PC)
    let mut pi = q;
    for _ in 0..200_000 {
        let s = (r + bt * pi * b).inverse().unwrap();
        pi = q + a.transpose() * pi * a - a.transpose() * pi * b * s * bt * pi * a;
    }
    let diff = (pi - p).norm_inf() / p.norm_inf();
    assert!(diff < 1e-6, "{diff}");
}

#[test]
fn gains_stabilise_the_model() {
    let m = model();
    let gains = lqr::design(&m, &Tuning::DEFAULT).unwrap();
    let k = gains.k.cast::<f64>();
    let open = lqr::spectral_radius(&m.ad);
    let closed = lqr::spectral_radius(&(m.ad - m.bd * k));
    println!("open loop: |λ|max {open:.5} (unstable pole {:.1} rad/s)", open.ln() / DT);
    println!("closed loop: |λ|max {closed:.5}");
    println!("K (V per rad, rad/s) =");
    for row in gains.k.0 {
        println!("  {row:+9.3?}");
    }
    assert!(open > 1.0, "the upright robot must be unstable without control");
    assert!(closed < 1.0);
    // Leaning forward must drive both wheels forward: u = -K x, pitch is state 2
    assert!(gains.k[(0, 2)] < 0.0 && gains.k[(1, 2)] < 0.0);
}

#[test]
fn matlab_values_as_written_are_far_off() {
    // segway_LQR.m as committed: grams as kg, width in mm, the diameter-axis wheel inertia
    let mw = 28e-3;
    let lw = 45.65e-3 / 2.0;
    let mb = 465.1 - 2.0 * mw;
    let iw = mw * lw * lw / 4.0 + mw * 17.5f64.powi(2) / 12.0;
    let bad = Params {
        body_mass: mb,
        track: (101.0 - 17.5 / 2.0) * 1e-3,
        body_iyy: mb * (0.026f64.powi(2) + 0.170f64.powi(2)) / 12.0,
        body_izz: mb * (0.026f64.powi(2) + 0.0835f64.powi(2)) / 12.0,
        wheel_spin_inertia: iw,
        wheel_yaw_inertia: iw,
        ..config::ROBOT
    };
    let bad_model = Model::new(&bad, DT).unwrap();
    let good_model = model();
    let tuning = Tuning {
        max_volts: 12.0,
        ..Tuning::DEFAULT
    };
    let bad_k = lqr::design(&bad_model, &tuning).unwrap().k;
    let good_k = lqr::design(&good_model, &Tuning::DEFAULT).unwrap().k;
    println!("pitch gain as written: {:.1} V/rad, fixed: {:.1} V/rad", bad_k[(0, 2)], good_k[(0, 2)]);
    println!(
        "wheel-speed response to 1 V as written: {:.3e} rad/s², fixed: {:.3e} rad/s²",
        bad_model.b[(3, 0)],
        good_model.b[(3, 0)]
    );
    assert!(good_model.b[(3, 0)] / bad_model.b[(3, 0)] > 1000.0);
}

#[test]
fn balances_from_5_degrees() {
    let trace = simulate(Scenario::new(5.0, 6.0));
    summary("from 5 deg", &trace);
    assert!(trace.last().unwrap().t > 5.9, "fell over");
    // The pitch measurement (complementary filter on a vibrating accelerometer) is itself
    // noisy to ~0.3 deg rms, so the robot wanders by about that much
    assert!(max_abs(after(&trace, 2.0).map(|s| s.pitch)) < 1.0);
    assert!(max_abs(trace.iter().flat_map(|s| s.volts.map(|v| v as f64))) <= 9.0 + 1e-6);
    let last = trace.last().unwrap();
    assert!(last.x.abs() < 0.02, "x {}", last.x);
}

#[test]
fn holds_position_without_tof() {
    let mut sc = Scenario::new(3.0, 10.0);
    sc.tof = false;
    let trace = simulate(sc);
    summary("no ToF", &trace);
    assert!(trace.last().unwrap().t > 9.9, "fell over");
    assert!(max_abs(after(&trace, 2.0).map(|s| s.pitch)) < 1.0);
    assert!(max_abs(trace.iter().map(|s| s.x)) < 0.3);
}

#[test]
fn model_error_without_tof_stays_bounded() {
    // The worst case for position: wrong model and nothing to correct the estimate with
    let mut sc = Scenario::new(3.0, 10.0);
    sc.tof = false;
    sc.plant = config::ROBOT.scaled(1.2, 1.15);
    let trace = simulate(sc);
    summary("model error, no ToF", &trace);
    assert!(trace.last().unwrap().t > 9.9, "fell over");
    assert!(max_abs(after(&trace, 2.0).map(|s| s.pitch)) < 1.0);
    assert!(max_abs(trace.iter().map(|s| s.x)) < 0.5);
}

#[test]
fn robust_to_delay_and_model_errors() {
    // The controller assumes one sample (5 ms) of sensor delay; the MPU-6050's filter gives
    // about 5 ms, but the model and the motors are never exact either. No fall, no limit cycle
    // (|V| stays small once settled), no drifting off.
    let mut failures = vec![];
    for delay_ms in [1, 3, 5, 7, 9] {
        for (scale, motor_gain) in [(0.8, 1.0), (1.2, 1.0), (1.0, 0.75), (1.2, 0.8), (0.8, 1.15)] {
            let mut sc = Scenario::new(4.0, 6.0);
            sc.delay_ms = delay_ms;
            sc.plant = config::ROBOT.scaled(scale, scale);
            sc.motor_gain = motor_gain;
            let case = format!("{delay_ms} ms delay, model x{scale}, motor gain x{motor_gain}");
            match late(&simulate(sc), 3.0, 6.0) {
                Some((pitch, x, volts)) if pitch < 1.5 && x < 0.05 && volts < 3.0 => {}
                other => failures.push(format!("{case}: {other:?}")),
            }
        }
    }
    assert!(failures.is_empty(), "{failures:#?}");
}

#[test]
fn robust_to_motor_errors() {
    // The motors are the least certain part of the model (model.rs, mistake 10): the winding
    // resistance and gearbox efficiency set the torque per volt, the rotor inertia is a guess.
    // The controller must balance with motors 0.4..1.6x as strong and 0..3x the rotor inertia,
    // at 3..7 ms of sensor delay. (2.5x as strong with no rotor inertia, which is roughly the
    // segway-math branch's motor, still limit-cycles; the first balancing test ruled it out.)
    let mut failures = vec![];
    for delay_ms in [3, 5, 7] {
        for torque in [0.4, 0.6, 1.0, 1.6] {
            for inertia in [0.0, 1.0, 3.0] {
                let mut sc = Scenario::new(4.0, 6.0);
                sc.delay_ms = delay_ms;
                sc.plant = config::ROBOT.motors_scaled(torque, inertia);
                let case = format!("{delay_ms} ms delay, motor torque x{torque}, rotor inertia x{inertia}");
                match late(&simulate(sc), 3.0, 6.0) {
                    Some((pitch, x, volts)) if pitch < 2.5 && x < 0.05 && volts < 4.0 => {}
                    other => failures.push(format!("{case}: {other:?}")),
                }
            }
        }
    }
    assert!(failures.is_empty(), "{failures:#?}");
}

#[test]
fn pitch_estimate_ignores_motor_errors() {
    // What went wrong on the robot: with motors weaker than modelled, the estimated pitch ran
    // 15° away from the real one within 0.1 s and the robot fell over
    for torque in [0.3, 0.5, 2.0, 3.0] {
        let mut sc = Scenario::new(4.0, 3.0);
        sc.plant = config::ROBOT.motors_scaled(torque, 1.0);
        let trace = simulate(sc);
        let worst = max_abs(trace.iter().map(|s| s.est_pitch as f64 - s.pitch));
        println!("motor torque x{torque}: worst pitch estimate error {worst:.2} deg");
        assert!(trace.last().unwrap().t > 2.9, "fell over");
        assert!(worst < 2.0, "{worst}");
    }
}

#[test]
fn tracks_a_speed_command() {
    let mut sc = Scenario::new(0.0, 6.0);
    sc.commands = vec![(1.0, 0.2, 0.0), (4.0, 0.0, 0.0)];
    let trace = simulate(sc);
    summary("speed 0.2 m/s", &trace);
    assert!(trace.last().unwrap().t > 5.9, "fell over");
    let cruise: Vec<f64> = trace.iter().filter(|s| s.t > 2.5 && s.t < 4.0).map(|s| s.v).collect();
    let mean = cruise.iter().sum::<f64>() / cruise.len() as f64;
    assert!((mean - 0.2).abs() < 0.03, "mean speed {mean}");
    // Stopped again, and the estimate kept up with the real position
    let last = trace.last().unwrap();
    assert!(last.v.abs() < 0.03, "v {}", last.v);
    assert!((last.est_x as f64 - last.x).abs() < 0.03, "est {} vs {}", last.est_x, last.x);
}

#[test]
fn turns_on_the_spot() {
    let mut sc = Scenario::new(0.0, 4.0);
    sc.commands = vec![(0.5, 0.0, 45f32.to_radians()), (2.5, 0.0, 0.0)];
    let trace = simulate(sc);
    summary("turn 45 deg/s for 2 s", &trace);
    let last = trace.last().unwrap();
    assert!((last.heading - 90.0).abs() < 15.0, "heading {}", last.heading);
    assert!(max_abs(trace.iter().map(|s| s.pitch)) < 3.0);
}

#[test]
fn robust_to_model_errors() {
    for (mass, length) in [(1.25, 1.2), (0.8, 0.8), (1.0, 1.3)] {
        let mut sc = Scenario::new(4.0, 6.0);
        sc.plant = config::ROBOT.scaled(mass, length);
        let trace = simulate(sc);
        summary(&format!("plant mass x{mass}, length x{length}"), &trace);
        assert!(trace.last().unwrap().t > 5.9, "fell over");
        assert!(max_abs(after(&trace, 3.0).map(|s| s.pitch)) < 1.5);
    }
}

#[test]
fn kalman_tracks_pitch() {
    let trace = simulate(Scenario::new(5.0, 3.0));
    let worst = max_abs(after(&trace, 0.3).map(|s| s.est_pitch as f64 - s.pitch));
    println!("worst pitch estimate error after 0.3 s: {worst:.3} deg");
    assert!(worst < 1.0);
}

/// Spectral radius of true-state feedback u_k = -K x_(k-d) on the discrete model.
fn delayed_loop_rho(m: &Model, k: &Mat<2, 6>, d: usize) -> f64 {
    // z = [x_k, x_(k-1), x_(k-2), x_(k-3)]
    let mut a = Mat::<24, 24>::zeros();
    a.set_block(0, 0, &m.ad);
    a.set_block(0, 6 * d, &(a.block::<6, 6>(0, 6 * d) - m.bd * *k));
    for i in 1..4 {
        a.set_block(6 * i, 6 * (i - 1), &Mat::<6, 6>::identity());
    }
    lqr::spectral_radius(&a)
}

/// Late-time behaviour: (max |pitch| deg, max |x| m, max |V|) after `from` s, or None if it fell.
fn late(trace: &[Sample], from: f64, until: f64) -> Option<(f64, f64, f64)> {
    if trace.last().unwrap().t < until - 0.01 {
        return None;
    }
    Some((
        max_abs(after(trace, from).map(|s| s.pitch)),
        max_abs(after(trace, from).map(|s| s.x)),
        max_abs(after(trace, from).flat_map(|s| s.volts.map(|v| v as f64))),
    ))
}
