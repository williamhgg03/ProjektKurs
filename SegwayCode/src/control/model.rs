// Linearised two-wheeled robot model, from the segway-math branch (segway.tex, segway_LQR.m).
//
// Generalised coordinates q = [θ_wL, θ_wR, θ_b]: absolute wheel angles and body pitch (forward
// lean positive), inputs u = [V_left, V_right] (motor volts). Linearised about upright:
//
//   M q̈ + C q̇ + K q = Bm u
//
//   M  = [α+γ+β  α−β    h ]      α = mb lw²/4            h  = mb lb lw/2
//        [α−β    α+γ+β  h ]      β = lw²/L² (Ibzz + 2 Iwzz)
//        [h      h      Jb]      γ = mw lw² + Iwxx       Jb = mb lb² + Ibyy
//        + Jm S                   S = [1 0 −1; 0 1 −1; −1 −1 2]
//   C  = cm S                     cm = η Ke Kt/Rm + bf   (motor back-EMF + friction act on
//   K  = diag(0, 0, −mb g lb)                            the wheel speed relative to the body)
//   Bm = km [1 0; 0 1; −1 −1]     km = η Kt/Rm           (reaction torque on the body)
//
// Jm is the motor rotor's inertia seen at the wheel (rotor inertia × gear ratio²) and η the
// gearbox efficiency. Both act on the motor's own angle, wheel minus body, hence S.
//
// State x = [q; q̇], ẋ = A x + B u. The derivation (Lagrangian, Euler-Lagrange equations,
// linearisation) checks out. These are the mistakes in the branch that are fixed here or in
// config.rs:
//
//  1. segway_LQR.m `mb = 465.1 - 2*mw`: grams used as kilograms (a 465 kg body).
//  2. `... + mw*17.5^2/12`: wheel width in mm, not m (wheel inertia ~1e6 times too large).
//  3. `Iwxx` is the spin inertia about the axle, `mw lw²/2` for a disc; the script used the
//     diameter-axis formula, which is Iwzz.
//  4. `L = 101 - 17.5/2`: the wheel centre distance is 101 - 17.5 (overall width minus one
//     wheel width).
//  5. `u_max = 12` V: the motors run from 9 V.
//  6. segway.tex: Q_θb = -Q_θwL - Q_θwR + lb F cosθ counts the external force twice
//     (Q_θw contains lw F/2). The linearised right-hand side is lb F, not (lb - lw) F. F is not
//     part of the controller, so this only matters for disturbance modelling.
//  7. segway_simulation.m segwayODE: the wheel equations' centripetal term (mb lb lw/2) θ̇b² sinθb
//     is missing from rhs(1) and rhs(2) (the corrected ODE is in host_tests/controller.rs).
//  8. The LQR was designed in continuous time; the robot runs it at 200 Hz, so it is designed
//     on the zero-order-hold discretisation here (lqr.rs).
//  9. The LQR needs wheel angles and speeds; the robot has no encoders, so they are estimated
//     by a Kalman filter on this same model (kalman.rs).
// 10. The branch's motor (Kt = Ke = 0.191, Rm = 4.4 Ω) is an ideal motor with a lossless
//     gearbox and no rotor. The robot's N20-size 6 V / 300 rpm gear motors are much weaker and
//     slower: Rm is larger, the gearbox loses torque (η) and the rotor, geared up ~100:1, adds
//     inertia comparable to the whole robot's (Jm). With the branch's values the model expects
//     about 3x the torque the motors have, and the first balancing test fell over because of it.
//
// Pure, no crate imports (host-tested through host_tests/controller.rs).

use super::linalg::Mat;

pub const NX: usize = 6;
pub const NU: usize = 2;

/// Physical parameters, SI units.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Params {
    /// Body without the wheels.
    pub body_mass: f64,
    /// One wheel.
    pub wheel_mass: f64,
    /// Wheel axle to body centre of mass.
    pub com_height: f64,
    pub wheel_radius: f64,
    /// Distance between the wheel centres.
    pub track: f64,
    /// Body inertia about its centre of mass: pitch (y), yaw (z) and roll (x, only used by the
    /// nonlinear simulation).
    pub body_iyy: f64,
    pub body_izz: f64,
    pub body_ixx: f64,
    /// One wheel about its axle.
    pub wheel_spin_inertia: f64,
    /// One wheel about a vertical diameter.
    pub wheel_yaw_inertia: f64,
    /// Motor back-EMF (V s/rad) and torque (N m/A) constants at the wheel, winding resistance.
    pub ke: f64,
    pub kt: f64,
    pub rm: f64,
    /// Fraction of the motor's torque the gearbox delivers.
    pub gear_efficiency: f64,
    /// Rotor inertia seen at the wheel (rotor inertia × gear ratio²), kg m².
    pub rotor_inertia: f64,
    /// Viscous friction, N m s/rad.
    pub bf: f64,
    pub g: f64,
}

/// Inertia of a uniform box of mass `m` about an axis perpendicular to its sides `a` and `b`.
pub const fn box_inertia(m: f64, a: f64, b: f64) -> f64 {
    m * (a * a + b * b) / 12.0
}

/// Uniform disc of radius `r` and width `w`: (about the axle, about a diameter).
pub const fn disc_inertia(m: f64, r: f64, w: f64) -> (f64, f64) {
    (m * r * r / 2.0, m * r * r / 4.0 + m * w * w / 12.0)
}

impl Params {
    /// Motor back-EMF plus friction, torque per rad/s of wheel speed relative to the body.
    pub fn cm(&self) -> f64 {
        self.gear_efficiency * self.ke * self.kt / self.rm + self.bf
    }

    /// Stall torque per volt.
    pub fn km(&self) -> f64 {
        self.gear_efficiency * self.kt / self.rm
    }

    /// The same robot with the motors' torque per volt and rotor inertia scaled, for robustness
    /// tests.
    #[cfg(test)]
    pub fn motors_scaled(&self, torque: f64, inertia: f64) -> Self {
        Self {
            gear_efficiency: self.gear_efficiency * torque,
            rotor_inertia: self.rotor_inertia * inertia,
            ..*self
        }
    }

    /// The same robot with every mass, length and inertia scaled, for robustness tests.
    #[cfg(test)]
    pub fn scaled(&self, mass: f64, length: f64) -> Self {
        Self {
            body_mass: self.body_mass * mass,
            com_height: self.com_height * length,
            body_iyy: self.body_iyy * mass * length * length,
            body_izz: self.body_izz * mass * length * length,
            body_ixx: self.body_ixx * mass * length * length,
            ..*self
        }
    }
}

/// The model in the forms the controller and the filter need.
#[derive(Debug, Clone, Copy)]
pub struct Model {
    pub params: Params,
    /// Sample time of the discretisation.
    pub dt: f64,
    /// Continuous: ẋ = A x + B u (for analysis and the host tests; the robot uses Ad, Bd).
    #[allow(dead_code)]
    pub a: Mat<NX, NX>,
    #[allow(dead_code)]
    pub b: Mat<NX, NU>,
    /// Discrete (zero-order hold): x[k+1] = Ad x[k] + Bd u[k].
    pub ad: Mat<NX, NX>,
    pub bd: Mat<NX, NU>,
}

impl Model {
    /// None if the parameters give a singular mass matrix.
    pub fn new(p: &Params, dt: f64) -> Option<Self> {
        let (mb, mw, lb, lw, l) = (p.body_mass, p.wheel_mass, p.com_height, p.wheel_radius, p.track);
        let alpha = mb * lw * lw / 4.0;
        let beta = lw * lw / (l * l) * (p.body_izz + 2.0 * p.wheel_yaw_inertia);
        let gamma = mw * lw * lw + p.wheel_spin_inertia;
        let h = mb * lb * lw / 2.0;
        let jb = mb * lb * lb + p.body_iyy;
        let (cm, km) = (p.cm(), p.km());

        // The motor's angle (wheel relative to body) in the generalised coordinates
        let s = Mat::from_rows([[1.0, 0.0, -1.0], [0.0, 1.0, -1.0], [-1.0, -1.0, 2.0]]);
        let m = Mat::from_rows([
            [alpha + gamma + beta, alpha - beta, h],
            [alpha - beta, alpha + gamma + beta, h],
            [h, h, jb],
        ]) + s.scale(p.rotor_inertia);
        let c = s.scale(cm);
        let k = Mat::<3, 3>::diag([0.0, 0.0, -mb * p.g * lb]);
        let bm = Mat::from_rows([[1.0, 0.0], [0.0, 1.0], [-1.0, -1.0]]).scale(km);

        let m_inv = m.inverse()?;
        let mut qdd_x = Mat::<3, NX>::zeros();
        qdd_x.set_block(0, 0, &(m_inv * k).scale(-1.0));
        qdd_x.set_block(0, 3, &(m_inv * c).scale(-1.0));
        let qdd_u = m_inv * bm;

        let mut a = Mat::<NX, NX>::zeros();
        a.set_block(0, 3, &Mat::<3, 3>::identity());
        a.set_block(3, 0, &qdd_x);
        let mut b = Mat::<NX, NU>::zeros();
        b.set_block(3, 0, &qdd_u);

        // Zero-order hold: exp([A B; 0 0] dt) = [Ad Bd; 0 I]
        let mut z = Mat::<{ NX + NU }, { NX + NU }>::zeros();
        z.set_block(0, 0, &a);
        z.set_block(0, NX, &b);
        let e = z.scale(dt).expm();

        let model = Self {
            params: *p,
            dt,
            a,
            b,
            ad: e.block(0, 0),
            bd: e.block(0, NX),
        };
        (model.ad.is_finite() && model.bd.is_finite()).then_some(model)
    }

    /// Volts that hold a wheel speed against back-EMF and friction (body upright and still).
    pub fn volts_per_wheel_rate(&self) -> f64 {
        self.params.cm() / self.params.km()
    }
}
