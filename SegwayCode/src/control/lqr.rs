// Discrete LQR design for the model in model.rs.
//
// Weights by Bryson's rule like segway_LQR.m: Q = diag(1/x_max²), R = diag(1/u_max²), with the
// limits given in robot units (Tuning). The gain minimises Σ xᵀQx + uᵀRu for the zero-order-hold
// model at the control rate and gives u = -K x.
//
// The discrete algebraic Riccati equation
//   P = Q + AᵀPA - AᵀPB (R + BᵀPB)⁻¹ BᵀPA
// is solved with the structure-preserving doubling algorithm (Chu, Fan, Lin 2005): it converges
// quadratically (~20 iterations of a few 6x6 products and one inverse), where plain Riccati
// iteration needs thousands of steps for the slow position modes. Runs in f64, on core 0.
//
// Pure, no crate imports (host-tested through host_tests/controller.rs).

use super::linalg::Mat;
use super::model::{Model, NU, NX};

/// LQR weights as the largest acceptable deviation of each state and input.
#[derive(Debug, Clone, Copy, PartialEq)]
#[cfg_attr(not(test), derive(serde::Deserialize))]
#[cfg_attr(not(test), serde(default))]
pub struct Tuning {
    /// Position error (each wheel, as distance rolled).
    #[cfg_attr(not(test), serde(deserialize_with = "crate::shared::f32_via_f64"))]
    pub max_position_m: f32,
    #[cfg_attr(not(test), serde(deserialize_with = "crate::shared::f32_via_f64"))]
    pub max_pitch_deg: f32,
    /// Speed error (each wheel).
    #[cfg_attr(not(test), serde(deserialize_with = "crate::shared::f32_via_f64"))]
    pub max_speed_mps: f32,
    #[cfg_attr(not(test), serde(deserialize_with = "crate::shared::f32_via_f64"))]
    pub max_pitch_rate_dps: f32,
    /// Motor voltage.
    #[cfg_attr(not(test), serde(deserialize_with = "crate::shared::f32_via_f64"))]
    pub max_volts: f32,
}

impl Tuning {
    /// Gentle enough to stay stable when the real motors are 0.4..1.6x as strong as modelled
    /// and their rotor inertia is 0..3x the estimate (host_tests: robust_to_motor_errors). The
    /// first default (0.1 m, 8°, 0.2 m/s, 60°/s) gave twice the pitch-rate gain and went
    /// unstable with one sample of sensor delay as soon as the motors were faster than modelled.
    pub const DEFAULT: Self = Self {
        max_position_m: 0.3,
        max_pitch_deg: 20.0,
        max_speed_mps: 0.5,
        max_pitch_rate_dps: 150.0,
        max_volts: 9.0,
    };

    /// All limits positive and finite.
    pub fn is_valid(&self) -> bool {
        [
            self.max_position_m,
            self.max_pitch_deg,
            self.max_speed_mps,
            self.max_pitch_rate_dps,
            self.max_volts,
        ]
        .iter()
        .all(|v| v.is_finite() && *v > 0.0)
    }

    /// Q and R for the model's state [θL, θR, θb, ωL, ωR, ωb] and input [V_L, V_R].
    pub fn weights(&self, model: &Model) -> (Mat<NX, NX>, Mat<NU, NU>) {
        let lw = model.params.wheel_radius;
        let wheel_angle = self.max_position_m as f64 / lw;
        let wheel_rate = self.max_speed_mps as f64 / lw;
        let pitch = (self.max_pitch_deg as f64).to_radians();
        let pitch_rate = (self.max_pitch_rate_dps as f64).to_radians();
        let x_max = [wheel_angle, wheel_angle, pitch, wheel_rate, wheel_rate, pitch_rate];
        let u_max = self.max_volts as f64;
        (
            Mat::diag(x_max.map(|v| 1.0 / (v * v))),
            Mat::diag([1.0 / (u_max * u_max); NU]),
        )
    }
}

impl Default for Tuning {
    fn default() -> Self {
        Self::DEFAULT
    }
}

/// State feedback u = -K x (volts).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Gains {
    pub k: Mat<NU, NX, f32>,
    /// False until a design succeeded. The control loop won't balance without gains.
    pub valid: bool,
}

impl Gains {
    pub const NONE: Self = Self {
        k: Mat::from_rows([[0.0; NX]; NU]),
        valid: false,
    };
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub enum DesignError {
    InvalidTuning,
    Singular,
    NotConverged,
    /// The closed loop isn't stable (spectral radius estimate given).
    Unstable(f64),
}

impl std::fmt::Display for DesignError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            DesignError::InvalidTuning => write!(f, "every tuning limit must be positive"),
            DesignError::Singular => write!(f, "singular matrix in the Riccati solver"),
            DesignError::NotConverged => write!(f, "Riccati solver did not converge"),
            DesignError::Unstable(rho) => write!(f, "closed loop unstable (spectral radius {rho:.4})"),
        }
    }
}

/// The LQR gain for `model` and `tuning`, checked to stabilise the discrete model.
pub fn design(model: &Model, tuning: &Tuning) -> Result<Gains, DesignError> {
    if !tuning.is_valid() {
        return Err(DesignError::InvalidTuning);
    }
    let (q, r) = tuning.weights(model);
    let k = gain(&model.ad, &model.bd, &q, &r)?;
    let rho = spectral_radius(&(model.ad - model.bd * k));
    if !(rho < 1.0) {
        return Err(DesignError::Unstable(rho));
    }
    Ok(Gains {
        k: k.cast(),
        valid: true,
    })
}

/// K = (R + BᵀPB)⁻¹ BᵀPA with P from the Riccati equation.
pub fn gain(
    a: &Mat<NX, NX>,
    b: &Mat<NX, NU>,
    q: &Mat<NX, NX>,
    r: &Mat<NU, NU>,
) -> Result<Mat<NU, NX>, DesignError> {
    let p = solve_dare(a, b, q, r)?;
    let bt = b.transpose();
    let s = (*r + bt * p * *b).inverse().ok_or(DesignError::Singular)?;
    Ok(s * bt * p * *a)
}

/// Stabilising solution of the discrete algebraic Riccati equation, by doubling:
///   A₀ = A, G₀ = B R⁻¹ Bᵀ, H₀ = Q
///   W = I + Gₖ Hₖ
///   Aₖ₊₁ = Aₖ W⁻¹ Aₖ,  Gₖ₊₁ = Gₖ + Aₖ W⁻¹ Gₖ Aₖᵀ,  Hₖ₊₁ = Hₖ + Aₖᵀ Hₖ W⁻¹ Aₖ  →  P
pub fn solve_dare(
    a: &Mat<NX, NX>,
    b: &Mat<NX, NU>,
    q: &Mat<NX, NX>,
    r: &Mat<NU, NU>,
) -> Result<Mat<NX, NX>, DesignError> {
    let r_inv = r.inverse().ok_or(DesignError::Singular)?;
    let mut ak = *a;
    let mut gk = *b * r_inv * b.transpose();
    let mut hk = *q;
    let identity = Mat::<NX, NX>::identity();

    for _ in 0..60 {
        let w_inv = (identity + gk * hk).inverse().ok_or(DesignError::Singular)?;
        let a_w = ak * w_inv;
        let a_next = a_w * ak;
        let g_next = gk + a_w * gk * ak.transpose();
        let mut h_next = hk + ak.transpose() * hk * w_inv * ak;
        h_next.symmetrize();

        let change = (h_next - hk).norm_inf();
        let size = h_next.norm_inf();
        ak = a_next;
        gk = g_next;
        hk = h_next;
        if !hk.is_finite() {
            return Err(DesignError::NotConverged);
        }
        if change <= 1e-12 * size {
            return Ok(hk);
        }
    }
    Err(DesignError::NotConverged)
}

/// Estimate of the largest |eigenvalue|: ‖Mⁿ‖^(1/n) for n = 2^k, by repeated squaring (works for
/// complex eigenvalues, unlike power iteration). Exact enough to tell < 1 from > 1.
pub fn spectral_radius<const N: usize>(m: &Mat<N, N>) -> f64 {
    let mut power = *m;
    let mut log_scale = 0.0; // the product is power * exp(log_scale)
    let mut n = 1.0;
    for _ in 0..20 {
        // Renormalise so it neither overflows nor underflows
        let norm = power.norm_inf();
        if norm == 0.0 {
            return 0.0;
        }
        power = power.scale(1.0 / norm);
        log_scale += norm.ln();
        power = power * power;
        log_scale *= 2.0;
        n *= 2.0;
    }
    let norm = power.norm_inf();
    if norm == 0.0 {
        return 0.0;
    }
    ((norm.ln() + log_scale) / n).exp()
}
