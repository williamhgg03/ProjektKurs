// Wall distance from the VL53L4CX: raw ToF range + pitch -> horizontal distance to the wall.
//
// The sensor is fixed to the body and looks along x, so when the robot pitches the beam tilts
// and the sensor itself swings around the wheel axle. Assuming a room with flat vertical walls
// and a flat floor:
//
//   pivot: wheel axle, `axle_height_m` above the floor
//   sensor: `arm_m` above and `x_offset_m` forward of the axle (body frame, upright)
//   pitch θ (positive = leaning forward) rotates the body: up -> (sin θ, cos θ),
//                                                       forward -> (cos θ, -sin θ)
//   sensor position  p = (x0 cos θ + L sin θ,  r - x0 sin θ + L cos θ)
//   beam direction   f (cos θ, -sin θ)          f = +1 facing forward, -1 facing backward
//   wall distance from the axle, along the facing direction:  D = f p_x + range cos θ
//
// The beam is a cone (18 deg FoV). Its lowest ray dips δ = f θ + half_fov below horizontal and
// meets the floor at range p_z / sin δ; a return at or beyond that may be the floor and is
// rejected. 17 cm up that is about 1.1 m when upright and 0.7 m at 5 deg forward lean.
//
// Pure math, no crate imports: test on the host with
//   rustc --edition 2024 --test src/control/wall.rs -o /tmp/wall && /tmp/wall

/// Most targets the ST driver reports per measurement (VL53LX_MAX_RANGE_RESULTS).
pub const MAX_TARGETS: usize = 4;

/// ST range status for a good measurement (VL53LX_RANGESTATUS_RANGE_VALID).
pub const STATUS_VALID: u8 = 0;
/// No target (VL53LX_RANGESTATUS_NONE).
pub const STATUS_NONE: u8 = 255;

/// One target of a ToF measurement, as reported by the ST driver.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Target {
    pub range_mm: i16,
    /// ST range status, STATUS_VALID or a failure code (sigma, signal, wrap, merged pulse...).
    pub status: u8,
    /// Estimated standard deviation of the range.
    pub sigma_mm: f32,
    /// Return signal rate, mega counts per second.
    pub signal_mcps: f32,
}

impl Target {
    pub const NONE: Self = Self {
        range_mm: 0,
        status: STATUS_NONE,
        sigma_mm: 0.0,
        signal_mcps: 0.0,
    };
}

/// Where the sensor sits on the robot.
#[derive(Debug, Clone, Copy)]
pub struct Geometry {
    /// Wheel axle above the floor (= wheel radius).
    pub axle_height_m: f32,
    /// Sensor above the axle, robot upright.
    pub arm_m: f32,
    /// Sensor forward of the axle, robot upright.
    pub x_offset_m: f32,
    /// +1 facing forward (+x), -1 facing backward.
    pub facing: f32,
    /// Half the field of view, rad.
    pub half_fov: f32,
}

/// When a measurement is not trusted.
#[derive(Debug, Clone, Copy)]
pub struct Limits {
    /// A target must be this fraction closer than where the floor enters the cone.
    pub floor_margin: f32,
    pub max_sigma_mm: f32,
    pub min_signal_mcps: f32,
    /// rad
    pub max_pitch: f32,
    /// Largest pitch change during the measurement, rad.
    pub max_pitch_spread: f32,
    /// Fastest believable change of the wall distance.
    pub max_speed_mps: f32,
    pub jump_margin_m: f32,
}

/// Pitch during the measurement window, rad.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PitchWindow {
    pub mean: f32,
    pub min: f32,
    pub max: f32,
}

/// Outcome of one measurement: `Valid`, or why it was rejected.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(not(test), derive(serde::Serialize))]
#[cfg_attr(not(test), serde(rename_all = "snake_case"))]
pub enum WallResult {
    Valid,
    /// The sensor isn't running (not found, init failed, restarting).
    SensorDown,
    /// No new measurement for a while although the sensor should be running.
    Stale,
    /// Nothing in range.
    NoTarget,
    /// ST status was not "range valid" (signal/sigma/wrap/merged pulse failures).
    Status,
    Sigma,
    Signal,
    /// The floor may be inside the cone at this range.
    Floor,
    /// Leaning too far, or no pitch data for the measurement window.
    Pitch,
    /// The robot rotated during the measurement, the beam swept.
    PitchSpread,
    /// Too far from the previous accepted value; accepted if the next one agrees.
    Jump,
}

/// One processed ToF measurement.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct WallMeasurement {
    /// Middle of the measurement window, microseconds since boot. 0 = none yet.
    pub t_us: i64,
    /// Raw fields of the target used (or the nearest one if none qualified).
    pub range_mm: Option<i16>,
    pub status: u8,
    pub sigma_mm: f32,
    pub signal_mcps: f32,
    /// Mean pitch during the measurement, rad.
    pub pitch: f32,
    /// Horizontal distance from the axle to the wall, only when `result` is Valid.
    pub x_m: Option<f32>,
    pub result: WallResult,
}

impl WallMeasurement {
    /// A measurement-less result (sensor down, stale).
    pub const fn none(result: WallResult) -> Self {
        Self {
            t_us: 0,
            range_mm: None,
            status: STATUS_NONE,
            sigma_mm: 0.0,
            signal_mcps: 0.0,
            pitch: 0.0,
            x_m: None,
            result,
        }
    }
}

/// Turns raw measurements into wall distances and remembers the last accepted one for the
/// jump check.
pub struct WallFilter {
    geometry: Geometry,
    limits: Limits,
    /// (t_us, x_m) of the last accepted measurement.
    accepted: Option<(i64, f32)>,
    /// A jump waiting for confirmation by the next measurement.
    candidate: Option<(i64, f32)>,
}

impl WallFilter {
    pub fn new(geometry: Geometry, limits: Limits) -> Self {
        Self {
            geometry,
            limits,
            accepted: None,
            candidate: None,
        }
    }

    /// Horizontal distance from the axle to a wall hit at `range_m` along the beam.
    pub fn wall_distance(&self, range_m: f32, pitch: f32) -> f32 {
        let g = &self.geometry;
        let (s, c) = pitch.sin_cos();
        let px = g.x_offset_m * c + g.arm_m * s;
        g.facing * px + range_m * c
    }

    /// Range along the beam at which the floor enters the cone, None if it never does.
    pub fn floor_range(&self, pitch: f32) -> Option<f32> {
        let g = &self.geometry;
        let (s, c) = pitch.sin_cos();
        let pz = g.axle_height_m - g.x_offset_m * s + g.arm_m * c;
        let dip = g.facing * pitch + g.half_fov;
        (dip > 0.0).then(|| pz / dip.sin())
    }

    /// Process one measurement taken over the window ending at `t_end_us`.
    /// `targets` are the reported targets, `pitch` the pitch during the window.
    pub fn evaluate(
        &mut self,
        t_us: i64,
        targets: &[Target],
        pitch: Option<PitchWindow>,
    ) -> WallMeasurement {
        let mut out = WallMeasurement {
            t_us,
            pitch: pitch.map_or(0.0, |p| p.mean),
            ..WallMeasurement::none(WallResult::NoTarget)
        };

        // Nearest target, for the raw fields when none qualifies
        let Some(nearest) = targets
            .iter()
            .filter(|t| t.status != STATUS_NONE && t.range_mm > 0)
            .min_by_key(|t| t.range_mm)
        else {
            return out;
        };
        out.set_raw(nearest);

        let Some(pitch) = pitch else {
            out.result = WallResult::Pitch;
            return out;
        };
        if pitch.mean.abs() > self.limits.max_pitch {
            out.result = WallResult::Pitch;
            return out;
        }
        if pitch.max - pitch.min > self.limits.max_pitch_spread {
            out.result = WallResult::PitchSpread;
            return out;
        }

        // Nearest target that passes every check: in a room that is the wall
        let floor_mm = self
            .floor_range(pitch.mean)
            .map(|r| r * (1.0 - self.limits.floor_margin) * 1000.0);
        let mut best: Option<&Target> = None;
        let mut nearest_reason = None;
        for t in targets.iter().filter(|t| t.status != STATUS_NONE && t.range_mm > 0) {
            let reason = self.check(t, floor_mm);
            if t == nearest {
                nearest_reason = reason;
            }
            if reason.is_none() && best.is_none_or(|b| t.range_mm < b.range_mm) {
                best = Some(t);
            }
        }
        let Some(target) = best else {
            out.result = nearest_reason.unwrap_or(WallResult::NoTarget);
            return out;
        };
        out.set_raw(target);

        let x = self.wall_distance(target.range_mm as f32 / 1000.0, pitch.mean);
        if self.plausible(self.accepted, t_us, x) || self.plausible(self.candidate, t_us, x) {
            self.accepted = Some((t_us, x));
            self.candidate = None;
            out.x_m = Some(x);
            out.result = WallResult::Valid;
        } else {
            self.candidate = Some((t_us, x));
            out.result = WallResult::Jump;
        }
        out
    }

    /// Why a target can't be the wall, None if it can.
    fn check(&self, t: &Target, floor_mm: Option<f32>) -> Option<WallResult> {
        if t.status != STATUS_VALID {
            Some(WallResult::Status)
        } else if t.sigma_mm > self.limits.max_sigma_mm {
            Some(WallResult::Sigma)
        } else if t.signal_mcps < self.limits.min_signal_mcps {
            Some(WallResult::Signal)
        } else if floor_mm.is_some_and(|f| t.range_mm as f32 >= f) {
            Some(WallResult::Floor)
        } else {
            None
        }
    }

    /// Whether `x` at `t_us` is reachable from `reference`. With no reference (the first
    /// measurement) everything is.
    fn plausible(&self, reference: Option<(i64, f32)>, t_us: i64, x: f32) -> bool {
        let Some((t0, x0)) = reference else {
            return self.accepted.is_none();
        };
        let dt = (t_us - t0).max(0) as f32 * 1e-6;
        (x - x0).abs() <= self.limits.max_speed_mps * dt + self.limits.jump_margin_m
    }
}

impl WallMeasurement {
    fn set_raw(&mut self, t: &Target) {
        self.range_mm = Some(t.range_mm);
        self.status = t.status;
        self.sigma_mm = t.sigma_mm;
        self.signal_mcps = t.signal_mcps;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const DEG: f32 = std::f32::consts::PI / 180.0;

    fn filter() -> WallFilter {
        WallFilter::new(
            Geometry {
                axle_height_m: 0.04,
                arm_m: 0.13,
                x_offset_m: 0.02,
                facing: 1.0,
                half_fov: 9.0 * DEG,
            },
            Limits {
                floor_margin: 0.1,
                max_sigma_mm: 15.0,
                min_signal_mcps: 0.5,
                max_pitch: 20.0 * DEG,
                max_pitch_spread: 2.0 * DEG,
                max_speed_mps: 1.5,
                jump_margin_m: 0.05,
            },
        )
    }

    fn target(range_mm: i16) -> Target {
        Target {
            range_mm,
            status: STATUS_VALID,
            sigma_mm: 3.0,
            signal_mcps: 5.0,
        }
    }

    fn still(pitch: f32) -> Option<PitchWindow> {
        Some(PitchWindow {
            mean: pitch,
            min: pitch,
            max: pitch,
        })
    }

    /// Range the sensor would measure to a wall `wall_m` from the axle at this pitch.
    fn range_to_wall(f: &WallFilter, wall_m: f32, pitch: f32) -> i16 {
        let g = f.geometry;
        let px = g.x_offset_m * pitch.cos() + g.arm_m * pitch.sin();
        ((wall_m - px) / pitch.cos() * 1000.0).round() as i16
    }

    #[test]
    fn upright_adds_the_offset() {
        let mut f = filter();
        let m = f.evaluate(1_000_000, &[target(500)], still(0.0));
        assert_eq!(m.result, WallResult::Valid);
        assert!((m.x_m.unwrap() - 0.52).abs() < 1e-4);
    }

    #[test]
    fn tilt_is_corrected() {
        for pitch in [-10.0 * DEG, -3.0 * DEG, 4.0 * DEG] {
            let mut f = filter();
            let r = range_to_wall(&f, 0.5, pitch);
            let m = f.evaluate(1_000_000, &[target(r)], still(pitch));
            assert_eq!(m.result, WallResult::Valid, "pitch {pitch}");
            assert!((m.x_m.unwrap() - 0.5).abs() < 0.001, "pitch {pitch}: {:?}", m.x_m);
        }
    }

    #[test]
    fn floor_limits_the_range() {
        let f = filter();
        // 17 cm up, 9 deg half FoV: about 1.09 m upright
        let upright = f.floor_range(0.0).unwrap();
        assert!((upright - 0.17 / (9.0 * DEG).sin()).abs() < 0.01, "{upright}");
        // Leaning forward brings it closer, leaning back past the half FoV removes it
        assert!(f.floor_range(5.0 * DEG).unwrap() < upright);
        assert!(f.floor_range(-10.0 * DEG).is_none());

        let mut f = filter();
        let m = f.evaluate(1_000_000, &[target(1050)], still(0.0));
        assert_eq!(m.result, WallResult::Floor);
        assert_eq!(m.x_m, None);
        assert_eq!(m.range_mm, Some(1050));
    }

    #[test]
    fn nearest_good_target_wins() {
        let mut f = filter();
        let bad = Target {
            status: 4,
            ..target(200)
        };
        let m = f.evaluate(1_000_000, &[target(1050), target(600), bad], still(0.0));
        assert_eq!(m.result, WallResult::Valid);
        assert_eq!(m.range_mm, Some(600));
    }

    #[test]
    fn quality_checks() {
        let mut f = filter();
        let cases = [
            (Target { status: 2, ..target(500) }, WallResult::Status),
            (Target { sigma_mm: 30.0, ..target(500) }, WallResult::Sigma),
            (Target { signal_mcps: 0.1, ..target(500) }, WallResult::Signal),
        ];
        for (t, expected) in cases {
            assert_eq!(f.evaluate(1_000_000, &[t], still(0.0)).result, expected);
        }
        assert_eq!(f.evaluate(1_000_000, &[], still(0.0)).result, WallResult::NoTarget);
        assert_eq!(
            f.evaluate(1_000_000, &[Target::NONE], still(0.0)).result,
            WallResult::NoTarget
        );
    }

    #[test]
    fn pitch_checks() {
        let mut f = filter();
        let t = [target(500)];
        assert_eq!(f.evaluate(1, &t, None).result, WallResult::Pitch);
        assert_eq!(f.evaluate(1, &t, still(25.0 * DEG)).result, WallResult::Pitch);
        let swept = Some(PitchWindow {
            mean: 0.0,
            min: -2.0 * DEG,
            max: 1.0 * DEG,
        });
        assert_eq!(f.evaluate(1, &t, swept).result, WallResult::PitchSpread);
    }

    #[test]
    fn jump_needs_confirmation() {
        let mut f = filter();
        let ms = 1000;
        assert_eq!(f.evaluate(0, &[target(500)], still(0.0)).result, WallResult::Valid);
        // Normal motion: 1 cm in 25 ms
        assert_eq!(f.evaluate(25 * ms, &[target(510)], still(0.0)).result, WallResult::Valid);
        // Something walks into the beam: 30 cm in 25 ms
        assert_eq!(f.evaluate(50 * ms, &[target(210)], still(0.0)).result, WallResult::Jump);
        // It stays: confirmed
        let m = f.evaluate(75 * ms, &[target(212)], still(0.0));
        assert_eq!(m.result, WallResult::Valid);
        assert!((m.x_m.unwrap() - 0.232).abs() < 1e-3);
        // A single outlier, then back to normal: the normal one is still accepted
        assert_eq!(f.evaluate(100 * ms, &[target(600)], still(0.0)).result, WallResult::Jump);
        assert_eq!(f.evaluate(125 * ms, &[target(215)], still(0.0)).result, WallResult::Valid);
    }
}
