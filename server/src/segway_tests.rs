// Scripted tests on the Segway, for measured results: drive a distance, turn an angle, or stand
// still. The server runs them (segway_routes.rs) by changing the command over time, records every
// telemetry sample meanwhile, and works out the metrics here.
//
// Phases: a drive or turn test stands still for `settle_before_s` (pre), drives (move), then
// stands still again for `settle_after_s` (settle). Every sample carries the version of the
// command the robot acted on (`cmd_version`), so the phases split exactly where the robot got
// the drive and the halt commands, in robot time, whatever the network delay. A stand-still test
// is a single phase (hold).
//
// Ground truth: the robot measures and logs the ToF even when its controller doesn't use it
// (`use_tof` off), so the ToF wall distance checks the Kalman filter's position. ToF distances
// assume the sensor faces forward (TOF_FACING_FORWARD in the firmware) and a wall within about
// 1 m. Turn angles come from integrating the gyro's yaw rate.

use std::fs::{self, OpenOptions};
use std::io::{self, Write};
use std::path::{Path, PathBuf};

use serde::{Deserialize, Serialize};

use crate::segway::{CSV_HEADER, MAX_SPEED_MPS, MAX_YAW_RATE_DPS, Sample, TofResult};

/// Start and end values are averaged over this much robot time.
const WINDOW_US: i64 = 1_000_000;

// ---------------------------------------------------------------------------------------------
// What to run
// ---------------------------------------------------------------------------------------------

#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(tag = "kind", rename_all = "snake_case")]
pub enum TestKind {
    /// Drive `distance_m` (negative = backwards) at `speed_mps`.
    Drive { distance_m: f32, speed_mps: f32 },
    /// Turn on the spot by `angle_deg` (positive = left) at `yaw_rate_dps`.
    Turn { angle_deg: f32, yaw_rate_dps: f32 },
    /// Balance in place for `duration_s`.
    StandStill { duration_s: f32 },
}

impl TestKind {
    pub fn name(&self) -> &'static str {
        match self {
            TestKind::Drive { .. } => "drive",
            TestKind::Turn { .. } => "turn",
            TestKind::StandStill { .. } => "stand_still",
        }
    }
}

/// Body of `POST /api/segway/tests`.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct TestSpec {
    #[serde(flatten)]
    pub kind: TestKind,
    /// Standing still before and after the move. Drive and turn only.
    #[serde(default = "default_settle_before")]
    pub settle_before_s: f32,
    #[serde(default = "default_settle_after")]
    pub settle_after_s: f32,
}

fn default_settle_before() -> f32 {
    2.0
}

fn default_settle_after() -> f32 {
    3.0
}

/// How the server runs a test: stand still, drive at this speed and yaw rate, stand still.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Plan {
    pub speed_mps: f32,
    pub yaw_rate_dps: f32,
    pub before_s: f32,
    /// Drive time, or the whole hold of a stand-still test.
    pub move_s: f32,
    pub after_s: f32,
}

impl Plan {
    pub fn total_s(&self) -> f32 {
        self.before_s + self.move_s + self.after_s
    }
}

fn check(field: &str, value: f32, min: f32, max: f32) -> Result<(), String> {
    // NaN fails too
    if value >= min && value <= max {
        Ok(())
    } else {
        Err(format!("{field} = {value} is outside {min}..={max}"))
    }
}

impl TestSpec {
    pub fn validate(&self) -> Result<(), String> {
        match self.kind {
            TestKind::Drive { distance_m, speed_mps } => {
                check("|distance_m|", distance_m.abs(), 0.05, 3.0)?;
                check("speed_mps", speed_mps, 0.05, MAX_SPEED_MPS)?;
            }
            TestKind::Turn { angle_deg, yaw_rate_dps } => {
                check("|angle_deg|", angle_deg.abs(), 5.0, 720.0)?;
                check("yaw_rate_dps", yaw_rate_dps, 10.0, MAX_YAW_RATE_DPS)?;
            }
            TestKind::StandStill { duration_s } => {
                return check("duration_s", duration_s, 5.0, 600.0);
            }
        }
        // At least the averaging window
        check("settle_before_s", self.settle_before_s, 1.0, 30.0)?;
        check("settle_after_s", self.settle_after_s, 1.0, 30.0)
    }

    /// Call on a validated spec. The robot ramps its speed and yaw rate references up and down
    /// at the same rate, so its reference covers exactly speed x move time.
    pub fn plan(&self) -> Plan {
        let (before_s, after_s) = (self.settle_before_s, self.settle_after_s);
        match self.kind {
            TestKind::Drive { distance_m, speed_mps } => Plan {
                speed_mps: speed_mps.copysign(distance_m),
                yaw_rate_dps: 0.0,
                before_s,
                move_s: distance_m.abs() / speed_mps,
                after_s,
            },
            TestKind::Turn { angle_deg, yaw_rate_dps } => Plan {
                speed_mps: 0.0,
                yaw_rate_dps: yaw_rate_dps.copysign(angle_deg),
                before_s,
                move_s: angle_deg.abs() / yaw_rate_dps,
                after_s,
            },
            TestKind::StandStill { duration_s } => Plan {
                speed_mps: 0.0,
                yaw_rate_dps: 0.0,
                before_s: 0.0,
                move_s: duration_s,
                after_s: 0.0,
            },
        }
    }

    /// The commanded distance (m, drive) or angle (deg, turn).
    pub fn commanded(&self) -> Option<f32> {
        match self.kind {
            TestKind::Drive { distance_m, .. } => Some(distance_m),
            TestKind::Turn { angle_deg, .. } => Some(angle_deg),
            TestKind::StandStill { .. } => None,
        }
    }

    pub fn label(&self) -> String {
        match self.kind {
            TestKind::Drive { distance_m, speed_mps } => format!("drive {distance_m} m at {speed_mps} m/s"),
            TestKind::Turn { angle_deg, yaw_rate_dps } => format!("turn {angle_deg}° at {yaw_rate_dps}°/s"),
            TestKind::StandStill { duration_s } => format!("stand still {duration_s} s"),
        }
    }
}

// ---------------------------------------------------------------------------------------------
// Phases
// ---------------------------------------------------------------------------------------------

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum Phase {
    /// Standing still before the move.
    Pre,
    Move,
    /// Standing still after the move.
    Settle,
    /// The whole of a stand-still test.
    Hold,
}

impl Phase {
    pub fn as_str(self) -> &'static str {
        match self {
            Phase::Pre => "pre",
            Phase::Move => "move",
            Phase::Settle => "settle",
            Phase::Hold => "hold",
        }
    }
}

/// Command versions the server set during a test: the drive command and the halt after it.
#[derive(Debug, Clone, Copy, Default, PartialEq, Serialize, Deserialize)]
pub struct Markers {
    pub v_move: Option<u64>,
    pub v_stop: Option<u64>,
}

impl Markers {
    /// The phase the robot was in when it took `s`, from the command version it acted on.
    pub fn phase(&self, spec: &TestSpec, s: &Sample) -> Phase {
        if matches!(spec.kind, TestKind::StandStill { .. }) {
            return Phase::Hold;
        }
        let v = s.cmd_version.unwrap_or(0);
        match (self.v_move, self.v_stop) {
            (Some(m), _) if v < m => Phase::Pre,
            (None, _) => Phase::Pre,
            (Some(_), Some(stop)) if v >= stop => Phase::Settle,
            _ => Phase::Move,
        }
    }
}

// ---------------------------------------------------------------------------------------------
// Metrics
// ---------------------------------------------------------------------------------------------

/// What a test measured. Travel and drift are end minus start, each averaged over 1 s of
/// standing still: the end of `pre` and of `settle`, or the first and last second of a
/// stand-still test.
#[derive(Debug, Clone, Copy, Default, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct Metrics {
    pub samples: u32,
    /// Samples the robot dropped because its uploader was behind.
    pub dropped: u32,
    /// Robot time from the first to the last sample.
    pub duration_s: f32,
    /// Share of the ToF measurements that gave a valid wall distance.
    pub tof_valid_pct: Option<f32>,
    /// Pitch relative to the target angle.
    pub pitch_std_deg: Option<f32>,
    pub pitch_max_deg: Option<f32>,
    /// RMS motor duty of both wheels, 0..1.
    pub duty_rms: Option<f32>,

    /// Robot time from the drive command arriving to the halt arriving.
    pub move_time_s: Option<f32>,
    /// Distance the robot's position reference moved: what it was told to do.
    pub ref_travel_m: Option<f32>,
    /// Distance by the Kalman filter's position estimate.
    pub kf_travel_m: Option<f32>,
    /// Distance by the ToF, positive towards the wall (forward with a forward-facing ToF).
    pub tof_travel_m: Option<f32>,
    /// Heading change by the integrated gyro, positive left.
    pub yaw_deg: Option<f32>,
    /// Drive: travel minus the commanded distance.
    pub kf_error_m: Option<f32>,
    pub tof_error_m: Option<f32>,
    /// Turn: yaw minus the commanded angle.
    pub yaw_error_deg: Option<f32>,
    /// How far past the commanded distance / angle it got at most (Kalman filter / gyro).
    pub overshoot_m: Option<f32>,
    pub overshoot_deg: Option<f32>,

    /// Stand still: spread of the Kalman position, largest distance from the start, and the
    /// spread of the ToF wall distance.
    pub kf_std_m: Option<f32>,
    pub kf_max_dev_m: Option<f32>,
    pub tof_std_m: Option<f32>,
}

impl Metrics {
    /// Name and value of every metric, in CSV column order.
    pub fn columns(&self) -> [(&'static str, Option<f32>); 20] {
        [
            ("samples", Some(self.samples as f32)),
            ("dropped", Some(self.dropped as f32)),
            ("duration_s", Some(self.duration_s)),
            ("tof_valid_pct", self.tof_valid_pct),
            ("pitch_std_deg", self.pitch_std_deg),
            ("pitch_max_deg", self.pitch_max_deg),
            ("duty_rms", self.duty_rms),
            ("move_time_s", self.move_time_s),
            ("ref_travel_m", self.ref_travel_m),
            ("kf_travel_m", self.kf_travel_m),
            ("tof_travel_m", self.tof_travel_m),
            ("yaw_deg", self.yaw_deg),
            ("kf_error_m", self.kf_error_m),
            ("tof_error_m", self.tof_error_m),
            ("yaw_error_deg", self.yaw_error_deg),
            ("overshoot_m", self.overshoot_m),
            ("overshoot_deg", self.overshoot_deg),
            ("kf_std_m", self.kf_std_m),
            ("kf_max_dev_m", self.kf_max_dev_m),
            ("tof_std_m", self.tof_std_m),
        ]
    }
}

fn secs(us: i64) -> f32 {
    us as f32 * 1e-6
}

fn mean(values: impl IntoIterator<Item = f32>) -> Option<f32> {
    let (sum, n) = values.into_iter().fold((0.0, 0u32), |(s, n), v| (s + v, n + 1));
    (n > 0).then(|| sum / n as f32)
}

fn std(values: &[f32]) -> Option<f32> {
    let m = mean(values.iter().copied())?;
    mean(values.iter().map(|v| (v - m) * (v - m))).map(f32::sqrt)
}

fn median(mut values: Vec<f32>) -> Option<f32> {
    if values.is_empty() {
        return None;
    }
    values.sort_by(f32::total_cmp);
    let n = values.len();
    Some(if n % 2 == 1 { values[n / 2] } else { (values[n / 2 - 1] + values[n / 2]) / 2.0 })
}

fn max(values: impl IntoIterator<Item = f32>) -> Option<f32> {
    values.into_iter().reduce(f32::max)
}

fn diff(end: Option<f32>, start: Option<f32>) -> Option<f32> {
    Some(end? - start?)
}

/// The samples in the first second.
fn head(samples: &[Sample]) -> &[Sample] {
    let Some(first) = samples.first() else { return samples };
    let n = samples.iter().take_while(|s| s.t_us - first.t_us <= WINDOW_US).count();
    &samples[..n]
}

/// The samples in the last second.
fn tail(samples: &[Sample]) -> &[Sample] {
    let Some(last) = samples.last() else { return samples };
    let n = samples.iter().rev().take_while(|s| last.t_us - s.t_us <= WINDOW_US).count();
    &samples[samples.len() - n..]
}

/// Each ToF measurement once (a sample repeats the latest until the next one arrives).
fn tof_measurements(samples: &[Sample]) -> impl Iterator<Item = &Sample> {
    let mut last = None;
    samples.iter().filter(move |s| {
        let new = s.tof_t_us.is_some_and(|t| t > 0) && s.tof_t_us != last;
        last = s.tof_t_us;
        new
    })
}

/// Valid ToF wall distances, each measurement once.
fn tof_valid(samples: &[Sample]) -> Vec<f32> {
    tof_measurements(samples)
        .filter(|s| s.tof_result == Some(TofResult::Valid))
        .filter_map(|s| s.tof_x_m)
        .collect()
}

fn mean_of(samples: &[Sample], f: impl Fn(&Sample) -> Option<f32>) -> Option<f32> {
    mean(samples.iter().filter_map(f))
}

/// Heading change in degrees after each sample. From the robot's own heading (integrated at the
/// full loop rate) when every sample has it, else trapezoidal integration of the 50 Hz yaw rate.
fn yaw_path(samples: &[Sample]) -> Vec<f32> {
    if let Some(Some(start)) = samples.first().map(|s| s.yaw_deg) {
        if let Some(path) = samples.iter().map(|s| s.yaw_deg.map(|y| y - start)).collect() {
            return path;
        }
    }
    let mut angle = 0.0;
    let mut path = Vec::with_capacity(samples.len());
    for (i, s) in samples.iter().enumerate() {
        if i > 0 {
            let prev = &samples[i - 1];
            angle += (prev.yaw_rate_dps + s.yaw_rate_dps) / 2.0 * secs(s.t_us - prev.t_us);
        }
        path.push(angle);
    }
    path
}

/// The metrics of a test from the samples recorded during it.
pub fn analyze(spec: &TestSpec, samples: &[Sample], markers: &Markers) -> Metrics {
    let mut m = Metrics::default();
    let (Some(first), Some(last)) = (samples.first(), samples.last()) else {
        return m;
    };
    m.samples = samples.len() as u32;
    m.dropped = samples.iter().map(|s| s.dropped as u32).sum();
    m.duration_s = secs(last.t_us - first.t_us);

    let measured = tof_measurements(samples).count();
    let valid = tof_valid(samples).len();
    m.tof_valid_pct = (measured > 0).then(|| 100.0 * valid as f32 / measured as f32);
    let pitch: Vec<f32> = samples.iter().map(|s| s.pitch_deg - s.target_deg).collect();
    m.pitch_std_deg = std(&pitch);
    m.pitch_max_deg = max(pitch.iter().map(|p| p.abs()));
    m.duty_rms = mean(samples.iter().map(|s| (s.u_left * s.u_left + s.u_right * s.u_right) / 2.0)).map(f32::sqrt);

    if let TestKind::StandStill { .. } = spec.kind {
        let (start, end) = (head(samples), tail(samples));
        let start_x = mean_of(start, |s| s.kf_x_m);
        m.kf_travel_m = diff(mean_of(end, |s| s.kf_x_m), start_x);
        m.tof_travel_m = diff(median(tof_valid(start)), median(tof_valid(end)));
        m.yaw_deg = yaw_path(samples).last().copied();
        let xs: Vec<f32> = samples.iter().filter_map(|s| s.kf_x_m).collect();
        m.kf_std_m = std(&xs);
        m.kf_max_dev_m = start_x.and_then(|x0| max(xs.iter().map(|x| (x - x0).abs())));
        m.tof_std_m = std(&tof_valid(samples));
        return m;
    }

    let phases: Vec<Phase> = samples.iter().map(|s| markers.phase(spec, s)).collect();
    // Without a standing start (the robot never got the drive command) there is nothing to
    // measure from
    let Some(pre_end) = phases.iter().rposition(|&p| p == Phase::Pre) else {
        return m;
    };
    let first_move = phases.iter().position(|&p| p == Phase::Move);
    let first_settle = phases.iter().position(|&p| p == Phase::Settle);
    if let (Some(a), Some(b)) = (first_move, first_settle) {
        m.move_time_s = Some(secs(samples[b].t_us - samples[a].t_us));
    }
    if first_move.is_none() {
        return m;
    }

    let start = tail(&samples[..=pre_end]);
    let end = tail(samples);
    let start_x = mean_of(start, |s| s.kf_x_m);
    m.ref_travel_m = diff(mean_of(end, |s| s.ref_x_m), mean_of(start, |s| s.ref_x_m));
    m.kf_travel_m = diff(mean_of(end, |s| s.kf_x_m), start_x);
    m.tof_travel_m = diff(median(tof_valid(start)), median(tof_valid(end)));
    // From the last standing sample, so the start of the move is included
    let yaw = yaw_path(&samples[pre_end..]);
    m.yaw_deg = yaw.last().copied();

    let Some(cmd) = spec.commanded() else { return m };
    match spec.kind {
        TestKind::Drive { .. } => {
            m.kf_error_m = m.kf_travel_m.map(|t| t - cmd);
            m.tof_error_m = m.tof_travel_m.map(|t| t - cmd);
            m.overshoot_m = start_x.and_then(|x0| {
                let progress = samples[pre_end..].iter().filter_map(|s| s.kf_x_m).map(|x| (x - x0) * cmd.signum());
                max(progress).map(|p| (p - cmd.abs()).max(0.0))
            });
        }
        TestKind::Turn { .. } => {
            m.yaw_error_deg = m.yaw_deg.map(|y| y - cmd);
            m.overshoot_deg = max(yaw.iter().map(|y| y * cmd.signum())).map(|p| (p - cmd.abs()).max(0.0));
        }
        TestKind::StandStill { .. } => {}
    }
    m
}

// ---------------------------------------------------------------------------------------------
// Results
// ---------------------------------------------------------------------------------------------

/// One run, a line of `results.jsonl`.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct TestResult {
    pub id: u32,
    /// Unix time, seconds.
    pub started_at: u64,
    pub spec: TestSpec,
    /// Whether the robot's controller used the ToF.
    pub use_tof: bool,
    /// Why the test stopped early, `null` if it ran to the end.
    pub aborted: Option<String>,
    pub markers: Markers,
    pub metrics: Metrics,
}

fn cell<T: std::fmt::Display>(v: Option<T>) -> String {
    v.map(|v| v.to_string()).unwrap_or_default()
}

/// The samples of a run as CSV: the telemetry log's columns after the phase and the time since
/// the first sample.
pub fn samples_csv(spec: &TestSpec, markers: &Markers, samples: &[Sample]) -> String {
    let t0 = samples.first().map_or(0, |s| s.t_us);
    let mut out = format!("phase,t_s,{CSV_HEADER}\n");
    for s in samples {
        out.push_str(markers.phase(spec, s).as_str());
        out.push(',');
        out.push_str(&format!("{:.3},", secs(s.t_us - t0)));
        out.push_str(&s.csv_line());
    }
    out
}

const SUMMARY_HEADER: &str = "id,started_at,kind,distance_m,speed_mps,angle_deg,yaw_rate_dps,duration_s_cmd,settle_before_s,settle_after_s,use_tof,status,abort_reason";

/// One row per run.
pub fn summary_csv(results: &[TestResult]) -> String {
    let mut out = SUMMARY_HEADER.to_string();
    for (name, _) in Metrics::default().columns() {
        out.push(',');
        out.push_str(name);
    }
    out.push('\n');
    for r in results {
        let (mut distance, mut speed, mut angle, mut rate, mut duration) = (None, None, None, None, None);
        match r.spec.kind {
            TestKind::Drive { distance_m, speed_mps } => (distance, speed) = (Some(distance_m), Some(speed_mps)),
            TestKind::Turn { angle_deg, yaw_rate_dps } => (angle, rate) = (Some(angle_deg), Some(yaw_rate_dps)),
            TestKind::StandStill { duration_s } => duration = Some(duration_s),
        }
        let moves = duration.is_none();
        let reason = r.aborted.as_deref().unwrap_or("").replace([',', '\n'], ";");
        out.push_str(&format!(
            "{},{},{},{},{},{},{},{},{},{},{},{},{}",
            r.id,
            r.started_at,
            r.spec.kind.name(),
            cell(distance),
            cell(speed),
            cell(angle),
            cell(rate),
            cell(duration),
            cell(moves.then_some(r.spec.settle_before_s)),
            cell(moves.then_some(r.spec.settle_after_s)),
            r.use_tof as u8,
            if r.aborted.is_some() { "aborted" } else { "completed" },
            reason,
        ));
        for (_, v) in r.metrics.columns() {
            out.push(',');
            out.push_str(&cell(v));
        }
        out.push('\n');
    }
    out
}

/// The test results on disk: `results.jsonl` (one run per line) and each run's samples.
pub struct ResultStore {
    dir: PathBuf,
}

impl ResultStore {
    pub fn new(dir: PathBuf) -> Self {
        Self { dir }
    }

    pub fn dir(&self) -> &Path {
        &self.dir
    }

    fn index(&self) -> PathBuf {
        self.dir.join("results.jsonl")
    }

    pub fn samples_path(&self, r: &TestResult) -> PathBuf {
        self.dir.join(format!("run_{:03}_{}.csv", r.id, r.spec.kind.name()))
    }

    /// Every saved run, oldest first. No directory yet gives none; unreadable lines are skipped.
    pub fn load(&self) -> io::Result<Vec<TestResult>> {
        let text = match fs::read_to_string(self.index()) {
            Ok(t) => t,
            Err(e) if e.kind() == io::ErrorKind::NotFound => return Ok(Vec::new()),
            Err(e) => return Err(e),
        };
        Ok(text
            .lines()
            .filter(|l| !l.trim().is_empty())
            .filter_map(|l| match serde_json::from_str(l) {
                Ok(r) => Some(r),
                Err(e) => {
                    tracing::warn!("skipping a line of {}: {e}", self.index().display());
                    None
                }
            })
            .collect())
    }

    /// Write the run's samples and append it to the index.
    pub fn save(&self, r: &TestResult, samples: &[Sample]) -> io::Result<()> {
        fs::create_dir_all(&self.dir)?;
        fs::write(self.samples_path(r), samples_csv(&r.spec, &r.markers, samples))?;
        let mut line = serde_json::to_string(r).map_err(io::Error::other)?;
        line.push('\n');
        OpenOptions::new().create(true).append(true).open(self.index())?.write_all(line.as_bytes())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::segway::Mode;

    const DT_US: i64 = 20_000;

    fn spec(kind: TestKind) -> TestSpec {
        TestSpec { kind, settle_before_s: 2.0, settle_after_s: 3.0 }
    }

    fn sample(t_us: i64, version: u64) -> Sample {
        Sample {
            t_us,
            mode: Mode::Balancing,
            pitch_deg: 1.0,
            pitch_rate_dps: 0.0,
            yaw_rate_dps: 0.0,
            yaw_deg: None,
            target_deg: 1.0,
            u_left: 0.1,
            u_right: -0.1,
            accel: [0.0, 0.0, 1.0],
            gyro: [0.0; 3],
            loop_us: 150,
            rate_hz: 200.0,
            dropped: 0,
            link_ok: true,
            cmd_version: Some(version),
            use_tof: Some(true),
            tof_t_us: Some(t_us),
            tof_range_mm: Some(1000),
            tof_status: Some(0),
            tof_sigma_mm: Some(2.0),
            tof_signal_mcps: Some(4.0),
            tof_pitch_deg: Some(1.0),
            tof_x_m: Some(1.0),
            tof_result: Some(TofResult::Valid),
            kf_x_m: Some(0.0),
            kf_v_mps: Some(0.0),
            kf_pitch_deg: Some(0.0),
            kf_wall_m: Some(1.0),
            ref_x_m: Some(0.0),
            ref_v_mps: Some(0.0),
        }
    }

    /// A robot standing for `before` s on version 1, moving for `moving` s on version 2 with
    /// `f(t since the move started)` = (position, yaw rate), then on version 3 for `after` s.
    fn run(before: f32, moving: f32, after: f32, f: impl Fn(f32) -> (f32, f32)) -> Vec<Sample> {
        let us = |s: f32| (s * 1e6) as i64;
        let (t_move, t_stop, t_end) = (us(before), us(before + moving), us(before + moving + after));
        let mut out = Vec::new();
        let mut t = 0;
        while t <= t_end {
            let version = if t < t_move { 1 } else if t < t_stop { 2 } else { 3 };
            let (x, yaw_rate) = f(secs((t - t_move).max(0)).min(moving + after));
            let mut s = sample(1_000_000 + t, version);
            s.kf_x_m = Some(x);
            s.ref_x_m = Some(x);
            s.tof_x_m = Some(1.0 - x);
            s.yaw_rate_dps = yaw_rate;
            out.push(s);
            t += DT_US;
        }
        out
    }

    const MARKERS: Markers = Markers { v_move: Some(2), v_stop: Some(3) };

    fn close(a: Option<f32>, b: f32, tol: f32) -> bool {
        a.is_some_and(|a| (a - b).abs() <= tol)
    }

    #[test]
    fn spec_from_json_with_defaults() {
        let s: TestSpec = serde_json::from_str(r#"{"kind":"drive","distance_m":0.5,"speed_mps":0.25}"#).unwrap();
        assert_eq!(s, spec(TestKind::Drive { distance_m: 0.5, speed_mps: 0.25 }));
        assert!(s.validate().is_ok());
        let s: TestSpec = serde_json::from_str(r#"{"kind":"stand_still","duration_s":30}"#).unwrap();
        assert_eq!(s.kind, TestKind::StandStill { duration_s: 30.0 });
        assert!(serde_json::from_str::<TestSpec>(r#"{"kind":"dance"}"#).is_err());
        // Round trip, as stored in results.jsonl
        let json = serde_json::to_string(&s).unwrap();
        assert_eq!(serde_json::from_str::<TestSpec>(&json).unwrap(), s);
    }

    #[test]
    fn validation() {
        let drive = |d, v| spec(TestKind::Drive { distance_m: d, speed_mps: v }).validate();
        assert!(drive(-1.0, 0.1).is_ok());
        assert!(drive(0.0, 0.1).is_err());
        assert!(drive(0.5, MAX_SPEED_MPS + 0.01).is_err());
        assert!(drive(f32::NAN, 0.1).is_err());
        let turn = |a, r| spec(TestKind::Turn { angle_deg: a, yaw_rate_dps: r }).validate();
        assert!(turn(-90.0, 45.0).is_ok());
        assert!(turn(90.0, MAX_YAW_RATE_DPS + 1.0).is_err());
        assert!(spec(TestKind::StandStill { duration_s: 2.0 }).validate().is_err());
        let short = TestSpec { settle_after_s: 0.5, ..spec(TestKind::Turn { angle_deg: 90.0, yaw_rate_dps: 45.0 }) };
        assert!(short.validate().is_err());
    }

    #[test]
    fn plans() {
        let p = spec(TestKind::Drive { distance_m: -0.6, speed_mps: 0.2 }).plan();
        assert_eq!((p.speed_mps, p.yaw_rate_dps), (-0.2, 0.0));
        assert!((p.move_s - 3.0).abs() < 1e-5);
        assert!((p.total_s() - 8.0).abs() < 1e-5);
        let p = spec(TestKind::Turn { angle_deg: 90.0, yaw_rate_dps: 45.0 }).plan();
        assert_eq!((p.speed_mps, p.yaw_rate_dps, p.move_s), (0.0, 45.0, 2.0));
        let p = spec(TestKind::StandStill { duration_s: 30.0 }).plan();
        assert_eq!((p.before_s, p.move_s, p.after_s), (0.0, 30.0, 0.0));
    }

    #[test]
    fn phases_follow_the_robots_command_version() {
        let s = spec(TestKind::Drive { distance_m: 0.5, speed_mps: 0.25 });
        let phase = |v, m: Markers| m.phase(&s, &sample(0, v));
        assert_eq!(phase(1, MARKERS), Phase::Pre);
        assert_eq!(phase(2, MARKERS), Phase::Move);
        assert_eq!(phase(3, MARKERS), Phase::Settle);
        assert_eq!(phase(9, MARKERS), Phase::Settle);
        // Aborted while moving: no halt version
        assert_eq!(phase(5, Markers { v_move: Some(2), v_stop: None }), Phase::Move);
        assert_eq!(phase(5, Markers::default()), Phase::Pre);
        let still = spec(TestKind::StandStill { duration_s: 10.0 });
        assert_eq!(MARKERS.phase(&still, &sample(0, 1)), Phase::Hold);
    }

    #[test]
    fn drive_metrics() {
        // 0.5 m at 0.25 m/s with a 5 cm overshoot that settles back
        let samples = run(2.0, 2.0, 3.0, |t| {
            let x = if t < 2.0 { 0.25 * t } else { 0.5 + 0.05 * (-(t - 2.0) * 3.0).exp() };
            (x, 0.0)
        });
        let s = spec(TestKind::Drive { distance_m: 0.5, speed_mps: 0.25 });
        let m = analyze(&s, &samples, &MARKERS);
        assert_eq!(m.samples as usize, samples.len());
        assert!(close(Some(m.duration_s), 7.0, 0.01));
        assert!(close(m.move_time_s, 2.0, 0.021), "{:?}", m.move_time_s);
        assert!(close(m.kf_travel_m, 0.5, 0.002), "{:?}", m.kf_travel_m);
        assert!(close(m.ref_travel_m, 0.5, 0.002));
        assert!(close(m.tof_travel_m, 0.5, 0.002), "{:?}", m.tof_travel_m);
        assert!(close(m.kf_error_m, 0.0, 0.002));
        assert!(close(m.overshoot_m, 0.05, 0.003), "{:?}", m.overshoot_m);
        assert!(close(m.yaw_deg, 0.0, 1e-6));
        assert!(close(m.pitch_std_deg, 0.0, 1e-6));
        assert!(close(m.duty_rms, 0.1, 1e-6));
        assert!(close(m.tof_valid_pct, 100.0, 1e-3));
        assert_eq!(m.yaw_error_deg, None);
    }

    #[test]
    fn backwards_drive_is_negative() {
        let samples = run(2.0, 2.0, 3.0, |t| (-0.25 * t.min(2.0), 0.0));
        let s = spec(TestKind::Drive { distance_m: -0.5, speed_mps: 0.25 });
        let m = analyze(&s, &samples, &MARKERS);
        assert!(close(m.kf_travel_m, -0.5, 0.002));
        assert!(close(m.tof_travel_m, -0.5, 0.002));
        assert!(close(m.overshoot_m, 0.0, 1e-6));
    }

    #[test]
    fn turn_metrics() {
        // 90° at 45°/s, a bit too far
        let samples = run(2.0, 2.0, 3.0, |t| (0.0, if t < 2.0 { 46.0 } else { 0.0 }));
        let s = spec(TestKind::Turn { angle_deg: 90.0, yaw_rate_dps: 45.0 });
        let m = analyze(&s, &samples, &MARKERS);
        assert!(close(m.yaw_deg, 92.0, 0.5), "{:?}", m.yaw_deg);
        assert!(close(m.yaw_error_deg, 2.0, 0.5));
        assert!(close(m.overshoot_deg, 2.0, 0.5));
        assert!(close(m.kf_travel_m, 0.0, 1e-6));
        assert_eq!(m.kf_error_m, None);
    }

    #[test]
    fn turn_uses_the_robots_heading() {
        // The 50 Hz rate says 92°, the robot's own heading says 88°: the heading wins
        let mut samples = run(2.0, 2.0, 3.0, |t| (0.0, if t < 2.0 { 46.0 } else { 0.0 }));
        for s in &mut samples {
            let moved = secs(s.t_us - 3_000_000).clamp(0.0, 2.0);
            s.yaw_deg = Some(100.0 + 44.0 * moved);
        }
        let s = spec(TestKind::Turn { angle_deg: 90.0, yaw_rate_dps: 45.0 });
        let m = analyze(&s, &samples, &MARKERS);
        assert!(close(m.yaw_deg, 88.0, 0.01), "{:?}", m.yaw_deg);
        // One sample without it: fall back to the rate
        samples[150].yaw_deg = None;
        assert!(close(analyze(&s, &samples, &MARKERS).yaw_deg, 92.0, 0.5));
    }

    #[test]
    fn stand_still_metrics() {
        // Creeps 1 cm forward over 10 s, the ToF agrees; one invalid ToF reading
        let mut samples = run(0.0, 10.0, 0.0, |t| (0.001 * t, 0.0));
        let mid = samples.len() / 2;
        samples[mid].tof_result = Some(TofResult::Floor);
        samples[mid].tof_x_m = None;
        let s = spec(TestKind::StandStill { duration_s: 10.0 });
        let m = analyze(&s, &samples, &Markers::default());
        assert!(close(m.kf_travel_m, 0.009, 0.0005), "{:?}", m.kf_travel_m);
        assert!(close(m.tof_travel_m, 0.009, 0.0005), "{:?}", m.tof_travel_m);
        assert!(close(m.kf_max_dev_m, 0.0095, 0.0005), "{:?}", m.kf_max_dev_m);
        assert!(close(m.kf_std_m, 0.01 / 12f32.sqrt(), 0.0003), "{:?}", m.kf_std_m);
        assert!(m.tof_valid_pct.unwrap() < 100.0);
        assert_eq!(m.move_time_s, None);
    }

    #[test]
    fn no_samples_or_no_move() {
        let s = spec(TestKind::Drive { distance_m: 0.5, speed_mps: 0.25 });
        assert_eq!(analyze(&s, &[], &MARKERS), Metrics::default());
        // Aborted before the drive command went out
        let samples = run(1.0, 0.0, 0.0, |_| (0.0, 0.0));
        let m = analyze(&s, &samples, &Markers::default());
        assert_eq!(m.samples as usize, samples.len());
        assert_eq!(m.kf_travel_m, None);
    }

    #[test]
    fn csv_columns_line_up() {
        let s = spec(TestKind::Drive { distance_m: 0.5, speed_mps: 0.25 });
        let samples = run(1.0, 1.0, 1.0, |t| (0.25 * t.min(1.0), 0.0));
        let csv = samples_csv(&s, &MARKERS, &samples);
        let mut lines = csv.lines();
        let width = lines.next().unwrap().split(',').count();
        assert!(csv.lines().all(|l| l.split(',').count() == width));
        assert!(lines.next().unwrap().starts_with("pre,0.000,"));
        assert!(csv.lines().last().unwrap().starts_with("settle,3.000,"));

        let r = TestResult {
            id: 1,
            started_at: 1_700_000_000,
            spec: s,
            use_tof: false,
            aborted: Some("robot fallen, again".into()),
            markers: MARKERS,
            metrics: analyze(&s, &samples, &MARKERS),
        };
        let summary = summary_csv(&[r]);
        let rows: Vec<_> = summary.lines().collect();
        assert_eq!(rows.len(), 2);
        assert_eq!(rows[0].split(',').count(), rows[1].split(',').count());
        assert!(rows[1].starts_with("1,1700000000,drive,0.5,0.25,,,,2,3,0,aborted,robot fallen; again,"));
    }

    #[test]
    fn store_round_trip() {
        let dir = std::env::temp_dir().join(format!("segway-tests-{}", std::process::id()));
        let store = ResultStore::new(dir.clone());
        assert!(store.load().unwrap().is_empty());
        let s = spec(TestKind::Turn { angle_deg: -90.0, yaw_rate_dps: 45.0 });
        let samples = run(1.0, 2.0, 1.0, |t| (0.0, if t < 2.0 { -45.0 } else { 0.0 }));
        let mut r = TestResult {
            id: 7,
            started_at: 1,
            spec: s,
            use_tof: true,
            aborted: None,
            markers: MARKERS,
            metrics: analyze(&s, &samples, &MARKERS),
        };
        store.save(&r, &samples).unwrap();
        r.id = 8;
        store.save(&r, &samples).unwrap();
        fs::write(dir.join("results.jsonl"), fs::read_to_string(dir.join("results.jsonl")).unwrap() + "garbage\n").unwrap();
        let loaded = store.load().unwrap();
        assert_eq!(loaded.len(), 2);
        assert_eq!(loaded[1], r);
        assert!(store.samples_path(&r).ends_with("run_008_turn.csv"));
        assert_eq!(fs::read_to_string(store.samples_path(&r)).unwrap().lines().count(), samples.len() + 1);
        fs::remove_dir_all(&dir).unwrap();
    }
}
