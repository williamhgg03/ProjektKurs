// Segway state held by the server: the command the robot long-polls for (`Command`, same shape
// as in the firmware's shared.rs) and the telemetry it uploads (`Sample`, the firmware's
// `Telemetry`). The most recent samples stay in memory for the web page, and every sample is
// also appended to a CSV file for offline analysis.

use std::collections::VecDeque;
use std::fmt;
use std::fs::{File, OpenOptions};
use std::io::{self, BufRead, Write};
use std::path::{Path, PathBuf};
use std::time::{Duration, Instant};

use serde::{Deserialize, Serialize};

// Same limits the firmware clamps to (SegwayCode/src/config.rs), rejected here so the web page
// shows an error instead of the robot silently doing less than asked.
pub const MAX_TRIM_DEG: f32 = 10.0;
pub const MAX_SPEED_MPS: f32 = 0.3;
pub const MAX_YAW_RATE_DPS: f32 = 90.0;
/// Motor supply: the LQR can't be told to expect more volts than there are.
pub const MOTOR_SUPPLY_V: f32 = 9.0;

// ---------------------------------------------------------------------------------------------
// Command
// ---------------------------------------------------------------------------------------------

/// LQR weights by Bryson's rule: the largest acceptable deviation of each state and of the
/// motor voltage. Same as `lqr::Tuning` in the firmware, which designs the gains from it.
/// Smaller limits make the robot fight that quantity harder.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct LqrTuning {
    pub max_position_m: f32,
    pub max_pitch_deg: f32,
    pub max_speed_mps: f32,
    pub max_pitch_rate_dps: f32,
    pub max_volts: f32,
}

impl Default for LqrTuning {
    /// The firmware's defaults (lqr::Tuning::DEFAULT).
    fn default() -> Self {
        Self {
            max_position_m: 0.3,
            max_pitch_deg: 20.0,
            max_speed_mps: 0.5,
            max_pitch_rate_dps: 150.0,
            max_volts: 9.0,
        }
    }
}

/// What the robot should do. Body of `GET /device/segway`.
#[derive(Debug, Clone, Copy, Default, PartialEq, Serialize)]
pub struct Command {
    /// Increases on every change, used for the long-poll.
    pub version: u64,
    /// Motors may run. Always starts off when the server starts.
    pub enabled: bool,
    /// The pitch that counts as upright, in degrees.
    pub trim_deg: f32,
    /// Driving: forward speed (+ forward). Reset by the dead-man timeout.
    pub speed_mps: f32,
    /// Driving: turn rate (+ left). Reset by the dead-man timeout.
    pub yaw_rate_dps: f32,
    pub lqr: LqrTuning,
    /// The robot's Kalman filter uses the ToF wall distance. Starts on when the server starts.
    pub use_tof: bool,
}

/// The part of the command worth keeping across server restarts.
#[derive(Debug, Clone, Copy, Default, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct Settings {
    pub trim_deg: f32,
    pub lqr: LqrTuning,
}

/// Partial update from the web page, omitted fields are left unchanged.
#[derive(Debug, Clone, Default, Deserialize)]
pub struct CommandUpdate {
    pub enabled: Option<bool>,
    pub trim_deg: Option<f32>,
    pub max_position_m: Option<f32>,
    pub max_pitch_deg: Option<f32>,
    pub max_speed_mps: Option<f32>,
    pub max_pitch_rate_dps: Option<f32>,
    pub max_volts: Option<f32>,
    pub use_tof: Option<bool>,
}

/// Driving input from the web page. Has to be repeated while held (see the dead-man timeout).
#[derive(Debug, Clone, Copy, Default, Deserialize)]
pub struct Drive {
    pub speed_mps: f32,
    pub yaw_rate_dps: f32,
}

#[derive(Debug, PartialEq)]
pub enum CommandError {
    OutOfRange {
        field: &'static str,
        value: f32,
        min: f32,
        max: f32,
    },
}

impl fmt::Display for CommandError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            CommandError::OutOfRange {
                field,
                value,
                min,
                max,
            } => write!(f, "{field} = {value} is outside {min}..={max}"),
        }
    }
}

impl std::error::Error for CommandError {}

fn check(field: &'static str, value: f32, min: f32, max: f32) -> Result<f32, CommandError> {
    // NaN and infinity fail the range check too
    if value >= min && value <= max {
        Ok(value)
    } else {
        Err(CommandError::OutOfRange {
            field,
            value,
            min,
            max,
        })
    }
}

fn check_opt(field: &'static str, value: Option<f32>, min: f32, max: f32) -> Result<Option<f32>, CommandError> {
    value.map(|v| check(field, v, min, max)).transpose()
}

impl Command {
    /// Disabled and standing still, with the saved trim and tuning.
    pub fn from_settings(settings: Settings) -> Self {
        Self {
            trim_deg: settings.trim_deg,
            lqr: settings.lqr,
            use_tof: true,
            ..Default::default()
        }
    }

    pub fn settings(&self) -> Settings {
        Settings {
            trim_deg: self.trim_deg,
            lqr: self.lqr,
        }
    }

    /// Apply a partial update. Everything is validated before anything changes.
    /// Returns whether the command changed. Does not touch `version`, the caller bumps it.
    pub fn apply(&mut self, u: &CommandUpdate) -> Result<bool, CommandError> {
        let trim = check_opt("trim_deg", u.trim_deg, -MAX_TRIM_DEG, MAX_TRIM_DEG)?;
        // Zero would mean an infinite weight, the firmware rejects it
        let position = check_opt("max_position_m", u.max_position_m, 0.005, 10.0)?;
        let pitch = check_opt("max_pitch_deg", u.max_pitch_deg, 0.5, 45.0)?;
        let speed = check_opt("max_speed_mps", u.max_speed_mps, 0.01, 5.0)?;
        let pitch_rate = check_opt("max_pitch_rate_dps", u.max_pitch_rate_dps, 1.0, 2000.0)?;
        let volts = check_opt("max_volts", u.max_volts, 0.1, MOTOR_SUPPLY_V)?;

        let before = *self;
        if let Some(enabled) = u.enabled {
            self.enabled = enabled;
            if !enabled {
                // Don't start driving off with an old command when re-enabled
                self.speed_mps = 0.0;
                self.yaw_rate_dps = 0.0;
            }
        }
        if let Some(v) = trim {
            self.trim_deg = v;
        }
        if let Some(v) = u.use_tof {
            self.use_tof = v;
        }
        let t = &mut self.lqr;
        for (value, field) in [
            (position, &mut t.max_position_m),
            (pitch, &mut t.max_pitch_deg),
            (speed, &mut t.max_speed_mps),
            (pitch_rate, &mut t.max_pitch_rate_dps),
            (volts, &mut t.max_volts),
        ] {
            if let Some(v) = value {
                *field = v;
            }
        }
        Ok(*self != before)
    }

    pub fn drive(&mut self, d: Drive) -> Result<bool, CommandError> {
        let speed = check("speed_mps", d.speed_mps, -MAX_SPEED_MPS, MAX_SPEED_MPS)?;
        let yaw_rate = check("yaw_rate_dps", d.yaw_rate_dps, -MAX_YAW_RATE_DPS, MAX_YAW_RATE_DPS)?;
        let before = *self;
        self.speed_mps = speed;
        self.yaw_rate_dps = yaw_rate;
        Ok(*self != before)
    }

    /// Stop driving (speed and turn back to zero), still balancing in place.
    pub fn halt(&mut self) -> bool {
        let before = *self;
        self.speed_mps = 0.0;
        self.yaw_rate_dps = 0.0;
        *self != before
    }

    /// Emergency stop: motors off. The robot will fall over.
    pub fn stop(&mut self) -> bool {
        let before = *self;
        self.enabled = false;
        self.speed_mps = 0.0;
        self.yaw_rate_dps = 0.0;
        *self != before
    }

    pub fn is_driving(&self) -> bool {
        self.speed_mps != 0.0 || self.yaw_rate_dps != 0.0
    }
}

/// Saved settings from `path`. A missing file gives the defaults (all zero).
pub fn load_settings(path: &Path) -> io::Result<Settings> {
    match std::fs::read(path) {
        Ok(bytes) => serde_json::from_slice(&bytes).map_err(io::Error::other),
        Err(e) if e.kind() == io::ErrorKind::NotFound => Ok(Settings::default()),
        Err(e) => Err(e),
    }
}

pub fn save_settings(path: &Path, settings: &Settings) -> io::Result<()> {
    let json = serde_json::to_vec_pretty(settings).map_err(io::Error::other)?;
    std::fs::write(path, json)
}

// ---------------------------------------------------------------------------------------------
// Telemetry
// ---------------------------------------------------------------------------------------------

/// The firmware's control mode (`Mode` in shared.rs).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Mode {
    Calibrating,
    Disabled,
    Armed,
    Balancing,
    Fallen,
    Fault,
    /// A mode added to the firmware after this server was built.
    #[serde(other)]
    Unknown,
}

impl Mode {
    pub(crate) fn as_str(self) -> &'static str {
        match self {
            Mode::Calibrating => "calibrating",
            Mode::Disabled => "disabled",
            Mode::Armed => "armed",
            Mode::Balancing => "balancing",
            Mode::Fallen => "fallen",
            Mode::Fault => "fault",
            Mode::Unknown => "unknown",
        }
    }
}

/// One control tick, same shape as `Telemetry` in the firmware's shared.rs.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct Sample {
    /// Microseconds since the chip booted.
    pub t_us: i64,
    pub mode: Mode,
    pub pitch_deg: f32,
    pub pitch_rate_dps: f32,
    pub yaw_rate_dps: f32,
    /// Heading integrated on the robot since boot, + left. Missing from older firmware.
    #[serde(default)]
    pub yaw_deg: Option<f32>,
    pub target_deg: f32,
    pub u_left: f32,
    pub u_right: f32,
    /// Raw sensor frame: g and deg/s (gyro bias not removed).
    pub accel: [f32; 3],
    pub gyro: [f32; 3],
    pub loop_us: u16,
    /// Measured control loop rate (= IMU sample rate). Missing from older firmware -> 0.
    #[serde(default)]
    pub rate_hz: f32,
    pub dropped: u16,
    pub link_ok: bool,
    /// Version of the command the robot acted on, missing from older firmware.
    #[serde(default)]
    pub cmd_version: Option<u64>,
    /// Whether the robot's controller used the ToF, missing from older firmware.
    #[serde(default)]
    pub use_tof: Option<bool>,

    // Latest ToF wall measurement (firmware control/wall.rs). All missing from older firmware.
    /// Middle of the measurement window, microseconds since the chip booted. Repeats until
    /// the next measurement (~40 Hz vs 50 Hz samples).
    #[serde(default)]
    pub tof_t_us: Option<i64>,
    /// Raw range of the target used.
    #[serde(default)]
    pub tof_range_mm: Option<i16>,
    /// ST range status, 0 = valid, 255 = none.
    #[serde(default)]
    pub tof_status: Option<u8>,
    #[serde(default)]
    pub tof_sigma_mm: Option<f32>,
    #[serde(default)]
    pub tof_signal_mcps: Option<f32>,
    /// Mean pitch during the measurement, used for the correction.
    #[serde(default)]
    pub tof_pitch_deg: Option<f32>,
    /// Horizontal distance from the wheel axle to the wall, null when rejected.
    #[serde(default)]
    pub tof_x_m: Option<f32>,
    #[serde(default)]
    pub tof_result: Option<TofResult>,

    // The controller's Kalman filter and reference, null while not balancing.
    /// Axle position since balancing started, m.
    #[serde(default)]
    pub kf_x_m: Option<f32>,
    #[serde(default)]
    pub kf_v_mps: Option<f32>,
    /// Pitch relative to the trim.
    #[serde(default)]
    pub kf_pitch_deg: Option<f32>,
    /// Wall position along the ToF axis, same frame as kf_x_m.
    #[serde(default)]
    pub kf_wall_m: Option<f32>,
    /// Where the driving command wants the robot.
    #[serde(default)]
    pub ref_x_m: Option<f32>,
    #[serde(default)]
    pub ref_v_mps: Option<f32>,
}

/// Outcome of a ToF measurement, same as `WallResult` in the firmware's control/wall.rs.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum TofResult {
    Valid,
    SensorDown,
    Stale,
    NoTarget,
    Status,
    Sigma,
    Signal,
    Floor,
    Pitch,
    PitchSpread,
    Jump,
    /// A reason added to the firmware after this server was built.
    #[serde(other)]
    Unknown,
}

impl TofResult {
    pub(crate) fn as_str(self) -> &'static str {
        match self {
            TofResult::Valid => "valid",
            TofResult::SensorDown => "sensor_down",
            TofResult::Stale => "stale",
            TofResult::NoTarget => "no_target",
            TofResult::Status => "status",
            TofResult::Sigma => "sigma",
            TofResult::Signal => "signal",
            TofResult::Floor => "floor",
            TofResult::Pitch => "pitch",
            TofResult::PitchSpread => "pitch_spread",
            TofResult::Jump => "jump",
            TofResult::Unknown => "unknown",
        }
    }
}

pub const CSV_HEADER: &str = "t_us,mode,pitch_deg,pitch_rate_dps,yaw_rate_dps,yaw_deg,target_deg,u_left,u_right,ax,ay,az,gx,gy,gz,loop_us,rate_hz,dropped,link_ok,cmd_version,use_tof,tof_t_us,tof_range_mm,tof_status,tof_sigma_mm,tof_signal_mcps,tof_pitch_deg,tof_x_m,tof_result,kf_x_m,kf_v_mps,kf_pitch_deg,kf_wall_m,ref_x_m,ref_v_mps";

/// Empty CSV cell for a missing value.
fn cell<T: fmt::Display>(v: Option<T>) -> String {
    v.map(|v| v.to_string()).unwrap_or_default()
}

impl Sample {
    pub(crate) fn csv_line(&self) -> String {
        let [ax, ay, az] = self.accel;
        let [gx, gy, gz] = self.gyro;
        format!(
            "{},{},{},{},{},{},{},{},{},{},{},{},{},{},{},{},{},{},{},{},{},{},{},{},{},{},{},{},{},{},{},{},{},{},{}\n",
            self.t_us,
            self.mode.as_str(),
            self.pitch_deg,
            self.pitch_rate_dps,
            self.yaw_rate_dps,
            cell(self.yaw_deg),
            self.target_deg,
            self.u_left,
            self.u_right,
            ax,
            ay,
            az,
            gx,
            gy,
            gz,
            self.loop_us,
            self.rate_hz,
            self.dropped,
            self.link_ok as u8,
            cell(self.cmd_version),
            cell(self.use_tof.map(u8::from)),
            cell(self.tof_t_us),
            cell(self.tof_range_mm),
            cell(self.tof_status),
            cell(self.tof_sigma_mm),
            cell(self.tof_signal_mcps),
            cell(self.tof_pitch_deg),
            cell(self.tof_x_m),
            cell(self.tof_result.map(TofResult::as_str)),
            cell(self.kf_x_m),
            cell(self.kf_v_mps),
            cell(self.kf_pitch_deg),
            cell(self.kf_wall_m),
            cell(self.ref_x_m),
            cell(self.ref_v_mps),
        )
    }
}

/// Samples kept in memory, 2 minutes at the robot's 50 Hz.
pub const MAX_RECENT: usize = 6000;

#[derive(Default)]
pub struct TelemetryLog {
    recent: VecDeque<Sample>,
    /// Samples received since the server started. Sample `i` (counting from 0) has
    /// sequence number `i`, so this is also the sequence number of the next one.
    total: u64,
    last_batch: Option<Instant>,
    csv: Option<(PathBuf, File)>,
    /// Every sample since `start_recording`, for a test run (not limited to MAX_RECENT).
    recording: Option<Vec<Sample>>,
}

impl TelemetryLog {
    /// Log that also appends to `path`, writing the header only if the file is new or empty.
    /// A file with different columns (from an older version) is moved aside first, so the
    /// columns never mix.
    pub fn with_csv(path: &Path) -> io::Result<Self> {
        if let Ok(existing) = File::open(path) {
            let mut header = String::new();
            io::BufReader::new(existing).read_line(&mut header)?;
            let header = header.trim_end();
            if !header.is_empty() && header != CSV_HEADER {
                let secs = std::time::SystemTime::now()
                    .duration_since(std::time::UNIX_EPOCH)
                    .map_or(0, |d| d.as_secs());
                let old = path.with_extension(format!("{secs}.csv"));
                std::fs::rename(path, &old)?;
                tracing::info!("{} has other columns, moved it to {}", path.display(), old.display());
            }
        }
        let mut file = OpenOptions::new().create(true).append(true).open(path)?;
        if file.metadata()?.len() == 0 {
            writeln!(file, "{CSV_HEADER}")?;
        }
        Ok(Self {
            csv: Some((path.to_path_buf(), file)),
            ..Default::default()
        })
    }

    /// Store a batch. The samples are kept in memory even if writing the CSV fails.
    pub fn push_batch(&mut self, samples: &[Sample]) -> io::Result<()> {
        self.last_batch = Some(Instant::now());
        self.total += samples.len() as u64;
        for s in samples {
            if self.recent.len() == MAX_RECENT {
                self.recent.pop_front();
            }
            self.recent.push_back(*s);
        }
        if let Some(rec) = &mut self.recording {
            rec.extend_from_slice(samples);
        }

        if let Some((_, file)) = &mut self.csv {
            let lines: String = samples.iter().map(Sample::csv_line).collect();
            file.write_all(lines.as_bytes())?;
        }
        Ok(())
    }

    /// Start keeping every new sample, dropping an unfinished recording.
    pub fn start_recording(&mut self) {
        self.recording = Some(Vec::new());
    }

    /// The samples since `start_recording`, and stop recording.
    pub fn take_recording(&mut self) -> Vec<Sample> {
        self.recording.take().unwrap_or_default()
    }

    /// The newest sample, if any.
    pub fn latest(&self) -> Option<&Sample> {
        self.recent.back()
    }

    pub fn total(&self) -> u64 {
        self.total
    }

    /// Time since the robot last uploaded, `None` if it never has.
    pub fn age(&self) -> Option<Duration> {
        self.last_batch.map(|t| t.elapsed())
    }

    pub fn csv_path(&self) -> Option<&Path> {
        self.csv.as_ref().map(|(p, _)| p.as_path())
    }

    /// The newest (at most `limit`) samples with a sequence number `>= since`.
    /// With no `since`, or one from before a server restart (`since > total`), it
    /// returns the newest `limit` samples.
    pub fn since(&self, since: Option<u64>, limit: usize) -> Vec<Sample> {
        let first_seq = self.total - self.recent.len() as u64;
        let available = match since {
            Some(s) if s <= self.total => {
                let skip = s.saturating_sub(first_seq) as usize;
                self.recent.len() - skip
            }
            _ => self.recent.len(),
        };
        let n = available.min(limit);
        self.recent.range(self.recent.len() - n..).copied().collect()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn sample(t_us: i64) -> Sample {
        Sample {
            t_us,
            mode: Mode::Balancing,
            pitch_deg: 0.5,
            pitch_rate_dps: -1.0,
            yaw_rate_dps: 0.0,
            yaw_deg: Some(0.0),
            target_deg: 1.0,
            u_left: 0.1,
            u_right: 0.1,
            accel: [0.0, 0.0, 1.0],
            gyro: [0.5, -0.25, 0.0],
            loop_us: 150,
            rate_hz: 200.0,
            dropped: 0,
            link_ok: true,
            cmd_version: Some(1),
            use_tof: Some(true),
            tof_t_us: Some(t_us),
            tof_range_mm: Some(512),
            tof_status: Some(0),
            tof_sigma_mm: Some(2.5),
            tof_signal_mcps: Some(4.0),
            tof_pitch_deg: Some(0.5),
            tof_x_m: Some(0.53),
            tof_result: Some(TofResult::Valid),
            kf_x_m: Some(0.01),
            kf_v_mps: Some(0.0),
            kf_pitch_deg: Some(0.4),
            kf_wall_m: Some(0.54),
            ref_x_m: Some(0.0),
            ref_v_mps: Some(0.0),
        }
    }

    fn log_with(n: i64) -> TelemetryLog {
        let mut log = TelemetryLog::default();
        let samples: Vec<_> = (0..n).map(sample).collect();
        log.push_batch(&samples).unwrap();
        log
    }

    fn times(samples: &[Sample]) -> Vec<i64> {
        samples.iter().map(|s| s.t_us).collect()
    }

    #[test]
    fn device_json_matches_firmware() {
        let cmd = Command {
            version: 3,
            enabled: true,
            trim_deg: 1.5,
            speed_mps: 0.0,
            yaw_rate_dps: 0.0,
            // Exactly representable in f32, so the JSON compares equal
            lqr: LqrTuning { max_position_m: 0.125, max_pitch_deg: 8.0, max_speed_mps: 0.25, max_pitch_rate_dps: 60.0, max_volts: 9.0 },
            use_tof: true,
        };
        let json = serde_json::to_value(cmd).unwrap();
        assert_eq!(
            json,
            serde_json::json!({
                "version": 3, "enabled": true, "trim_deg": 1.5, "speed_mps": 0.0, "yaw_rate_dps": 0.0,
                "use_tof": true,
                "lqr": {"max_position_m": 0.125, "max_pitch_deg": 8.0, "max_speed_mps": 0.25,
                        "max_pitch_rate_dps": 60.0, "max_volts": 9.0}
            })
        );
    }

    #[test]
    fn parses_firmware_telemetry() {
        let body = r#"{"t_us":12345678,"mode":"balancing","pitch_deg":0.4,"pitch_rate_dps":-2.1,
            "yaw_rate_dps":0.0,"target_deg":1.5,"u_left":0.12,"u_right":0.12,
            "accel":[0.0,0.0,1.0],"gyro":[0.1,-2.0,0.0],"loop_us":180,"rate_hz":199.8,"dropped":0,"link_ok":true}"#;
        let s: Sample = serde_json::from_str(body).unwrap();
        assert_eq!(s.mode, Mode::Balancing);
        assert_eq!(s.accel, [0.0, 0.0, 1.0]);

        let future: Sample = serde_json::from_str(&body.replace("balancing", "dancing")).unwrap();
        assert_eq!(future.mode, Mode::Unknown);
        // Firmware without the ToF or the test fields
        assert_eq!(s.cmd_version, None);
        assert_eq!(s.use_tof, None);
        assert_eq!(s.tof_x_m, None);
        assert_eq!(s.tof_result, None);
    }

    #[test]
    fn parses_firmware_tof_fields() {
        let body = r#"{"t_us":1,"mode":"balancing","pitch_deg":0.4,"pitch_rate_dps":0.0,
            "yaw_rate_dps":0.0,"target_deg":0.0,"u_left":0.0,"u_right":0.0,
            "accel":[0.0,0.0,1.0],"gyro":[0.0,0.0,0.0],"loop_us":180,"rate_hz":200.0,"dropped":0,
            "link_ok":true,"tof_t_us":990000,"tof_range_mm":1050,"tof_status":0,"tof_sigma_mm":3.5,
            "tof_signal_mcps":2.25,"tof_pitch_deg":0.3,"tof_x_m":null,"tof_result":"floor"}"#;
        let s: Sample = serde_json::from_str(body).unwrap();
        assert_eq!(s.tof_range_mm, Some(1050));
        assert_eq!(s.tof_x_m, None);
        assert_eq!(s.tof_result, Some(TofResult::Floor));
        assert!(s.csv_line().trim_end().ends_with(",0.3,,floor,,,,,,"));

        let valid: Sample =
            serde_json::from_str(&body.replace("null", "0.83").replace("floor", "valid")).unwrap();
        assert_eq!(valid.tof_x_m, Some(0.83));
        let future: Sample = serde_json::from_str(&body.replace("floor", "mirror")).unwrap();
        assert_eq!(future.tof_result, Some(TofResult::Unknown));
    }

    #[test]
    fn csv_with_old_columns_is_moved_aside() {
        let dir = std::env::temp_dir().join(format!("segway-csv-test-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let path = dir.join("log.csv");
        std::fs::write(&path, "t_us,mode\n1,balancing\n").unwrap();

        let mut log = TelemetryLog::with_csv(&path).unwrap();
        log.push_batch(&[sample(7)]).unwrap();
        let text = std::fs::read_to_string(&path).unwrap();
        assert!(text.starts_with(CSV_HEADER));
        assert_eq!(text.lines().count(), 2);
        let moved: Vec<_> = std::fs::read_dir(&dir).unwrap().filter_map(Result::ok).collect();
        assert_eq!(moved.len(), 2);

        // Same columns: appended, not moved
        drop(log);
        TelemetryLog::with_csv(&path).unwrap().push_batch(&[sample(8)]).unwrap();
        assert_eq!(std::fs::read_to_string(&path).unwrap().lines().count(), 3);
        std::fs::remove_dir_all(&dir).unwrap();
    }

    #[test]
    fn csv_line_matches_header() {
        let line = sample(7).csv_line();
        assert_eq!(line.trim_end().split(',').count(), CSV_HEADER.split(',').count());
        assert!(line.starts_with("7,balancing,"));
    }

    #[test]
    fn update_validates_before_changing_anything() {
        let mut cmd = Command::default();
        let bad = CommandUpdate {
            enabled: Some(true),
            max_pitch_deg: Some(5.0),
            max_volts: Some(0.0),
            ..Default::default()
        };
        assert!(matches!(cmd.apply(&bad), Err(CommandError::OutOfRange { field: "max_volts", .. })));
        let too_many_volts = CommandUpdate { max_volts: Some(12.0), ..Default::default() };
        assert!(cmd.apply(&too_many_volts).is_err());
        assert_eq!(cmd, Command::default());

        let nan = CommandUpdate {
            trim_deg: Some(f32::NAN),
            ..Default::default()
        };
        assert!(cmd.apply(&nan).is_err());
    }

    #[test]
    fn update_reports_changes() {
        let mut cmd = Command::default();
        let u = CommandUpdate {
            trim_deg: Some(1.0),
            max_pitch_deg: Some(6.0),
            ..Default::default()
        };
        assert_eq!(cmd.apply(&u), Ok(true));
        assert_eq!(cmd.apply(&u), Ok(false));
        let lqr = LqrTuning { max_pitch_deg: 6.0, ..Default::default() };
        assert_eq!(cmd.settings(), Settings { trim_deg: 1.0, lqr });
    }

    #[test]
    fn disabling_stops_driving() {
        let mut cmd = Command::default();
        cmd.apply(&CommandUpdate { enabled: Some(true), ..Default::default() }).unwrap();
        cmd.drive(Drive { speed_mps: 0.2, yaw_rate_dps: 30.0 }).unwrap();
        assert!(cmd.is_driving());
        cmd.apply(&CommandUpdate { enabled: Some(false), ..Default::default() }).unwrap();
        assert!(!cmd.is_driving());
    }

    #[test]
    fn drive_limits() {
        let mut cmd = Command::default();
        assert!(cmd.drive(Drive { speed_mps: MAX_SPEED_MPS + 0.1, yaw_rate_dps: 0.0 }).is_err());
        assert!(cmd.drive(Drive { speed_mps: 0.0, yaw_rate_dps: -MAX_YAW_RATE_DPS - 1.0 }).is_err());
        assert_eq!(cmd.drive(Drive { speed_mps: 0.1, yaw_rate_dps: -20.0 }), Ok(true));
        assert!(cmd.halt());
        assert!(!cmd.halt());
    }

    #[test]
    fn stop_disables() {
        let mut cmd = Command::default();
        cmd.apply(&CommandUpdate { enabled: Some(true), ..Default::default() }).unwrap();
        assert!(cmd.stop());
        assert!(!cmd.enabled);
        assert!(!cmd.stop());
    }

    #[test]
    fn settings_round_trip() {
        let dir = std::env::temp_dir().join(format!("segway-settings-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let path = dir.join("settings.json");

        assert_eq!(load_settings(&path).unwrap(), Settings::default());
        let s = Settings { trim_deg: -0.5, lqr: LqrTuning { max_volts: 6.0, ..Default::default() } };
        save_settings(&path, &s).unwrap();
        assert_eq!(load_settings(&path).unwrap(), s);

        // A settings file from the PID version: trim kept, gains ignored, default tuning
        std::fs::write(&path, r#"{"trim_deg": 1.5, "gains": {"kp": 6.0, "ki": 0.0, "kd": 0.3}}"#).unwrap();
        assert_eq!(load_settings(&path).unwrap(), Settings { trim_deg: 1.5, lqr: LqrTuning::default() });
        std::fs::remove_dir_all(&dir).unwrap();
    }

    #[test]
    fn parses_test_fields() {
        let body = r#"{"t_us":1,"mode":"balancing","pitch_deg":0.4,"pitch_rate_dps":0.0,
            "yaw_rate_dps":0.0,"target_deg":0.0,"u_left":0.0,"u_right":0.0,
            "accel":[0.0,0.0,1.0],"gyro":[0.0,0.0,0.0],"loop_us":180,"rate_hz":200.0,"dropped":0,
            "link_ok":true,"cmd_version":42,"use_tof":false}"#;
        let s: Sample = serde_json::from_str(body).unwrap();
        assert_eq!(s.cmd_version, Some(42));
        assert_eq!(s.use_tof, Some(false));
        assert!(s.csv_line().contains(",1,42,0,"));
        assert_eq!(s.yaw_deg, None);
        let with_yaw: Sample = serde_json::from_str(&body.replace(r#""yaw_rate_dps":0.0,"#, r#""yaw_rate_dps":0.0,"yaw_deg":90.5,"#)).unwrap();
        assert_eq!(with_yaw.yaw_deg, Some(90.5));
    }

    #[test]
    fn use_tof_starts_on_and_is_updated() {
        let mut cmd = Command::from_settings(Settings::default());
        assert!(cmd.use_tof);
        assert_eq!(cmd.apply(&CommandUpdate { use_tof: Some(false), ..Default::default() }), Ok(true));
        assert!(!cmd.use_tof);
        // Not a setting: not saved across restarts
        assert_eq!(cmd.settings(), Settings::default());
    }

    #[test]
    fn recording_keeps_everything_since_start() {
        let mut log = log_with(3);
        log.start_recording();
        let more: Vec<_> = (3..(MAX_RECENT as i64 + 10)).map(sample).collect();
        log.push_batch(&more).unwrap();
        let rec = log.take_recording();
        assert_eq!(rec.len(), more.len());
        assert_eq!(rec[0].t_us, 3);
        assert_eq!(log.latest().unwrap().t_us, MAX_RECENT as i64 + 9);
        log.push_batch(&[sample(1)]).unwrap();
        assert!(log.take_recording().is_empty());
    }

    #[test]
    fn keeps_only_newest_samples() {
        let log = log_with(MAX_RECENT as i64 + 5);
        assert_eq!(log.total(), MAX_RECENT as u64 + 5);
        assert_eq!(log.recent.len(), MAX_RECENT);
        assert_eq!(log.recent.front().unwrap().t_us, 5);
    }

    #[test]
    fn since_returns_only_new_samples() {
        let log = log_with(10);
        assert_eq!(times(&log.since(Some(7), 100)), vec![7, 8, 9]);
        assert!(log.since(Some(10), 100).is_empty());
        assert_eq!(times(&log.since(None, 2)), vec![8, 9]);
        // `since` from before a server restart: start over with the newest
        assert_eq!(times(&log.since(Some(50), 3)), vec![7, 8, 9]);
    }
}
