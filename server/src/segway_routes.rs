// HTTP routes for the Segway (firmware in SegwayCode/).
//
// Robot-facing:
//   GET  /device/segway?since=N    long-poll for the Command (waits up to LONG_POLL for a change)
//   POST /device/telemetry         {"samples": [...]} about every 250 ms
// Web page:
//   GET  /segway                   control and telemetry page
//   GET  /api/segway               current Command
//   PUT  /api/segway               partial update: enabled, trim_deg, max_position_m, max_pitch_deg,
//                                  max_speed_mps, max_pitch_rate_dps, max_volts (LQR tuning)
//   POST /api/segway/drive         {speed_mps, yaw_rate_dps}, repeat while driving (dead-man,
//                                  DRIVE_TIMEOUT)
//   POST /api/segway/stop          emergency stop: disable the motors
//   GET  /api/segway/telemetry     ?since=&limit= -> {total, age_ms, samples}
//   GET  /api/segway/telemetry.csv the full CSV log
// Tests (segway_tests.rs), one at a time, while the robot is balancing:
//   GET  /api/segway/tests                 {running, results}
//   POST /api/segway/tests                 start one, body is a TestSpec
//   POST /api/segway/tests/abort           stop it (the robot keeps balancing)
//   GET  /api/segway/tests/summary.csv     one row per run
//   GET  /api/segway/tests/{id}/samples.csv every sample of a run
// While a test runs it owns the command: driving and changes other than disabling are refused,
// and STOP or disabling aborts it.

use std::net::SocketAddr;
use std::path::PathBuf;
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

use axum::extract::{ConnectInfo, Path, Query, State};
use axum::http::{StatusCode, header};
use axum::response::{Html, IntoResponse};
use axum::routing::{get, post};
use axum::{Json, Router};
use serde::{Deserialize, Serialize};
use tokio::sync::watch;

use crate::segway::{
    self, Command, CommandError, CommandUpdate, Drive, Mode, Sample, Settings, TelemetryLog,
};
use crate::segway_tests::{self, Markers, Phase, ResultStore, TestResult, TestSpec};

/// How long `/device/segway?since=` waits for a change before answering anyway. The firmware's
/// HTTP timeout (LONG_POLL_TIMEOUT, 15 s) must be longer.
const LONG_POLL: Duration = Duration::from_secs(10);

/// Driving stops when the web page hasn't repeated its drive command for this long, so a closed
/// tab or a lost phone connection can't leave the robot driving off.
const DRIVE_TIMEOUT: Duration = Duration::from_millis(1000);

/// Most samples `/api/segway/telemetry` returns at once, 10 s at 50 Hz.
const MAX_TELEMETRY_QUERY: usize = 500;

/// A pause this long between uploads is logged as the telemetry stream (re)starting.
const RESUME_AFTER: Duration = Duration::from_secs(5);

/// A test only starts, and is aborted, when the robot's telemetry is older than this.
const TEST_MAX_TELEMETRY_AGE: Duration = Duration::from_millis(1000);

/// How often a running test checks for aborts and refreshes the drive dead-man.
const TEST_TICK: Duration = Duration::from_millis(50);

#[derive(Clone)]
pub struct SegwayState {
    /// The watch channel holds the command itself, so every change wakes the robot's long-poll.
    command: Arc<watch::Sender<Command>>,
    /// When the web page last sent a drive command, for the dead-man timeout.
    last_drive: Arc<Mutex<Instant>>,
    telemetry: Arc<Mutex<TelemetryLog>>,
    settings_path: Arc<PathBuf>,
    tests: Arc<Mutex<Tests>>,
}

/// The test runner's state.
struct Tests {
    running: Option<Running>,
    /// Every run, oldest first, including those from before a server restart.
    results: Vec<TestResult>,
    store: ResultStore,
}

struct Running {
    id: u32,
    spec: TestSpec,
    use_tof: bool,
    started: Instant,
    total_s: f32,
    phase: Phase,
    phase_started: Instant,
    phase_s: f32,
    /// Set by the page, STOP or disabling; the runner picks it up within TEST_TICK.
    abort: Option<String>,
}

/// A running test, for the page.
#[derive(Serialize)]
struct RunningView {
    id: u32,
    spec: TestSpec,
    label: String,
    use_tof: bool,
    phase: Phase,
    phase_elapsed_s: f32,
    phase_s: f32,
    elapsed_s: f32,
    total_s: f32,
}

impl Running {
    fn view(&self) -> RunningView {
        RunningView {
            id: self.id,
            spec: self.spec,
            label: self.spec.label(),
            use_tof: self.use_tof,
            phase: self.phase,
            phase_elapsed_s: self.phase_started.elapsed().as_secs_f32(),
            phase_s: self.phase_s,
            elapsed_s: self.started.elapsed().as_secs_f32(),
            total_s: self.total_s,
        }
    }
}

impl SegwayState {
    pub fn new(settings_path: PathBuf, telemetry: TelemetryLog, tests_dir: PathBuf) -> Self {
        let settings = segway::load_settings(&settings_path).unwrap_or_else(|e| {
            tracing::warn!("reading {} failed, starting with the default tuning: {e}", settings_path.display());
            Settings::default()
        });
        tracing::info!(?settings, "Segway settings loaded, robot starts disabled");
        let store = ResultStore::new(tests_dir);
        let results = store.load().unwrap_or_else(|e| {
            tracing::warn!("reading the test results in {} failed: {e}", store.dir().display());
            Vec::new()
        });
        tracing::info!("{} Segway test results in {}", results.len(), store.dir().display());
        Self {
            command: Arc::new(watch::Sender::new(Command::from_settings(settings))),
            last_drive: Arc::new(Mutex::new(Instant::now())),
            telemetry: Arc::new(Mutex::new(telemetry)),
            settings_path: Arc::new(settings_path),
            tests: Arc::new(Mutex::new(Tests { running: None, results, store })),
        }
    }

    fn test_running(&self) -> bool {
        self.tests.lock().unwrap().running.is_some()
    }

    /// Ask the running test, if any, to stop. Returns whether there was one.
    fn abort_test(&self, reason: &str) -> bool {
        match &mut self.tests.lock().unwrap().running {
            Some(r) => {
                r.abort.get_or_insert_with(|| reason.to_string());
                true
            }
            None => false,
        }
    }

    /// Apply a change, bump the version and wake the robot only if something changed.
    fn update(&self, f: impl FnOnce(&mut Command) -> Result<bool, CommandError>) -> ApiResult {
        let mut result = Ok(false);
        self.command.send_if_modified(|c| {
            result = f(c);
            let changed = matches!(result, Ok(true));
            if changed {
                c.version += 1;
            }
            changed
        });
        if let Err(e) = result {
            tracing::warn!("rejected Segway update: {e}");
            return Err((StatusCode::BAD_REQUEST, e.to_string()));
        }
        Ok(Json(*self.command.borrow()))
    }

    fn save_settings(&self, settings: Settings) {
        if let Err(e) = segway::save_settings(&self.settings_path, &settings) {
            tracing::warn!("saving {} failed: {e}", self.settings_path.display());
        }
    }
}

type ApiResult = Result<Json<Command>, (StatusCode, String)>;

pub fn router(state: SegwayState) -> Router {
    Router::new()
        .route("/segway", get(page))
        .route("/api/segway", get(get_command).put(put_command))
        .route("/api/segway/drive", post(post_drive))
        .route("/api/segway/stop", post(post_stop))
        .route("/api/segway/telemetry", get(get_telemetry))
        .route("/api/segway/telemetry.csv", get(telemetry_csv))
        .route("/api/segway/tests", get(get_tests).post(post_test))
        .route("/api/segway/tests/abort", post(post_test_abort))
        .route("/api/segway/tests/summary.csv", get(tests_summary_csv))
        .route("/api/segway/tests/{id}/samples.csv", get(test_samples_csv))
        .route("/device/segway", get(device_segway))
        .route("/device/telemetry", post(device_telemetry))
        .with_state(state)
}

/// Background task: zero speed/turn when the web page stops repeating its drive command.
pub fn spawn_drive_deadman(state: SegwayState) {
    tokio::spawn(async move {
        let mut tick = tokio::time::interval(Duration::from_millis(100));
        loop {
            tick.tick().await;
            let stale = state.last_drive.lock().unwrap().elapsed() > DRIVE_TIMEOUT;
            if stale && state.command.borrow().is_driving() {
                tracing::warn!("no drive command for {DRIVE_TIMEOUT:?}, stopping the Segway's motion");
                let _ = state.update(|c| Ok(c.halt()));
            }
        }
    });
}

async fn page() -> Html<&'static str> {
    Html(include_str!("../static/segway.html"))
}

async fn get_command(State(state): State<SegwayState>) -> Json<Command> {
    Json(*state.command.borrow())
}

async fn put_command(State(state): State<SegwayState>, Json(body): Json<CommandUpdate>) -> ApiResult {
    if state.test_running() {
        // Disabling always works, everything else would change the test under way
        if body.enabled != Some(false) {
            return Err(test_busy());
        }
        state.abort_test("motors disabled");
    }
    let before = *state.command.borrow();
    let result = state.update(|c| c.apply(&body))?;
    let after = result.0;
    if after.use_tof != before.use_tof {
        tracing::info!(use_tof = after.use_tof, "Segway ToF {}", if after.use_tof { "used" } else { "ignored" });
    }
    if after.enabled != before.enabled {
        tracing::info!(enabled = after.enabled, "Segway motors {}", if after.enabled { "enabled" } else { "disabled" });
    }
    if after.settings() != before.settings() {
        tracing::info!(trim_deg = after.trim_deg, lqr = ?after.lqr, "Segway settings changed");
        state.save_settings(after.settings());
    }
    Ok(result)
}

async fn post_drive(State(state): State<SegwayState>, Json(body): Json<Drive>) -> ApiResult {
    if state.test_running() {
        return Err(test_busy());
    }
    *state.last_drive.lock().unwrap() = Instant::now();
    state.update(|c| c.drive(body))
}

async fn post_stop(State(state): State<SegwayState>) -> ApiResult {
    tracing::warn!("Segway emergency stop");
    state.abort_test("emergency stop");
    state.update(|c| Ok(c.stop()))
}

#[derive(Deserialize)]
struct DeviceQuery {
    since: Option<u64>,
}

/// Robot-facing endpoint. With `since` equal to the current version it blocks until the
/// command changes (or LONG_POLL passes), otherwise it answers at once.
async fn device_segway(State(state): State<SegwayState>, Query(q): Query<DeviceQuery>) -> Json<Command> {
    let mut rx = state.command.subscribe();
    let current = rx.borrow_and_update().version;
    if q.since == Some(current) {
        let _ = tokio::time::timeout(LONG_POLL, rx.changed()).await;
    }
    Json(*rx.borrow())
}

#[derive(Deserialize)]
struct TelemetryBatch {
    samples: Vec<Sample>,
}

/// Robot-facing endpoint, receives a batch of samples about four times a second.
async fn device_telemetry(
    State(state): State<SegwayState>,
    ConnectInfo(client): ConnectInfo<SocketAddr>,
    Json(body): Json<TelemetryBatch>,
) -> StatusCode {
    let mut log = state.telemetry.lock().unwrap();
    if log.age().is_none_or(|age| age > RESUME_AFTER) {
        tracing::info!(%client, "Segway telemetry arriving");
    }
    if let Err(e) = log.push_batch(&body.samples) {
        tracing::warn!("writing Segway telemetry CSV failed: {e}");
    }
    tracing::debug!(count = body.samples.len(), total = log.total(), "Segway telemetry batch");
    StatusCode::NO_CONTENT
}

#[derive(Deserialize)]
struct TelemetryQuery {
    since: Option<u64>,
    limit: Option<usize>,
}

#[derive(Serialize)]
struct TelemetryResponse {
    /// Pass back as `since` to only get newer samples.
    total: u64,
    /// Milliseconds since the robot last uploaded, `null` if it never has.
    age_ms: Option<u64>,
    samples: Vec<Sample>,
}

async fn get_telemetry(
    State(state): State<SegwayState>,
    Query(q): Query<TelemetryQuery>,
) -> Json<TelemetryResponse> {
    let log = state.telemetry.lock().unwrap();
    let limit = q.limit.unwrap_or(MAX_TELEMETRY_QUERY).min(MAX_TELEMETRY_QUERY);
    Json(TelemetryResponse {
        total: log.total(),
        age_ms: log.age().map(|a| a.as_millis() as u64),
        samples: log.since(q.since, limit),
    })
}

async fn telemetry_csv(State(state): State<SegwayState>) -> Result<impl IntoResponse, (StatusCode, String)> {
    let path = state.telemetry.lock().unwrap().csv_path().map(|p| p.to_path_buf());
    let path = path.ok_or((StatusCode::NOT_FOUND, "CSV logging is disabled".to_string()))?;
    let body = tokio::fs::read(&path)
        .await
        .map_err(|e| (StatusCode::INTERNAL_SERVER_ERROR, format!("reading {}: {e}", path.display())))?;
    Ok((
        [
            (header::CONTENT_TYPE, "text/csv"),
            (header::CONTENT_DISPOSITION, "attachment; filename=\"segway_telemetry.csv\""),
        ],
        body,
    ))
}

// ---------------------------------------------------------------------------------------------
// Tests
// ---------------------------------------------------------------------------------------------

fn test_busy() -> (StatusCode, String) {
    (StatusCode::CONFLICT, "a test is running: abort it first".to_string())
}

#[derive(Serialize)]
struct TestsResponse {
    running: Option<RunningView>,
    results: Vec<TestResult>,
}

async fn get_tests(State(state): State<SegwayState>) -> Json<TestsResponse> {
    let tests = state.tests.lock().unwrap();
    Json(TestsResponse {
        running: tests.running.as_ref().map(Running::view),
        results: tests.results.clone(),
    })
}

/// Why the robot can't run a test right now, if it can't.
fn not_ready(state: &SegwayState) -> Option<String> {
    if !state.command.borrow().enabled {
        return Some("the motors are disabled".into());
    }
    let log = state.telemetry.lock().unwrap();
    if log.age().is_none_or(|age| age > TEST_MAX_TELEMETRY_AGE) {
        return Some("no telemetry from the robot".into());
    }
    let latest = log.latest()?;
    if latest.mode != Mode::Balancing {
        return Some(format!("the robot is {}, not balancing", latest.mode.as_str()));
    }
    if latest.cmd_version.is_none() {
        return Some("the robot's firmware doesn't report cmd_version: flash the current SegwayCode".into());
    }
    None
}

async fn post_test(
    State(state): State<SegwayState>,
    Json(spec): Json<TestSpec>,
) -> Result<Json<RunningView>, (StatusCode, String)> {
    spec.validate().map_err(|e| (StatusCode::BAD_REQUEST, e))?;
    if state.test_running() {
        return Err(test_busy());
    }
    if let Some(reason) = not_ready(&state) {
        return Err((StatusCode::CONFLICT, format!("can't start a test: {reason}")));
    }
    // Stop any manual driving first, so the test starts from standing
    let _ = state.update(|c| Ok(c.halt()));
    let use_tof = state.command.borrow().use_tof;

    let view = {
        let mut tests = state.tests.lock().unwrap();
        if tests.running.is_some() {
            return Err(test_busy());
        }
        let id = tests.results.iter().map(|r| r.id).max().unwrap_or(0) + 1;
        let now = Instant::now();
        let running = Running {
            id,
            spec,
            use_tof,
            started: now,
            total_s: spec.plan().total_s(),
            phase: Phase::Pre,
            phase_started: now,
            phase_s: 0.0,
            abort: None,
        };
        let view = running.view();
        tests.running = Some(running);
        view
    };
    tracing::info!(id = view.id, use_tof, "Segway test started: {}", view.label);
    tokio::spawn(run_test(state, view.id, spec, use_tof));
    Ok(Json(view))
}

async fn post_test_abort(State(state): State<SegwayState>) -> StatusCode {
    if state.abort_test("aborted from the page") {
        StatusCode::NO_CONTENT
    } else {
        StatusCode::CONFLICT
    }
}

/// Runs a test to the end (or abort), then saves it.
async fn run_test(state: SegwayState, id: u32, spec: TestSpec, use_tof: bool) {
    let started_at = std::time::SystemTime::now()
        .duration_since(std::time::UNIX_EPOCH)
        .map_or(0, |d| d.as_secs());
    state.telemetry.lock().unwrap().start_recording();
    let mut markers = Markers::default();
    let outcome = drive_test(&state, &spec, &mut markers).await;
    // Whatever happened, stop driving (it keeps balancing unless STOP disabled it)
    let _ = state.update(|c| Ok(c.halt()));

    let samples = state.telemetry.lock().unwrap().take_recording();
    let result = TestResult {
        id,
        started_at,
        spec,
        use_tof,
        aborted: outcome.err(),
        markers,
        metrics: segway_tests::analyze(&spec, &samples, &markers),
    };
    match &result.aborted {
        None => tracing::info!(id, metrics = ?result.metrics, "Segway test done"),
        Some(reason) => tracing::warn!(id, "Segway test aborted: {reason}"),
    }

    let mut tests = state.tests.lock().unwrap();
    if let Err(e) = tests.store.save(&result, &samples) {
        tracing::warn!("saving test {id} in {} failed: {e}", tests.store.dir().display());
    }
    tests.results.push(result);
    tests.running = None;
}

/// The command sequence of a test. Records the versions of the commands it sets in `markers`.
async fn drive_test(state: &SegwayState, spec: &TestSpec, markers: &mut Markers) -> Result<(), String> {
    let plan = spec.plan();
    if plan.speed_mps == 0.0 && plan.yaw_rate_dps == 0.0 {
        // Stand still: just watch
        return hold(state, Phase::Hold, plan.move_s, false).await;
    }
    hold(state, Phase::Pre, plan.before_s, false).await?;
    let drive = Drive { speed_mps: plan.speed_mps, yaw_rate_dps: plan.yaw_rate_dps };
    *state.last_drive.lock().unwrap() = Instant::now();
    let cmd = state.update(|c| c.drive(drive)).map_err(|(_, e)| e)?;
    markers.v_move = Some(cmd.version);
    hold(state, Phase::Move, plan.move_s, true).await?;
    let cmd = state.update(|c| Ok(c.halt())).map_err(|(_, e)| e)?;
    markers.v_stop = Some(cmd.version);
    hold(state, Phase::Settle, plan.after_s, false).await
}

/// Wait `secs` in `phase`, checking every TEST_TICK whether to abort. While `driving` it keeps
/// the drive dead-man fed; if this task dies, the dead-man stops the robot.
async fn hold(state: &SegwayState, phase: Phase, secs: f32, driving: bool) -> Result<(), String> {
    let start = Instant::now();
    let end = start + Duration::from_secs_f32(secs);
    if let Some(r) = &mut state.tests.lock().unwrap().running {
        r.phase = phase;
        r.phase_started = start;
        r.phase_s = secs;
    }
    loop {
        if let Some(reason) = abort_reason(state) {
            return Err(reason);
        }
        if driving {
            *state.last_drive.lock().unwrap() = Instant::now();
        }
        let now = Instant::now();
        if now >= end {
            return Ok(());
        }
        tokio::time::sleep(TEST_TICK.min(end - now)).await;
    }
}

fn abort_reason(state: &SegwayState) -> Option<String> {
    if let Some(reason) = state.tests.lock().unwrap().running.as_mut().and_then(|r| r.abort.take()) {
        return Some(reason);
    }
    if !state.command.borrow().enabled {
        return Some("motors disabled".into());
    }
    let log = state.telemetry.lock().unwrap();
    if log.age().is_none_or(|age| age > TEST_MAX_TELEMETRY_AGE) {
        return Some(format!("no telemetry from the robot for {} ms", TEST_MAX_TELEMETRY_AGE.as_millis()));
    }
    match log.latest() {
        Some(s) if s.mode != Mode::Balancing => Some(format!("the robot is {}", s.mode.as_str())),
        _ => None,
    }
}

fn csv_response(name: String, body: String) -> impl IntoResponse {
    (
        [
            (header::CONTENT_TYPE, "text/csv".to_string()),
            (header::CONTENT_DISPOSITION, format!("attachment; filename=\"{name}\"")),
        ],
        body,
    )
}

async fn tests_summary_csv(State(state): State<SegwayState>) -> impl IntoResponse {
    let body = segway_tests::summary_csv(&state.tests.lock().unwrap().results);
    csv_response("segway_tests_summary.csv".into(), body)
}

async fn test_samples_csv(
    State(state): State<SegwayState>,
    Path(id): Path<u32>,
) -> Result<impl IntoResponse, (StatusCode, String)> {
    let path = {
        let tests = state.tests.lock().unwrap();
        let r = tests.results.iter().find(|r| r.id == id);
        let r = r.ok_or((StatusCode::NOT_FOUND, format!("no test {id}")))?;
        tests.store.samples_path(r)
    };
    let body = tokio::fs::read_to_string(&path)
        .await
        .map_err(|e| (StatusCode::NOT_FOUND, format!("reading {}: {e}", path.display())))?;
    let name = path.file_name().map_or("samples.csv".into(), |n| n.to_string_lossy().into_owned());
    Ok(csv_response(name, body))
}
