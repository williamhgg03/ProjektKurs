// Motor deadband test (firmware on the motor-deadband-test branch): the /deadband page sets a raw
// PWM duty per motor, the robot long-polls it and puts it straight on the TB6612.
//
// Robot-facing:
//   GET  /device/motors?since=N   {version, left, right}; waits up to LONG_POLL for a change
// Web page:
//   GET  /deadband                the test page
//   GET  /api/deadband            {version, left, right, robot_age_ms, robot_version}
//   POST /api/deadband            {left, right}, duty -1..1; repeat while running (dead-man)
//   POST /api/deadband/stop       both motors off

use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

use axum::extract::{Query, State};
use axum::http::StatusCode;
use axum::response::Html;
use axum::routing::{get, post};
use axum::{Json, Router};
use serde::{Deserialize, Serialize};
use tokio::sync::watch;

/// The firmware's HTTP timeout (2 s) must be longer, and it stops the motors when a poll fails.
const LONG_POLL: Duration = Duration::from_secs(1);

/// The motors stop when the page hasn't repeated its command for this long, so a closed tab
/// can't leave them running.
const DEADMAN: Duration = Duration::from_millis(1000);

#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize)]
pub struct MotorCommand {
    version: u64,
    left: f32,
    right: f32,
}

impl MotorCommand {
    fn is_running(&self) -> bool {
        self.left != 0.0 || self.right != 0.0
    }
}

#[derive(Clone)]
pub struct DeadbandState {
    command: Arc<watch::Sender<MotorCommand>>,
    last_web: Arc<Mutex<Instant>>,
    /// When the robot last polled and the version it reported having (its `since`).
    robot: Arc<Mutex<Option<(Instant, Option<u64>)>>>,
}

impl DeadbandState {
    pub fn new() -> Self {
        Self {
            command: Arc::new(watch::Sender::new(MotorCommand::default())),
            last_web: Arc::new(Mutex::new(Instant::now())),
            robot: Arc::new(Mutex::new(None)),
        }
    }

    fn set(&self, left: f32, right: f32) -> MotorCommand {
        self.command.send_if_modified(|c| {
            if c.left == left && c.right == right {
                return false;
            }
            *c = MotorCommand { version: c.version + 1, left, right };
            true
        });
        *self.command.borrow()
    }
}

pub fn router(state: DeadbandState) -> Router {
    Router::new()
        .route("/deadband", get(page))
        .route("/api/deadband", get(status).post(set))
        .route("/api/deadband/stop", post(stop))
        .route("/device/motors", get(device))
        .with_state(state)
}

/// Stops the motors when the page goes quiet, see DEADMAN.
pub fn spawn_deadman(state: DeadbandState) {
    tokio::spawn(async move {
        let mut tick = tokio::time::interval(Duration::from_millis(100));
        loop {
            tick.tick().await;
            let stale = state.last_web.lock().unwrap().elapsed() > DEADMAN;
            if stale && state.command.borrow().is_running() {
                tracing::warn!("no command from the deadband page for {DEADMAN:?}, stopping the motors");
                state.set(0.0, 0.0);
            }
        }
    });
}

async fn page() -> Html<&'static str> {
    Html(include_str!("../static/deadband.html"))
}

#[derive(Serialize)]
struct Status {
    #[serde(flatten)]
    command: MotorCommand,
    /// Time since the robot's last poll, None if it never polled.
    robot_age_ms: Option<u64>,
    /// The command version the robot has applied.
    robot_version: Option<u64>,
}

fn status_of(state: &DeadbandState, command: MotorCommand) -> Json<Status> {
    let robot = *state.robot.lock().unwrap();
    Json(Status {
        command,
        robot_age_ms: robot.map(|(t, _)| t.elapsed().as_millis() as u64),
        robot_version: robot.and_then(|(_, v)| v),
    })
}

async fn status(State(state): State<DeadbandState>) -> Json<Status> {
    let command = *state.command.borrow();
    status_of(&state, command)
}

#[derive(Deserialize)]
struct SetBody {
    left: f32,
    right: f32,
}

async fn set(
    State(state): State<DeadbandState>,
    Json(body): Json<SetBody>,
) -> Result<Json<Status>, (StatusCode, String)> {
    let valid = |d: f32| d.is_finite() && (-1.0..=1.0).contains(&d);
    if !valid(body.left) || !valid(body.right) {
        return Err((StatusCode::BAD_REQUEST, "duty must be in -1..1".into()));
    }
    *state.last_web.lock().unwrap() = Instant::now();
    let command = state.set(body.left, body.right);
    Ok(status_of(&state, command))
}

async fn stop(State(state): State<DeadbandState>) -> Json<Status> {
    let command = state.set(0.0, 0.0);
    status_of(&state, command)
}

#[derive(Deserialize)]
struct DeviceQuery {
    since: Option<u64>,
}

async fn device(State(state): State<DeadbandState>, Query(q): Query<DeviceQuery>) -> Json<MotorCommand> {
    *state.robot.lock().unwrap() = Some((Instant::now(), q.since));
    let mut rx = state.command.subscribe();
    if q.since == Some(rx.borrow_and_update().version) {
        let _ = tokio::time::timeout(LONG_POLL, rx.changed()).await;
    }
    let command = *rx.borrow();
    Json(command)
}
