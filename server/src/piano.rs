// Piano: notes and melodies for the Segway's buzzer (firmware SegwayCode/src/buzzer.rs).
//
// The /piano page sends note on/off events (live keyboard) and whole melodies (converted from an
// audio file in the browser by static/pitch.js). Every event gets a sequence number; the robot
// long-polls for the events after the last one it saw, so a quick tap (on and off within one
// round trip) still reaches it as two events. Live notes carry the time the key was pressed
// (the page's clock), so the robot can keep their rhythm despite network jitter.
//
// Web page:
//   GET  /piano                          the page
//   GET  /piano/pitch.js                 melody extraction, also loadable by node for testing
//   GET  /api/piano                      {seq, melody, robot_listening, robot_age_ms}
//   POST /api/piano/note                 {hz, t_ms}, 0 = off. t_ms: the page's clock when the
//                                        key was pressed (optional, else the server's)
//   POST /api/piano/melody               {name, notes: [[hz, ms], ...]}
//   POST /api/piano/stop                 silence: stops a melody and the live note
// Robot-facing:
//   GET  /device/segway/sound?since=N    long-poll: {seq, events} after N (waits up to LONG_POLL)
//   GET  /device/segway/melody/{id}      the melody as little-endian u16 pairs (hz, ms)

use std::collections::VecDeque;
use std::sync::atomic::{AtomicUsize, Ordering};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

use axum::extract::{Path, Query, State};
use axum::http::{StatusCode, header};
use axum::response::{Html, IntoResponse};
use axum::routing::{get, post};
use axum::{Json, Router};
use serde::{Deserialize, Serialize};
use tokio::sync::watch;

/// Same limit as the firmware (MAX_MELODY_NOTES): 4 bytes each in the robot's RAM.
pub const MAX_MELODY_NOTES: usize = 4000;
/// Notes outside this range are rejected (0 Hz is a rest / note off). The robot's PWM can't go
/// much below 80 Hz.
const MIN_HZ: f64 = 80.0;
const MAX_HZ: f64 = 8000.0;
/// Longest single melody note; longer ones are split by the page.
const MAX_NOTE_MS: u32 = 10_000;
const MAX_NAME_CHARS: usize = 100;
/// Events kept for robots that are a few events behind.
const KEEP_EVENTS: usize = 256;
/// How long the robot's long-poll waits for an event. The firmware's HTTP timeout
/// (LONG_POLL_TIMEOUT, 15 s) must be longer.
const LONG_POLL: Duration = Duration::from_secs(10);
/// The robot counts as listening if it polled this recently.
const LISTENING: Duration = Duration::from_secs(3);

#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct Event {
    pub seq: u64,
    #[serde(flatten)]
    pub kind: EventKind,
}

#[derive(Debug, Clone, PartialEq, Serialize)]
#[serde(tag = "kind", rename_all = "snake_case")]
pub enum EventKind {
    /// Live keyboard: play `hz` from now on (0 = off). `t_ms` is when the key was pressed, on
    /// the page's clock (or the server's if the page didn't say).
    Note { t_ms: u64, hz: u16 },
    /// A new melody to fetch from /device/segway/melody/{id} and play.
    Melody { id: u64, len: usize },
    /// Silence: stop the melody and the live note.
    Stop,
}

#[derive(Debug, Clone)]
pub struct Melody {
    pub id: u64,
    pub name: String,
    /// (Hz, ms), 0 Hz = rest.
    pub notes: Vec<(u16, u16)>,
}

impl Melody {
    fn duration_ms(&self) -> u64 {
        self.notes.iter().map(|&(_, ms)| ms as u64).sum()
    }

    /// What the robot downloads: little-endian u16 pairs, 4 bytes per note.
    pub fn to_bytes(&self) -> Vec<u8> {
        self.notes
            .iter()
            .flat_map(|&(hz, ms)| [hz.to_le_bytes(), ms.to_le_bytes()].concat())
            .collect()
    }
}

struct Inner {
    start: Instant,
    last_seq: u64,
    events: VecDeque<Event>,
    melody: Option<Melody>,
    next_melody_id: u64,
    robot_seen: Option<Instant>,
}

#[derive(Clone)]
pub struct PianoState {
    inner: Arc<Mutex<Inner>>,
    /// The latest event's seq, so a new event wakes the robot's long-poll.
    seq: Arc<watch::Sender<u64>>,
    /// Long-polls from the robot open right now.
    polling: Arc<AtomicUsize>,
}

/// What a robot that has seen everything up to `since` gets.
#[derive(Debug, PartialEq)]
enum Selection {
    /// It is up to date: wait for the next event.
    Wait,
    Events(Vec<Event>),
    /// No `since`, or one that isn't in the kept events (robot rebooted, server restarted,
    /// too far behind): start from the current seq without replaying old notes.
    Fresh,
}

fn select(events: &VecDeque<Event>, last_seq: u64, since: Option<u64>) -> Selection {
    let Some(since) = since else {
        return Selection::Fresh;
    };
    if since == last_seq {
        return Selection::Wait;
    }
    // Every event after `since` must still be kept
    let oldest = events.front().map_or(last_seq + 1, |e| e.seq);
    if since < last_seq && since + 1 >= oldest {
        Selection::Events(events.iter().filter(|e| e.seq > since).cloned().collect())
    } else {
        Selection::Fresh
    }
}

#[derive(Debug, Serialize)]
pub struct SoundResponse {
    /// Pass back as `since`.
    seq: u64,
    events: Vec<Event>,
}

impl PianoState {
    pub fn new() -> Self {
        Self {
            inner: Arc::new(Mutex::new(Inner {
                start: Instant::now(),
                last_seq: 0,
                events: VecDeque::new(),
                melody: None,
                next_melody_id: 1,
                robot_seen: None,
            })),
            seq: Arc::new(watch::Sender::new(0)),
            polling: Arc::new(AtomicUsize::new(0)),
        }
    }

    fn push(&self, kind: impl FnOnce(&mut Inner) -> EventKind) -> u64 {
        let mut inner = self.inner.lock().unwrap();
        let kind = kind(&mut inner);
        inner.last_seq += 1;
        let seq = inner.last_seq;
        inner.events.push_back(Event { seq, kind });
        while inner.events.len() > KEEP_EVENTS {
            inner.events.pop_front();
        }
        self.seq.send_replace(seq);
        seq
    }

    pub fn note(&self, hz: u16, t_ms: Option<u64>) -> u64 {
        self.push(|inner| EventKind::Note {
            t_ms: t_ms.unwrap_or_else(|| inner.start.elapsed().as_millis() as u64),
            hz,
        })
    }

    pub fn melody(&self, name: String, notes: Vec<(u16, u16)>) -> u64 {
        self.push(|inner| {
            let id = inner.next_melody_id;
            inner.next_melody_id += 1;
            let len = notes.len();
            inner.melody = Some(Melody { id, name, notes });
            EventKind::Melody { id, len }
        })
    }

    pub fn stop(&self) -> u64 {
        self.push(|_| EventKind::Stop)
    }

    fn respond(&self, since: Option<u64>) -> (Selection, u64) {
        let inner = self.inner.lock().unwrap();
        (select(&inner.events, inner.last_seq, since), inner.last_seq)
    }

    fn robot_seen(&self) {
        self.inner.lock().unwrap().robot_seen = Some(Instant::now());
    }
}

/// Counts an open long-poll while it lives (also when the request is dropped mid-wait).
struct Polling(Arc<AtomicUsize>);

impl Polling {
    fn new(count: &Arc<AtomicUsize>) -> Self {
        count.fetch_add(1, Ordering::Relaxed);
        Self(count.clone())
    }
}

impl Drop for Polling {
    fn drop(&mut self) {
        self.0.fetch_sub(1, Ordering::Relaxed);
    }
}

pub fn router(state: PianoState) -> Router {
    Router::new()
        .route("/piano", get(page))
        .route("/piano/pitch.js", get(pitch_js))
        .route("/api/piano", get(get_status))
        .route("/api/piano/note", post(post_note))
        .route("/api/piano/melody", post(post_melody))
        .route("/api/piano/stop", post(post_stop))
        .route("/device/segway/sound", get(device_sound))
        .route("/device/segway/melody/{id}", get(device_melody))
        .with_state(state)
}

async fn page() -> Html<&'static str> {
    Html(include_str!("../static/piano.html"))
}

async fn pitch_js() -> impl IntoResponse {
    ([(header::CONTENT_TYPE, "text/javascript")], include_str!("../static/pitch.js"))
}

#[derive(Serialize)]
struct MelodyInfo {
    id: u64,
    name: String,
    notes: usize,
    duration_ms: u64,
}

#[derive(Serialize)]
struct Status {
    seq: u64,
    melody: Option<MelodyInfo>,
    /// A long-poll is open, or the robot polled within LISTENING.
    robot_listening: bool,
    /// Since the robot last asked for events, null if never.
    robot_age_ms: Option<u64>,
}

async fn get_status(State(state): State<PianoState>) -> Json<Status> {
    let inner = state.inner.lock().unwrap();
    let age = inner.robot_seen.map(|t| t.elapsed());
    Json(Status {
        seq: inner.last_seq,
        melody: inner.melody.as_ref().map(|m| MelodyInfo {
            id: m.id,
            name: m.name.clone(),
            notes: m.notes.len(),
            duration_ms: m.duration_ms(),
        }),
        robot_listening: state.polling.load(Ordering::Relaxed) > 0
            || age.is_some_and(|a| a < LISTENING),
        robot_age_ms: age.map(|a| a.as_millis() as u64),
    })
}

type ApiResult = Result<Json<u64>, (StatusCode, String)>;

fn bad_request(msg: String) -> (StatusCode, String) {
    (StatusCode::BAD_REQUEST, msg)
}

/// A note frequency from the page: 0 (off / rest) or MIN_HZ..=MAX_HZ, rounded to whole Hz.
fn check_hz(hz: f64) -> Result<u16, String> {
    if hz == 0.0 {
        Ok(0)
    } else if (MIN_HZ..=MAX_HZ).contains(&hz) {
        Ok(hz.round() as u16)
    } else {
        Err(format!("{hz} Hz is not 0 or within {MIN_HZ}..={MAX_HZ}"))
    }
}

fn check_melody(notes: &[(f64, f64)]) -> Result<Vec<(u16, u16)>, String> {
    if notes.is_empty() {
        return Err("the melody has no notes".into());
    }
    if notes.len() > MAX_MELODY_NOTES {
        return Err(format!("{} notes, at most {MAX_MELODY_NOTES}", notes.len()));
    }
    notes
        .iter()
        .enumerate()
        .map(|(i, &(hz, ms))| {
            let hz = check_hz(hz).map_err(|e| format!("note {i}: {e}"))?;
            if !(ms >= 1.0 && ms <= MAX_NOTE_MS as f64) {
                return Err(format!("note {i}: {ms} ms is not within 1..={MAX_NOTE_MS}"));
            }
            Ok((hz, ms.round() as u16))
        })
        .collect()
}

#[derive(Deserialize)]
struct NoteBody {
    hz: f64,
    t_ms: Option<f64>,
}

async fn post_note(State(state): State<PianoState>, Json(body): Json<NoteBody>) -> ApiResult {
    let hz = check_hz(body.hz).map_err(bad_request)?;
    let t_ms = body.t_ms.filter(|t| t.is_finite() && *t >= 0.0).map(|t| t.round() as u64);
    Ok(Json(state.note(hz, t_ms)))
}

#[derive(Deserialize)]
struct MelodyBody {
    #[serde(default)]
    name: String,
    notes: Vec<(f64, f64)>,
}

async fn post_melody(State(state): State<PianoState>, Json(body): Json<MelodyBody>) -> ApiResult {
    let notes = check_melody(&body.notes).map_err(bad_request)?;
    let name: String = body.name.chars().take(MAX_NAME_CHARS).collect();
    tracing::info!(name, notes = notes.len(), "piano melody");
    Ok(Json(state.melody(name, notes)))
}

async fn post_stop(State(state): State<PianoState>) -> Json<u64> {
    Json(state.stop())
}

#[derive(Deserialize)]
struct SoundQuery {
    since: Option<u64>,
}

/// Robot-facing long-poll: the events after `since`, waiting up to LONG_POLL for one.
async fn device_sound(State(state): State<PianoState>, Query(q): Query<SoundQuery>) -> Json<SoundResponse> {
    let _polling = Polling::new(&state.polling);
    state.robot_seen();
    let mut rx = state.seq.subscribe();
    rx.borrow_and_update();

    let (mut selection, mut seq) = state.respond(q.since);
    if selection == Selection::Wait {
        let _ = tokio::time::timeout(LONG_POLL, rx.changed()).await;
        (selection, seq) = state.respond(q.since);
    }
    state.robot_seen();
    let events = match selection {
        Selection::Events(events) => events,
        Selection::Wait | Selection::Fresh => vec![],
    };
    Json(SoundResponse { seq, events })
}

async fn device_melody(State(state): State<PianoState>, Path(id): Path<u64>) -> Result<impl IntoResponse, StatusCode> {
    let inner = state.inner.lock().unwrap();
    let melody = inner.melody.as_ref().filter(|m| m.id == id).ok_or(StatusCode::NOT_FOUND)?;
    Ok(([(header::CONTENT_TYPE, "application/octet-stream")], melody.to_bytes()))
}

#[cfg(test)]
mod tests {
    use super::*;

    fn events(state: &PianoState) -> (VecDeque<Event>, u64) {
        let inner = state.inner.lock().unwrap();
        (inner.events.clone(), inner.last_seq)
    }

    #[test]
    fn long_poll_selection() {
        let state = PianoState::new();
        let (ev, last) = events(&state);
        // Nothing yet: a fresh robot starts at 0 and waits
        assert_eq!(select(&ev, last, None), Selection::Fresh);
        assert_eq!(select(&ev, last, Some(0)), Selection::Wait);

        state.note(440, None);
        state.note(0, Some(5));
        state.stop();
        let (ev, last) = events(&state);
        assert_eq!(last, 3);
        assert_eq!(select(&ev, last, Some(3)), Selection::Wait);
        let Selection::Events(after1) = select(&ev, last, Some(1)) else {
            panic!("expected events");
        };
        assert_eq!(after1.iter().map(|e| e.seq).collect::<Vec<_>>(), [2, 3]);
        assert!(matches!(after1[0].kind, EventKind::Note { hz: 0, .. }));
        // All three from the start
        assert!(matches!(select(&ev, last, Some(0)), Selection::Events(v) if v.len() == 3));
        // The robot knows a newer seq than the server: the server restarted
        assert_eq!(select(&ev, last, Some(50)), Selection::Fresh);
        // A rebooted robot doesn't replay old notes
        assert_eq!(select(&ev, last, None), Selection::Fresh);
    }

    #[test]
    fn too_far_behind_starts_fresh() {
        let state = PianoState::new();
        for _ in 0..KEEP_EVENTS + 10 {
            state.note(440, None);
        }
        let (ev, last) = events(&state);
        assert_eq!(ev.len(), KEEP_EVENTS);
        // Events 1..=10 are gone
        assert_eq!(select(&ev, last, Some(5)), Selection::Fresh);
        assert!(matches!(select(&ev, last, Some(10)), Selection::Events(v) if v.len() == KEEP_EVENTS));
    }

    #[test]
    fn note_validation() {
        assert_eq!(check_hz(0.0), Ok(0));
        assert_eq!(check_hz(440.4), Ok(440));
        assert!(check_hz(20.0).is_err());
        assert!(check_hz(79.0).is_err());
        assert!(check_hz(9000.0).is_err());
        assert!(check_hz(f64::NAN).is_err());
        assert!(check_hz(-440.0).is_err());
    }

    #[test]
    fn melody_validation() {
        assert_eq!(check_melody(&[(440.0, 200.0), (0.0, 50.0)]), Ok(vec![(440, 200), (0, 50)]));
        assert!(check_melody(&[]).is_err());
        assert!(check_melody(&[(440.0, 0.0)]).is_err());
        assert!(check_melody(&[(440.0, 20_000.0)]).is_err());
        assert!(check_melody(&[(10.0, 100.0)]).is_err());
        assert!(check_melody(&vec![(440.0, 100.0); MAX_MELODY_NOTES + 1]).is_err());
    }

    #[test]
    fn melody_bytes_and_event() {
        let state = PianoState::new();
        state.melody("test".into(), vec![(440, 200), (0, 1000)]);
        let inner = state.inner.lock().unwrap();
        let m = inner.melody.as_ref().unwrap();
        assert_eq!(m.to_bytes(), [0xB8, 0x01, 0xC8, 0x00, 0x00, 0x00, 0xE8, 0x03]);
        assert_eq!(m.duration_ms(), 1200);
        let json = serde_json::to_value(&inner.events[0]).unwrap();
        assert_eq!(json, serde_json::json!({"seq": 1, "kind": "melody", "id": 1, "len": 2}));
    }

    #[test]
    fn note_event_json() {
        let e = Event {
            seq: 7,
            kind: EventKind::Note { t_ms: 1234, hz: 440 },
        };
        assert_eq!(
            serde_json::to_value(&e).unwrap(),
            serde_json::json!({"seq": 7, "kind": "note", "t_ms": 1234, "hz": 440})
        );
        let stop = Event { seq: 8, kind: EventKind::Stop };
        assert_eq!(serde_json::to_value(&stop).unwrap(), serde_json::json!({"seq": 8, "kind": "stop"}));
    }
}
