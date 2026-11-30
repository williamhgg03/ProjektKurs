// Piano notes in: long-polls the server's /device/segway/sound for what the /piano page played and
// hands it to the buzzer thread. Its own thread and connection, so a long-poll for notes never
// delays a drive command (comm::setpoints).
//
//   GET /device/segway/sound?since=N   -> {"seq": M, "events": [...]}, waits up to 10 s
//     {"kind": "note", "t_ms": T, "hz": H}   live key: H Hz from T (page clock), 0 = off
//     {"kind": "melody", "id": I, "len": L}  a melody to fetch:
//   GET /device/segway/melody/I            -> L little-endian u16 pairs (Hz, ms)
//     {"kind": "stop"}                       silence
//
// The server answers a robot that just booted (no `since`) with the current seq and no events,
// so old notes are never replayed.

use std::sync::mpsc::{SyncSender, TrySendError};
use std::thread;
use std::time::Duration;

use esp_idf_svc::hal::cpu::{self, Core};
use esp_idf_svc::http::client::EspHttpConnection;
use serde::Deserialize;

use super::{SERVER_URL, get, new_http};
use crate::config::{
    LONG_POLL_TIMEOUT, MAX_MELODY_NOTES, RETRY_DELAY, SOUND_PRIORITY, SOUND_STACK,
};
use crate::music::{Music, Note};
use crate::rtos;
use crate::shared::SHARED;

#[derive(Deserialize)]
struct Response {
    seq: u64,
    events: Vec<Event>,
}

#[derive(Deserialize)]
#[serde(tag = "kind", rename_all = "snake_case")]
enum Event {
    Note {
        t_ms: u64,
        hz: u16,
    },
    Melody {
        id: u64,
    },
    Stop,
    /// From a newer server, skipped.
    #[serde(other)]
    Unknown,
}

/// 256 events at most, ~60 bytes each.
const MAX_EVENTS_LEN: usize = 32 * 1024;
/// Wait for the other connections to the server to work before starting, so a robot without
/// WiFi doesn't log a failure every RETRY_DELAY.
const START_WHEN_ALIVE_MS: u32 = 5000;

/// Start the poller on core 0. `music` goes to the buzzer thread.
pub fn spawn(music: SyncSender<Music>) -> anyhow::Result<()> {
    rtos::spawn_pinned(
        c"net-sound",
        Core::Core0,
        SOUND_PRIORITY,
        SOUND_STACK,
        move || run(music),
    )?;
    Ok(())
}

fn run(music: SyncSender<Music>) {
    let base = format!("{SERVER_URL}/device/segway");
    let mut http: Option<EspHttpConnection> = None;
    let mut since: Option<u64> = None;
    let mut failing = false;
    log::info!("Piano poller running on {:?}", cpu::core());

    loop {
        if !SHARED.link.is_alive(START_WHEN_ALIVE_MS) {
            thread::sleep(Duration::from_millis(500));
            continue;
        }
        let conn = match &mut http {
            Some(conn) => conn,
            None => match new_http(LONG_POLL_TIMEOUT) {
                Ok(conn) => http.insert(conn),
                Err(e) => {
                    log::error!("Creating HTTP connection failed: {e:?}");
                    thread::sleep(RETRY_DELAY);
                    continue;
                }
            },
        };

        match poll(conn, &base, since, &music) {
            Ok(Polled { seq, reconnect }) => {
                since = Some(seq);
                if reconnect {
                    http = None;
                }
                if failing {
                    log::info!("Piano poller working again");
                    failing = false;
                }
            }
            Err(e) => {
                if !failing {
                    log::warn!("Piano poll failed, retrying: {e:?}");
                    failing = true;
                }
                // The connection may be left mid-request, start over with a fresh one
                http = None;
                thread::sleep(RETRY_DELAY);
            }
        }
    }
}

struct Polled {
    /// Continue from here.
    seq: u64,
    /// A melody download failed and may have left the connection mid-response.
    reconnect: bool,
}

/// One long-poll: hand the events to the buzzer. A melody that fails to download is skipped
/// (a newer one may have replaced it on the server), so the poll never gets stuck on it.
fn poll(
    http: &mut EspHttpConnection,
    base: &str,
    since: Option<u64>,
    music: &SyncSender<Music>,
) -> anyhow::Result<Polled> {
    let url = match since {
        Some(s) => format!("{base}/sound?since={s}"),
        None => format!("{base}/sound"),
    };
    let body = get(http, &url, "application/json", MAX_EVENTS_LEN)?;
    let response: Response = serde_json::from_slice(&body)?;
    drop(body);

    let mut reconnect = false;
    for event in response.events {
        let message = match event {
            Event::Note { t_ms, hz } => Music::Note { t_ms, hz },
            Event::Stop => Music::Stop,
            Event::Melody { id } if reconnect => {
                log::warn!("Melody {id} skipped, the connection is being reset");
                continue;
            }
            Event::Melody { id } => match fetch_melody(http, base, id) {
                Ok(notes) => Music::Melody(notes),
                Err(e) => {
                    log::warn!("Melody {id} not loaded: {e:?}");
                    reconnect = true;
                    continue;
                }
            },
            Event::Unknown => continue,
        };
        match music.try_send(message) {
            Ok(()) => {}
            Err(TrySendError::Full(_)) => log::warn!("Buzzer busy, piano event dropped"),
            // No buzzer thread (BUZZER_ENABLED off or it failed to start): nothing to do
            Err(TrySendError::Disconnected(_)) => {}
        }
    }
    Ok(Polled {
        seq: response.seq,
        reconnect,
    })
}

fn fetch_melody(http: &mut EspHttpConnection, base: &str, id: u64) -> anyhow::Result<Vec<Note>> {
    let url = format!("{base}/melody/{id}");
    let bytes = get(http, &url, "application/octet-stream", MAX_MELODY_NOTES * 4)?;
    anyhow::ensure!(bytes.len() % 4 == 0, "melody of {} bytes", bytes.len());
    Ok(bytes
        .chunks_exact(4)
        .map(|b| {
            (
                u16::from_le_bytes([b[0], b[1]]),
                u16::from_le_bytes([b[2], b[3]]),
            )
        })
        .collect())
}
