// Telemetry out: batches the control core's samples and POSTs them to the server. Adapted from
// the accel_And_gyro branch's IMU uploader. Also logs the control loop's Status, so the
// control thread itself never has to wait on the console.
//
// Memory is fixed: the unsent samples are a ring of MAX_PENDING (oldest dropped), and each
// batch is serialised into one buffer reserved at start, which never grows. A batch that
// doesn't fit is dropped instead of aborting on a failed allocation (that rebooted the robot
// when the server was unreachable and the heap ran out). Nothing is sent while WiFi is down.

use std::collections::VecDeque;
use std::io;
use std::sync::mpsc::Receiver;
use std::thread;
use std::time::Instant;

use esp_idf_svc::hal::cpu::{self, Core};
use esp_idf_svc::http::Method;
use esp_idf_svc::http::client::EspHttpConnection;
use serde::Serialize;

use super::{SERVER_URL, new_http, wifi};
use crate::config::{
    MAX_BATCH, MAX_PENDING, MAX_SAMPLE_JSON, NET_TX_PRIORITY, NET_TX_STACK, RETRY_DELAY,
    STATUS_LOG_INTERVAL, UPLOAD_INTERVAL, UPLOAD_TIMEOUT,
};
use crate::rtos;
use crate::shared::{Mode, SHARED, Telemetry};

/// Body of `POST /device/telemetry`.
#[derive(Serialize)]
struct Batch<'a> {
    samples: &'a [Telemetry],
}

/// Start the uploader thread on core 0.
pub fn spawn(rx: Receiver<Telemetry>) -> anyhow::Result<()> {
    rtos::spawn_pinned(
        c"net-tx",
        Core::Core0,
        NET_TX_PRIORITY,
        NET_TX_STACK,
        move || run(rx),
    )?;
    Ok(())
}

fn run(rx: Receiver<Telemetry>) {
    let url = format!("{SERVER_URL}/device/telemetry");
    let mut http: Option<EspHttpConnection> = None;
    let mut pending: VecDeque<Telemetry> = VecDeque::with_capacity(MAX_PENDING);
    let mut failing = false;
    let mut status_log = StatusLog::new();

    log::info!(
        "Telemetry uploader running on {:?}, posting to {url}",
        cpu::core()
    );
    // One batch of JSON, reserved once (in PSRAM when it is enabled); empty if that failed
    let mut body: Vec<u8> = Vec::new();
    if body.try_reserve_exact(MAX_BATCH * MAX_SAMPLE_JSON).is_err() {
        log::error!(
            "No memory for a {} byte telemetry buffer, telemetry is not uploaded",
            MAX_BATCH * MAX_SAMPLE_JSON
        );
    }

    loop {
        thread::sleep(UPLOAD_INTERVAL);
        status_log.poll();
        collect(&rx, &mut pending);
        // Keep the newest samples until there is a network (and a buffer) to send them over
        if !wifi::is_up() || body.capacity() == 0 {
            continue;
        }

        while !pending.is_empty() {
            let conn = match &mut http {
                Some(conn) => conn,
                None => match new_http(UPLOAD_TIMEOUT) {
                    Ok(conn) => http.insert(conn),
                    Err(e) => {
                        log::error!("Creating HTTP connection failed: {e:?}");
                        break;
                    }
                },
            };

            let n = pending.len().min(MAX_BATCH);
            let samples = &pending.make_contiguous()[..n];
            if let Err(e) = serialize(&mut body, samples) {
                log::error!("Telemetry batch of {n} samples dropped: {e}");
                pending.drain(..n);
                continue;
            }
            match post_batch(conn, &url, &body) {
                Ok(()) => {
                    pending.drain(..n);
                    SHARED.link.mark_alive();
                    if failing {
                        log::info!("Telemetry upload working again");
                        failing = false;
                    }
                }
                Err(e) => {
                    if !failing {
                        log::warn!(
                            "Telemetry upload failed, keeping the newest {MAX_PENDING} samples: {e:?}"
                        );
                        failing = true;
                    }
                    // The connection may be left mid-request, start over with a fresh one
                    http = None;
                    thread::sleep(RETRY_DELAY);
                    break;
                }
            }
            // New samples kept arriving during the upload
            collect(&rx, &mut pending);
        }
    }
}

/// Move new samples from the channel into `pending`, dropping the oldest when it is full. Never
/// allocates: `pending` was created with room for MAX_PENDING.
fn collect(rx: &Receiver<Telemetry>, pending: &mut VecDeque<Telemetry>) {
    for sample in rx.try_iter() {
        if pending.len() == MAX_PENDING {
            pending.pop_front();
        }
        pending.push_back(sample);
    }
}

/// Writes into a Vec without ever growing it: past its capacity it fails instead.
struct Fixed<'a>(&'a mut Vec<u8>);

impl io::Write for Fixed<'_> {
    fn write(&mut self, data: &[u8]) -> io::Result<usize> {
        if self.0.len() + data.len() > self.0.capacity() {
            return Err(io::Error::other("batch larger than the telemetry buffer"));
        }
        self.0.extend_from_slice(data);
        Ok(data.len())
    }

    fn flush(&mut self) -> io::Result<()> {
        Ok(())
    }
}

/// The JSON body of a POST into `body`, which keeps its capacity.
fn serialize(body: &mut Vec<u8>, samples: &[Telemetry]) -> serde_json::Result<()> {
    body.clear();
    serde_json::to_writer(Fixed(body), &Batch { samples })
}

fn post_batch(http: &mut EspHttpConnection, url: &str, body: &[u8]) -> anyhow::Result<()> {
    let len = body.len().to_string();

    http.initiate_request(
        Method::Post,
        url,
        &[
            ("content-type", "application/json"),
            ("content-length", &len),
        ],
    )?;
    http.write_all(body)?;
    http.initiate_response()?;
    let status = http.status();

    // Read the (empty) response body so the connection can be reused
    let mut buf = [0u8; 64];
    while http.read(&mut buf)? > 0 {}

    anyhow::ensure!(
        (200..300).contains(&status),
        "server returned HTTP {status}"
    );
    Ok(())
}

/// Logs the control core's Status: every change of mode or link, plus a periodic summary.
struct StatusLog {
    last_mode: Option<Mode>,
    last_link_ok: bool,
    last_summary: Instant,
}

impl StatusLog {
    fn new() -> Self {
        Self {
            last_mode: None,
            last_link_ok: false,
            last_summary: Instant::now(),
        }
    }

    fn poll(&mut self) {
        let s = SHARED.status.read();

        if self.last_mode != Some(s.mode) {
            log::info!("Control mode {:?} (pitch {:+.1} deg)", s.mode, s.pitch_deg);
            self.last_mode = Some(s.mode);
        }
        if self.last_link_ok != s.link_ok {
            if s.link_ok {
                log::info!("Server link up, motion commands active");
            } else {
                log::warn!("Server link lost, speed/turn zeroed (still balancing in place)");
            }
            self.last_link_ok = s.link_ok;
        }

        if self.last_summary.elapsed() >= STATUS_LOG_INTERVAL {
            self.last_summary = Instant::now();
            let tof = if s.tof_up {
                format!("tof {:.0} Hz, {}% valid", s.tof_hz, s.tof_valid_pct)
            } else {
                "tof down".to_string()
            };
            log::info!(
                "control: {:?} pitch {:+.1} deg | dt {}..{} us, compute max {} us | imu errors {}, telemetry dropped {} | {tof}",
                s.mode,
                s.pitch_deg,
                s.dt_min_us,
                s.dt_max_us,
                s.loop_max_us,
                s.imu_errors,
                s.telemetry_dropped,
            );
        }
    }
}
