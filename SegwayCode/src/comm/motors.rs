// Motor duty in: long-polls the server for what the /deadband page asks and drives the motors.
//
//   GET /device/motors?since=N  -> {"version": V, "left": -1..1, "right": -1..1}
//
// The server answers at once when the version differs from `since`, otherwise within 1 s, so a
// working link answers at least every second. Any failure (WiFi down, HTTP error, timeout,
// bad JSON) puts the TB6612 in standby before retrying. The duty goes to the motors as is, no
// deadband compensation: that is what this test measures.

use std::thread;

use esp_idf_svc::http::client::EspHttpConnection;
use serde::Deserialize;

use super::wifi::{self, Wifi};
use super::{SERVER_URL, get, new_http};
use crate::config::{HTTP_TIMEOUT, RETRY_DELAY};
use crate::motors::Tb6612;

#[derive(Debug, Deserialize)]
struct MotorCommand {
    version: u64,
    // Through f64: serde_json's f32 parsing is not exact on the ESP32
    left: f64,
    right: f64,
}

/// A command is well under 100 bytes.
const MAX_COMMAND_LEN: usize = 1024;

/// Runs on the main thread forever.
pub fn run(mut wifi: Wifi, mut motors: Tb6612<'static>) -> ! {
    let url = format!("{SERVER_URL}/device/motors");
    let mut http: Option<EspHttpConnection> = None;
    let mut since: Option<u64> = None;
    log::info!("Motor deadband test, polling {url}");

    loop {
        if !wifi.is_connected().unwrap_or(false) {
            stop(&mut motors);
            http = None;
            since = None;
            if let Err(e) = wifi::connect(&mut wifi) {
                log::error!("WiFi connect failed, retrying: {e:?}");
                thread::sleep(RETRY_DELAY);
                continue;
            }
        }

        let conn = match &mut http {
            Some(conn) => conn,
            None => match new_http(HTTP_TIMEOUT) {
                Ok(conn) => http.insert(conn),
                Err(e) => {
                    log::error!("Creating HTTP connection failed: {e:?}");
                    stop(&mut motors);
                    thread::sleep(RETRY_DELAY);
                    continue;
                }
            },
        };

        match fetch(conn, &url, since) {
            Ok(cmd) => {
                if since != Some(cmd.version) {
                    log::info!("v{}: left {:.4}, right {:.4}", cmd.version, cmd.left, cmd.right);
                }
                // Every answer, so the motors come back after a stop() without a new version
                if let Err(e) = motors.drive(cmd.left as f32, cmd.right as f32) {
                    log::error!("Motor write failed: {e:?}");
                    stop(&mut motors);
                }
                since = Some(cmd.version);
            }
            Err(e) => {
                log::warn!("Fetching the motor command failed, motors stopped: {e:?}");
                stop(&mut motors);
                since = None;
                // The connection may be left mid-request, start over with a fresh one
                http = None;
                thread::sleep(RETRY_DELAY);
            }
        }
    }
}

fn stop(motors: &mut Tb6612<'static>) {
    if let Err(e) = motors.stop() {
        log::error!("Motor stop failed: {e:?}");
    }
}

fn fetch(http: &mut EspHttpConnection, url: &str, since: Option<u64>) -> anyhow::Result<MotorCommand> {
    let url = match since {
        Some(v) => format!("{url}?since={v}"),
        None => url.to_string(),
    };
    let body = get(http, &url, "application/json", MAX_COMMAND_LEN)?;
    Ok(serde_json::from_slice(&body)?)
}
