// Setpoints in: long-polls the server for the current Command and hands it to the control core.
// Adapted from the DC_testing branch's motor polling, with one difference: a network error never
// touches the motors. The control core zeroes speed/turn by itself when the link goes quiet
// (LINK_TIMEOUT_MS) and keeps balancing.
//
// It also designs the LQR gains whenever the command's tuning changes: the Riccati solver is a
// few ms of (software) f64 math, fine here, too slow for the control tick. The control core
// picks the gains up from SHARED.lqr.

use std::thread;
use std::time::Instant;

use esp_idf_svc::hal::cpu;
use esp_idf_svc::http::client::EspHttpConnection;

use super::wifi::{self, Wifi};
use super::{SERVER_URL, get, new_http};
use crate::buzzer::{self, Signal};
use crate::config::{LONG_POLL_TIMEOUT, RETRY_DELAY};
use crate::control::lqr::{self, Gains, Tuning};
use crate::control::model::Model;
use crate::shared::{Command, SHARED};

/// LQR gains for `tuning`, logged with how long the design took.
pub fn design_gains(model: &Model, tuning: &Tuning) -> anyhow::Result<Gains> {
    let start = Instant::now();
    let gains = lqr::design(model, tuning).map_err(|e| anyhow::anyhow!("LQR design: {e}"))?;
    log::info!(
        "LQR design for {tuning:?} took {} ms: K = {:?}",
        start.elapsed().as_millis(),
        gains.k.0
    );
    Ok(gains)
}

/// Runs on the main thread (core 0) forever.
pub fn run(mut wifi: Wifi, model: Model) -> ! {
    log::info!("Setpoint poller running on {:?}", cpu::core());
    while let Err(e) = wifi::connect(&mut wifi) {
        log::error!("WiFi connect failed, retrying: {e:?}");
        thread::sleep(RETRY_DELAY);
    }
    buzzer::notify(Signal::WifiUp);
    let mut wifi_up = true;

    let url = format!("{SERVER_URL}/device/segway");
    let mut http: Option<EspHttpConnection> = None;
    let mut since: Option<u64> = None;
    let mut tuning = Tuning::DEFAULT;

    log::info!("Polling {url}");
    loop {
        if !wifi.is_connected().unwrap_or(false) {
            log::warn!("WiFi lost, reconnecting");
            wifi::mark_down();
            if wifi_up {
                buzzer::notify(Signal::WifiLost);
                wifi_up = false;
            }
            http = None;
            if let Err(e) = wifi::connect(&mut wifi) {
                log::error!("Reconnect failed: {e:?}");
                thread::sleep(RETRY_DELAY);
                continue;
            }
        }
        if !wifi_up {
            buzzer::notify(Signal::WifiUp);
            wifi_up = true;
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

        match fetch_command(conn, &url, since) {
            Ok(cmd) => {
                SHARED.link.mark_alive();
                if since != Some(cmd.version) {
                    log::info!("Command v{}: {cmd:?}", cmd.version);
                    SHARED.commands.publish(cmd);
                    update_gains(&model, &mut tuning, cmd.lqr);
                }
                since = Some(cmd.version);
            }
            Err(e) => {
                log::warn!("Fetching command failed: {e:?}");
                since = None;
                // The connection may be left mid-request, start over with a fresh one
                http = None;
                thread::sleep(RETRY_DELAY);
            }
        }
    }
}

/// Redesign the gains if the tuning changed. Invalid tunings fall back to the default; a failed
/// design keeps the previous gains.
fn update_gains(model: &Model, current: &mut Tuning, requested: Tuning) {
    let wanted = if requested.is_valid() {
        requested
    } else {
        log::warn!("Invalid LQR tuning {requested:?}, using the default");
        Tuning::DEFAULT
    };
    if wanted == *current {
        return;
    }
    match design_gains(model, &wanted) {
        Ok(gains) => {
            SHARED.lqr.publish(gains);
            *current = wanted;
        }
        Err(e) => log::error!("{e:#}, keeping the previous gains"),
    }
}

/// A command is a few hundred bytes of JSON.
const MAX_COMMAND_LEN: usize = 16 * 1024;

/// GET the current command. With `since` set the server waits until the command changes (or
/// its long-poll timeout passes) before answering.
fn fetch_command(
    http: &mut EspHttpConnection,
    url: &str,
    since: Option<u64>,
) -> anyhow::Result<Command> {
    let url = match since {
        Some(v) => format!("{url}?since={v}"),
        None => url.to_string(),
    };
    let body = get(http, &url, "application/json", MAX_COMMAND_LEN)?;
    Ok(serde_json::from_slice(&body)?)
}
