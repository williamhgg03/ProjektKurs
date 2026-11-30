// LED strip in: long-polls the server's /device/led (the "LED strip" page) and writes each new
// frame to the WS2812 strip on A7 (led.rs). Ported from esp32-s3-testing/hello_esp32's main
// loop, as its own thread and connection on core 0 so it never delays a drive command.
//
//   GET /device/led?since=N   -> {"version": V, "leds": [{"r":..,"g":..,"b":..}, ...]}
//
// The server waits up to 25 s for a change when `since` is the current version, and always
// sends exactly the strip's length with the brightness applied, so the frame goes straight to
// the strip. While the server is unreachable the strip keeps its last frame.

use std::thread;
use std::time::Duration;

use esp_idf_svc::hal::cpu::{self, Core};
use esp_idf_svc::hal::gpio::AnyOutputPin;
use esp_idf_svc::http::client::EspHttpConnection;
use serde::Deserialize;

use super::{SERVER_URL, get, new_http};
use crate::config::{LED_HTTP_TIMEOUT, LED_MAX_BODY, LED_PRIORITY, LED_STACK, RETRY_DELAY};
use crate::led::{LedStrip, Rgb};
use crate::rtos;
use crate::shared::SHARED;

/// Body of `GET /device/led`.
#[derive(Deserialize)]
struct DeviceFrame {
    version: u64,
    leds: Vec<Rgb>,
}

/// Wait for the other connections to the server to work before starting, so a robot without
/// WiFi doesn't log a failure every RETRY_DELAY.
const START_WHEN_ALIVE_MS: u32 = 5000;

/// Start the LED thread on core 0 (the RMT driver and its interrupt are created there).
pub fn spawn(pin: AnyOutputPin<'static>) -> anyhow::Result<()> {
    rtos::spawn_pinned(
        c"net-led",
        Core::Core0,
        LED_PRIORITY,
        LED_STACK,
        move || {
            log::info!("LED strip thread running on {:?}", cpu::core());
            // A broken strip must never stop the robot: log and go without LEDs
            match LedStrip::new(pin) {
                Ok(strip) => run(strip),
                Err(e) => log::error!("LED strip setup failed, no LEDs: {e:?}"),
            }
        },
    )?;
    Ok(())
}

fn run(mut strip: LedStrip<'static>) {
    let url = format!("{SERVER_URL}/device/led");
    let mut http: Option<EspHttpConnection> = None;
    let mut since: Option<u64> = None;
    let mut failing = false;

    loop {
        if !SHARED.link.is_alive(START_WHEN_ALIVE_MS) {
            thread::sleep(Duration::from_millis(500));
            continue;
        }
        let conn = match &mut http {
            Some(conn) => conn,
            None => match new_http(LED_HTTP_TIMEOUT) {
                Ok(conn) => http.insert(conn),
                Err(e) => {
                    log::error!("Creating HTTP connection failed: {e:?}");
                    thread::sleep(RETRY_DELAY);
                    continue;
                }
            },
        };

        match fetch_frame(conn, &url, since) {
            Ok(frame) => {
                if failing {
                    log::info!("LED strip polling working again");
                    failing = false;
                }
                if since != Some(frame.version) {
                    log::info!("LED frame v{} ({} LEDs)", frame.version, frame.leds.len());
                    if let Err(e) = strip.write(&frame.leds) {
                        log::error!("LED write failed: {e}");
                    }
                }
                since = Some(frame.version);
            }
            Err(e) => {
                if !failing {
                    log::warn!("Fetching LED frame failed, retrying: {e:?}");
                    failing = true;
                }
                since = None;
                // The connection may be left mid-request, start over with a fresh one
                http = None;
                thread::sleep(RETRY_DELAY);
            }
        }
    }
}

/// GET the current frame. With `since` set the server waits until the frame changes (or its
/// long-poll timeout passes) before answering.
fn fetch_frame(
    http: &mut EspHttpConnection,
    url: &str,
    since: Option<u64>,
) -> anyhow::Result<DeviceFrame> {
    let url = match since {
        Some(v) => format!("{url}?since={v}"),
        None => url.to_string(),
    };
    let body = get(http, &url, "application/json", LED_MAX_BODY)?;
    Ok(serde_json::from_slice(&body)?)
}
