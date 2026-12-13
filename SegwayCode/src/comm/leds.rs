// LED strip: the server's LED strip page on the WS2812 strip on A7 (led.rs). Two threads on
// core 0, so a 25 s long-poll never holds up the drawing:
//
//   "net-led"  long-polls GET /device/led and hands each new setting to the drawer
//   "led"      owns the strip. Frame mode: writes the server's frame. Wall distance modes:
//              redraws every LED_RENDER_INTERVAL from the validated ToF wall distance that the
//              control core leaves in SHARED.wall (led_frame.rs), writing only on a change
//
//   GET /device/led?since=N  -> {"version": V, "mode": "frame" | "distance_color" | "distance_bar",
//                                "num_leds": N, "brightness": B, "max_distance_m": D,
//                                "leds": [{"r":..,"g":..,"b":..}, ...]}   (leds: frame mode only)
//
// The server waits up to 25 s for a change when `since` is the current version. While it is
// unreachable the strip keeps going: the last frame stays, a distance mode keeps updating.

use std::sync::mpsc::{self, Receiver, RecvTimeoutError, SyncSender};
use std::thread;
use std::time::Duration;

use esp_idf_svc::hal::cpu::{self, Core};
use esp_idf_svc::hal::gpio::AnyOutputPin;
use esp_idf_svc::http::client::EspHttpConnection;
use serde::Deserialize;

use super::{SERVER_URL, get, new_http};
use crate::config::{
    LED_HTTP_TIMEOUT, LED_MAX_BODY, LED_PRIORITY, LED_RENDER_INTERVAL, LED_RENDER_STACK, LED_STACK,
    LED_WALL_MAX_AGE_MS, RETRY_DELAY,
};
use crate::led::LedStrip;
use crate::led_frame::{self, Mode, Rgb};
use crate::rtos;
use crate::shared::{SHARED, f32_via_f64};

/// The server's own limit on the strip length.
const MAX_LEDS: usize = 1024;

/// Body of `GET /device/led`. Fields an older server doesn't send get defaults (frame mode).
#[derive(Deserialize)]
struct DeviceFrame {
    version: u64,
    #[serde(default)]
    mode: Mode,
    #[serde(default)]
    num_leds: Option<usize>,
    #[serde(default = "full_brightness")]
    brightness: u8,
    #[serde(default = "default_max_distance", deserialize_with = "f32_via_f64")]
    max_distance_m: f32,
    #[serde(default)]
    leds: Vec<Rgb>,
}

fn full_brightness() -> u8 {
    255
}

fn default_max_distance() -> f32 {
    8.0
}

/// Wait for the other connections to the server to work before starting, so a robot without
/// WiFi doesn't log a failure every RETRY_DELAY.
const START_WHEN_ALIVE_MS: u32 = 5000;

/// Start both LED threads on core 0 (the RMT driver and its interrupt are created there).
pub fn spawn(pin: AnyOutputPin<'static>) -> anyhow::Result<()> {
    let (tx, rx) = mpsc::sync_channel(2);
    rtos::spawn_pinned(
        c"led",
        Core::Core0,
        LED_PRIORITY,
        LED_RENDER_STACK,
        move || {
            log::info!("LED strip thread running on {:?}", cpu::core());
            // A broken strip must never stop the robot: log and go without LEDs
            match LedStrip::new(pin) {
                Ok(strip) => draw(strip, rx),
                Err(e) => log::error!("LED strip setup failed, no LEDs: {e:?}"),
            }
        },
    )?;
    rtos::spawn_pinned(
        c"net-led",
        Core::Core0,
        LED_PRIORITY,
        LED_STACK,
        move || poll(tx),
    )?;
    Ok(())
}

/// The "led" thread: shows the latest setting from the server.
fn draw(mut strip: LedStrip<'static>, settings: Receiver<DeviceFrame>) {
    let mut current: Option<DeviceFrame> = None;
    // The distance frame being built and the one on the strip now
    let mut frame: Vec<Rgb> = Vec::new();
    let mut shown: Vec<Rgb> = Vec::new();
    let mut listening = true;

    loop {
        let distance_mode = current.as_ref().is_some_and(|c| c.mode != Mode::Frame);
        let wait = if distance_mode {
            LED_RENDER_INTERVAL
        } else {
            Duration::from_secs(1)
        };
        if listening {
            match settings.recv_timeout(wait) {
                Ok(new) => {
                    log::info!(
                        "LED v{}: {:?}, {} LEDs",
                        new.version,
                        new.mode,
                        new.num_leds.unwrap_or(new.leds.len())
                    );
                    if new.mode == Mode::Frame {
                        write(&mut strip, &new.leds);
                    }
                    // Whatever is on the strip, a distance mode redraws it now
                    shown.clear();
                    current = Some(new);
                }
                Err(RecvTimeoutError::Timeout) => {}
                // The poller is gone (it never returns): keep drawing what we have
                Err(RecvTimeoutError::Disconnected) => listening = false,
            }
        } else {
            thread::sleep(wait);
        }

        let Some(c) = current.as_ref().filter(|c| c.mode != Mode::Frame) else {
            continue;
        };
        let num_leds = c.num_leds.unwrap_or(0).min(MAX_LEDS);
        let distance = SHARED.wall.latest(LED_WALL_MAX_AGE_MS);
        led_frame::distance_frame(
            c.mode,
            distance,
            num_leds,
            c.brightness,
            c.max_distance_m,
            &mut frame,
        );
        if frame != shown {
            write(&mut strip, &frame);
            std::mem::swap(&mut frame, &mut shown);
        }
    }
}

fn write(strip: &mut LedStrip<'static>, leds: &[Rgb]) {
    if let Err(e) = strip.write(leds) {
        log::error!("LED write failed: {e}");
    }
}

/// The "net-led" thread: long-polls the server and passes on every new version.
fn poll(settings: SyncSender<DeviceFrame>) {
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
                let version = frame.version;
                if since != Some(version) && settings.send(frame).is_err() {
                    // No drawer (the strip failed to start): nothing left to do
                    return;
                }
                since = Some(version);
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

/// GET the current setting. With `since` set the server waits until it changes (or its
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
