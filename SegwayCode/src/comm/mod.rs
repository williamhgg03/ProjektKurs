// The networking core (core 0): WiFi, setpoints in, telemetry out, piano notes and LED frames in. Best effort:
// nothing here may stop the control loop, and nothing here may return or panic (that would
// reboot the chip and drop the robot), so every error is logged and retried.

pub mod leds;
pub mod setpoints;
pub mod sound;
pub mod telemetry;
pub mod wifi;

use std::time::Duration;

use esp_idf_svc::http::Method;
use esp_idf_svc::http::client::{Configuration as HttpConfiguration, EspHttpConnection};

/// Injected by build.rs from wifi.env or the environment, never stored in source.
pub const SERVER_URL: &str = env!("SERVER_URL");

fn new_http(timeout: Duration) -> anyhow::Result<EspHttpConnection> {
    Ok(EspHttpConnection::new(&HttpConfiguration {
        timeout: Some(timeout),
        ..Default::default()
    })?)
}

/// GET `url` and hand the body to `chunk` piece by piece. Fails on a status other than 200, a
/// body over `max_len` bytes or an error from `chunk`; the connection may then be left
/// mid-response, so drop it.
fn get_with(
    http: &mut EspHttpConnection,
    url: &str,
    accept: &str,
    max_len: usize,
    mut chunk: impl FnMut(&[u8]) -> anyhow::Result<()>,
) -> anyhow::Result<()> {
    http.initiate_request(Method::Get, url, &[("accept", accept)])?;
    http.initiate_response()?;
    let status = http.status();
    anyhow::ensure!(status == 200, "server returned HTTP {status}");

    let mut total = 0;
    let mut buf = [0u8; 512];
    loop {
        let n = http.read(&mut buf)?;
        if n == 0 {
            return Ok(());
        }
        total += n;
        anyhow::ensure!(total <= max_len, "response longer than {max_len} bytes");
        chunk(&buf[..n])?;
    }
}

/// GET `url` and return the body, see `get_with`.
fn get(
    http: &mut EspHttpConnection,
    url: &str,
    accept: &str,
    max_len: usize,
) -> anyhow::Result<Vec<u8>> {
    let mut body = Vec::new();
    get_with(http, url, accept, max_len, |b| {
        body.extend_from_slice(b);
        Ok(())
    })?;
    Ok(body)
}
