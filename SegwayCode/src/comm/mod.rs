// The networking core (core 0): WiFi, setpoints in, telemetry out, piano notes in. Best effort:
// nothing here may stop the control loop, and nothing here may return or panic (that would
// reboot the chip and drop the robot), so every error is logged and retried.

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

/// GET `url` and return the body. Fails on a status other than 200 or a body over `max_len`
/// bytes; the connection may then be left mid-response, so drop it.
fn get(
    http: &mut EspHttpConnection,
    url: &str,
    accept: &str,
    max_len: usize,
) -> anyhow::Result<Vec<u8>> {
    http.initiate_request(Method::Get, url, &[("accept", accept)])?;
    http.initiate_response()?;
    let status = http.status();

    let mut body = Vec::new();
    let mut buf = [0u8; 512];
    loop {
        let n = http.read(&mut buf)?;
        if n == 0 {
            break;
        }
        anyhow::ensure!(
            body.len() + n <= max_len,
            "response longer than {max_len} bytes"
        );
        body.extend_from_slice(&buf[..n]);
    }

    anyhow::ensure!(status == 200, "server returned HTTP {status}");
    Ok(body)
}
