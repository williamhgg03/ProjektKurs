// Sends the held button to the server as a Segway drive command.
//
// The server zeroes the motion if it hasn't heard from us for 1 s (its dead-man
// timeout), so while a button is held the command is repeated every RESEND, and
// a zero command is sent once when the button is released.
//
// The link is assumed to be unreliable (phone hotspots, walking out of range):
// every network step has a timeout, a connection that sat idle is replaced
// before use, and any failure drops the connection and starts over.

#![allow(
    clippy::large_stack_frames,
    reason = "the task's state lives in static task storage, not on a stack"
)]

use defmt::{info, warn};
use embassy_net::Stack;
use embassy_net::dns::DnsSocket;
use embassy_net::tcp::client::TcpClient;
use embassy_time::{Duration, Instant, Timer, with_timeout};
use embedded_io_async::{Read, Write};
use reqwless::client::{HttpClient, HttpResource};
use reqwless::headers::ContentType;
use reqwless::request::RequestBuilder;

use crate::controller::{DRIVE_SIGNAL, Direction, LINK_SIGNAL, Link, STOP_BODY};

const SERVER_URL: &str = env!("SERVER_URL");
const DRIVE_PATH: &str = "/api/segway/drive";

/// How often the command is repeated while a button is held. Must be well under
/// the server's 1 s dead-man timeout.
const RESEND: Duration = Duration::from_millis(200);
const RECONNECT_DELAY: Duration = Duration::from_secs(1);

/// Longest a DNS lookup + TCP connect, or one request, may take. Without this
/// a request on a silently dead connection waits forever.
const NETWORK_TIMEOUT: Duration = Duration::from_secs(3);

/// A connection unused for this long is replaced before the next command.
/// Hotspots and NAT routers drop idle TCP connections without telling either
/// end, and the next request on one would never get an answer.
const MAX_IDLE: Duration = Duration::from_secs(5);

/// Room for the server's response headers; the drive endpoint answers with a
/// small JSON body.
pub const RX_BUF_SIZE: usize = 1024;

#[embassy_executor::task]
pub async fn drive_task(
    stack: Stack<'static>,
    tcp_client: TcpClient<'static, 1, 1500, 1500>,
    dns_client: DnsSocket<'static>,
    rx_buf: &'static mut [u8; RX_BUF_SIZE],
) {
    let mut held: Option<Direction> = None;
    // A command that still has to reach the server, kept across reconnects.
    let mut pending = false;

    loop {
        // Don't touch the network until there is Wi-Fi and an IP address
        if !stack.is_config_up() {
            LINK_SIGNAL.signal(Link::NoWifi);
            stack.wait_config_up().await;
        }

        let mut client = HttpClient::new(&tcp_client, &dns_client);
        let mut resource = match with_timeout(NETWORK_TIMEOUT, client.resource(SERVER_URL)).await {
            Ok(Ok(resource)) => resource,
            Ok(Err(e)) => {
                warn!("Connecting to the server failed: {:?}", e);
                link_failed(stack);
                Timer::after(RECONNECT_DELAY).await;
                continue;
            }
            Err(_) => {
                warn!("Connecting to the server timed out");
                link_failed(stack);
                Timer::after(RECONNECT_DELAY).await;
                continue;
            }
        };
        info!("Connected to {}", SERVER_URL);
        let mut last_used = Instant::now();

        loop {
            if !pending {
                let event = match held {
                    // Holding: resend when nothing changes for RESEND
                    Some(_) => with_timeout(RESEND, DRIVE_SIGNAL.wait()).await.ok(),
                    None => Some(DRIVE_SIGNAL.wait().await),
                };
                if let Some(direction) = event {
                    held = direction;
                }
            }
            // A newer touch state beats a command that failed to send
            if let Some(direction) = DRIVE_SIGNAL.try_take() {
                held = direction;
            }

            pending = true;

            // An idle connection may be dead without anyone knowing; replace it
            if last_used.elapsed() > MAX_IDLE {
                info!("Connection idle for too long, reconnecting");
                break;
            }

            let body = held.map_or(STOP_BODY, Direction::drive_body);
            match with_timeout(NETWORK_TIMEOUT, post_drive(&mut resource, body, rx_buf)).await {
                Ok(Ok(status)) => {
                    pending = false;
                    last_used = Instant::now();
                    if (200..300).contains(&status) {
                        LINK_SIGNAL.signal(Link::Ok);
                    } else {
                        warn!("Server rejected the drive command: HTTP {}", status);
                        LINK_SIGNAL.signal(Link::NoServer);
                    }
                }
                Ok(Err(e)) => {
                    warn!("Sending the drive command failed, reconnecting: {:?}", e);
                    link_failed(stack);
                    Timer::after(RECONNECT_DELAY).await;
                    break;
                }
                Err(_) => {
                    warn!("The server didn't answer in time, reconnecting");
                    link_failed(stack);
                    break;
                }
            }
        }
        // `resource` is dropped here, which closes the old connection
    }
}

/// Show why a request failed: no Wi-Fi at all, or Wi-Fi but no server.
fn link_failed(stack: Stack<'static>) {
    LINK_SIGNAL.signal(if stack.is_config_up() {
        Link::NoServer
    } else {
        Link::NoWifi
    });
}

/// POST `body` to the drive endpoint. Returns the HTTP status code.
async fn post_drive<C: Read + Write>(
    resource: &mut HttpResource<'_, C>,
    body: &'static str,
    rx_buf: &mut [u8],
) -> Result<u16, reqwless::Error> {
    let response = resource
        .post(DRIVE_PATH)
        .content_type(ContentType::ApplicationJson)
        .body(body.as_bytes())
        .send(rx_buf)
        .await?;
    let status = response.status.0;
    // Drain the body so the connection can be reused for the next command
    response.body().read_to_end().await?;
    Ok(status)
}
