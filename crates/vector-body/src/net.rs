use anyhow::Result;
use std::io::ErrorKind;
use std::net::{TcpStream, ToSocketAddrs};
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::mpsc::{self, Receiver, Sender};
use std::sync::Arc;
use std::thread::{self, JoinHandle};
use std::time::{Duration, Instant};
use tungstenite::client::client_with_config;
use tungstenite::http::Uri;
use tungstenite::protocol::WebSocketConfig;
use tungstenite::stream::MaybeTlsStream;
use tungstenite::{HandshakeError, Message, WebSocket};
use vector_proto::{frame_tag, BodyCommand, BodyEvent};

/// TCP connect timeout (per resolved address) so shutdown is never blocked for minutes.
const CONNECT_TIMEOUT: Duration = Duration::from_secs(3);
/// Read/write timeout for the blocking WebSocket handshake.
const HANDSHAKE_TIMEOUT: Duration = Duration::from_secs(3);
/// Keepalive ping period; the brain's pongs (or any other frame) prove the link is alive.
const PING_INTERVAL: Duration = Duration::from_secs(1);
/// No frame of any kind from the brain for this long => half-open link, drop and reconnect.
const RX_LIVENESS_TIMEOUT: Duration = Duration::from_secs(5);
/// Socket not writable for this long => drop and reconnect.
const TX_STALL_TIMEOUT: Duration = Duration::from_secs(5);
/// Hard bound on bytes tungstenite may queue while the socket is not writable.
const MAX_WRITE_BUFFER: usize = 512 * 1024;

pub enum OutboundFrame {
    Event(BodyEvent),
    MicPcm16k(Vec<i16>),
    CameraJpeg(Arc<[u8]>),
}

impl OutboundFrame {
    /// Bulk media frames are dropped first when the socket is backlogged; events/telemetry are kept.
    fn is_droppable(&self) -> bool {
        matches!(
            self,
            OutboundFrame::MicPcm16k(_) | OutboundFrame::CameraJpeg(_)
        )
    }
}

pub enum InboundFrame {
    Command(BodyCommand),
    SpeakerPcm32k(Vec<i16>),
}

pub struct BrainLink {
    tx: Sender<OutboundFrame>,
    rx: Receiver<(u64, InboundFrame)>,
    connected: Arc<AtomicBool>,
    session: Arc<AtomicU64>,
    stop: Arc<AtomicBool>,
    handle: Option<JoinHandle<()>>,
}

impl BrainLink {
    pub fn start(ws_url: String, hello: BodyEvent) -> Result<Self> {
        let (out_tx, out_rx) = mpsc::channel::<OutboundFrame>();
        let (in_tx, in_rx) = mpsc::channel::<(u64, InboundFrame)>();
        let connected = Arc::new(AtomicBool::new(false));
        let session = Arc::new(AtomicU64::new(0));
        let stop = Arc::new(AtomicBool::new(false));

        let conn_t = Arc::clone(&connected);
        let session_t = Arc::clone(&session);
        let stop_t = Arc::clone(&stop);

        let handle = thread::Builder::new()
            .name("brain-ws".to_string())
            .spawn(move || ws_loop(ws_url, hello, out_rx, in_tx, conn_t, session_t, stop_t))?;

        Ok(Self {
            tx: out_tx,
            rx: in_rx,
            connected,
            session,
            stop,
            handle: Some(handle),
        })
    }

    pub fn is_connected(&self) -> bool {
        self.connected.load(Ordering::Relaxed)
    }

    pub fn send(&self, frame: OutboundFrame) {
        let _ = self.tx.send(frame);
    }

    /// Monotonic id of the current/most recent brain session (bumped on every successful connect).
    pub fn session_id(&self) -> u64 {
        self.session.load(Ordering::Relaxed)
    }

    /// Next inbound frame of the *current* session; frames queued by an earlier session are discarded.
    pub fn try_recv(&self) -> Option<InboundFrame> {
        while let Ok((sid, frame)) = self.rx.try_recv() {
            if sid == self.session_id() {
                return Some(frame);
            }
        }
        None
    }
}

impl Drop for BrainLink {
    fn drop(&mut self) {
        self.stop.store(true, Ordering::Relaxed);
        if let Some(h) = self.handle.take() {
            let _ = h.join();
        }
    }
}

fn encode_outbound(frame: OutboundFrame) -> Option<Vec<u8>> {
    match frame {
        OutboundFrame::Event(ev) => {
            let json = serde_json::to_vec(&ev).ok()?;
            let mut out = Vec::with_capacity(1 + json.len());
            out.push(frame_tag::BODY_EVENT_JSON);
            out.extend_from_slice(&json);
            Some(out)
        }
        OutboundFrame::MicPcm16k(samples) => {
            let mut out = Vec::with_capacity(1 + samples.len() * 2);
            out.push(frame_tag::MIC_PCM_16K);
            for s in samples {
                out.extend_from_slice(&s.to_le_bytes());
            }
            Some(out)
        }
        OutboundFrame::CameraJpeg(jpeg) => {
            let mut out = Vec::with_capacity(1 + jpeg.len());
            out.push(frame_tag::CAMERA_JPEG);
            out.extend_from_slice(&jpeg);
            Some(out)
        }
    }
}

fn set_nonblocking(ws: &mut WebSocket<MaybeTlsStream<TcpStream>>) {
    if let MaybeTlsStream::Plain(ref stream) = ws.get_ref() {
        let _ = stream.set_nonblocking(true);
        let _ = stream.set_nodelay(true);
    }
}

/// Extract `(host, port)` from a `ws://host[:port]/path` URL (TLS is not compiled in).
fn parse_ws_endpoint(ws_url: &str) -> Result<(String, u16), String> {
    let uri = ws_url
        .parse::<Uri>()
        .map_err(|e| format!("invalid URL: {}", e))?;
    if uri.scheme_str() != Some("ws") {
        return Err("only ws:// URLs are supported".to_string());
    }
    let host = uri
        .host()
        .ok_or_else(|| "no host name in URL".to_string())?;
    let host = host.trim_start_matches('[').trim_end_matches(']');
    if host.is_empty() {
        return Err("empty host name in URL".to_string());
    }
    Ok((host.to_string(), uri.port_u16().unwrap_or(80)))
}

/// Connect + WebSocket handshake with bounded timeouts and a bounded write buffer.
fn connect_brain(
    ws_url: &str,
    stop: &AtomicBool,
) -> Result<WebSocket<MaybeTlsStream<TcpStream>>, String> {
    let (host, port) = parse_ws_endpoint(ws_url)?;
    let addrs = (host.as_str(), port)
        .to_socket_addrs()
        .map_err(|e| format!("resolve {}: {}", host, e))?;

    let mut last_err = format!("no addresses for {}", host);
    for addr in addrs {
        if stop.load(Ordering::Relaxed) {
            return Err("shutting down".to_string());
        }
        let stream = match TcpStream::connect_timeout(&addr, CONNECT_TIMEOUT) {
            Ok(s) => s,
            Err(e) => {
                last_err = format!("{}: {}", addr, e);
                continue;
            }
        };
        let _ = stream.set_nodelay(true);
        let _ = stream.set_read_timeout(Some(HANDSHAKE_TIMEOUT));
        let _ = stream.set_write_timeout(Some(HANDSHAKE_TIMEOUT));

        let config = WebSocketConfig::default().max_write_buffer_size(MAX_WRITE_BUFFER);
        return match client_with_config(ws_url, MaybeTlsStream::Plain(stream), Some(config)) {
            Ok((ws, _resp)) => Ok(ws),
            Err(HandshakeError::Failure(e)) => Err(format!("handshake: {}", e)),
            Err(HandshakeError::Interrupted(_)) => Err("handshake timed out".to_string()),
        };
    }
    Err(last_err)
}

/// Send (write + flush) one message on the non-blocking socket.
/// `Ok(true)`: fully flushed. `Ok(false)`: socket not writable (message queued in tungstenite's
/// bounded write buffer, or dropped because that buffer is full). `Err`: fatal, drop the session.
fn ws_send(
    ws: &mut WebSocket<MaybeTlsStream<TcpStream>>,
    msg: Message,
) -> Result<bool, tungstenite::Error> {
    match ws.send(msg) {
        Ok(()) => Ok(true),
        Err(tungstenite::Error::Io(ref e)) if e.kind() == ErrorKind::WouldBlock => Ok(false),
        Err(tungstenite::Error::WriteBufferFull(_)) => Ok(false),
        Err(e) => Err(e),
    }
}

fn ws_loop(
    ws_url: String,
    hello: BodyEvent,
    out_rx: Receiver<OutboundFrame>,
    in_tx: Sender<(u64, InboundFrame)>,
    connected: Arc<AtomicBool>,
    session: Arc<AtomicU64>,
    stop: Arc<AtomicBool>,
) {
    let mut backoff_ms = 1000u64;

    while !stop.load(Ordering::Relaxed) {
        // Drain stale outbound queue while disconnected
        while out_rx.try_recv().is_ok() {}

        eprintln!("[net] Connecting to {}", ws_url);
        match connect_brain(&ws_url, &stop) {
            Ok(mut ws) => {
                eprintln!("[net] Connected to brain!");
                backoff_ms = 1000;
                // Frames queued while connecting are stale too
                while out_rx.try_recv().is_ok() {}
                let sid = session.fetch_add(1, Ordering::Relaxed) + 1;
                connected.store(true, Ordering::Relaxed);

                // Still in blocking mode (bounded by HANDSHAKE_TIMEOUT) for the hello frame
                if let Some(bytes) = encode_outbound(OutboundFrame::Event(hello.clone())) {
                    let _ = ws.send(Message::Binary(bytes.into()));
                }
                set_nonblocking(&mut ws);

                let mut last_ping = Instant::now();
                let mut last_rx = Instant::now();
                // Set while the socket is not accepting our data (send/flush returned WouldBlock)
                let mut backlogged_since: Option<Instant> = None;
                let mut dropped_media = 0u64;

                'session: while !stop.load(Ordering::Relaxed) {
                    let mut did_work = false;

                    // Retry flushing queued data; bail out if the socket stays unwritable
                    if let Some(since) = backlogged_since {
                        match ws.flush() {
                            Ok(()) => {
                                backlogged_since = None;
                                if dropped_media > 0 {
                                    eprintln!(
                                        "[net] Socket writable again ({} media frames dropped)",
                                        dropped_media
                                    );
                                    dropped_media = 0;
                                }
                            }
                            Err(tungstenite::Error::Io(ref e))
                                if e.kind() == ErrorKind::WouldBlock =>
                            {
                                if since.elapsed() >= TX_STALL_TIMEOUT {
                                    eprintln!(
                                        "[net] Socket not writable for {}s, reconnecting",
                                        TX_STALL_TIMEOUT.as_secs()
                                    );
                                    break 'session;
                                }
                            }
                            Err(e) => {
                                eprintln!("[net] WS flush error: {}", e);
                                break 'session;
                            }
                        }
                    }

                    // Send queued outbound frames (bounded burst per tick so RX stays responsive)
                    for _ in 0..16 {
                        match out_rx.try_recv() {
                            Ok(frame) => {
                                did_work = true;
                                // Backpressure: shed camera/mic first, keep events & telemetry
                                if backlogged_since.is_some() && frame.is_droppable() {
                                    dropped_media += 1;
                                    continue;
                                }
                                if let Some(bytes) = encode_outbound(frame) {
                                    match ws_send(&mut ws, Message::Binary(bytes.into())) {
                                        Ok(true) => backlogged_since = None,
                                        Ok(false) => {
                                            backlogged_since.get_or_insert_with(Instant::now);
                                        }
                                        Err(e) => {
                                            eprintln!("[net] WS send error: {}", e);
                                            break 'session;
                                        }
                                    }
                                }
                            }
                            Err(_) => break,
                        }
                    }

                    // Keepalive ping: the brain's pong (or any frame) refreshes `last_rx`
                    if last_ping.elapsed() >= PING_INTERVAL {
                        match ws_send(&mut ws, Message::Ping(vec![1, 2, 3].into())) {
                            Ok(true) => backlogged_since = None,
                            Ok(false) => {
                                backlogged_since.get_or_insert_with(Instant::now);
                            }
                            Err(e) => {
                                eprintln!("[net] WS ping error: {}", e);
                                break 'session;
                            }
                        }
                        last_ping = Instant::now();
                    }

                    // Read all available inbound frames
                    for _ in 0..32 {
                        match ws.read() {
                            Ok(Message::Binary(data)) => {
                                did_work = true;
                                last_rx = Instant::now();
                                if data.is_empty() {
                                    continue;
                                }
                                match data[0] {
                                    frame_tag::BODY_CMD_JSON => {
                                        if let Ok(cmd) =
                                            serde_json::from_slice::<BodyCommand>(&data[1..])
                                        {
                                            let _ = in_tx.send((sid, InboundFrame::Command(cmd)));
                                        }
                                    }
                                    frame_tag::SPEAKER_PCM_32K => {
                                        let payload = &data[1..];
                                        let mut pcm = Vec::with_capacity(payload.len() / 2);
                                        for ch in payload.chunks_exact(2) {
                                            pcm.push(i16::from_le_bytes([ch[0], ch[1]]));
                                        }
                                        let _ = in_tx.send((sid, InboundFrame::SpeakerPcm32k(pcm)));
                                    }
                                    _ => {}
                                }
                            }
                            Ok(Message::Text(txt)) => {
                                did_work = true;
                                last_rx = Instant::now();
                                if let Ok(cmd) = serde_json::from_str::<BodyCommand>(&txt) {
                                    let _ = in_tx.send((sid, InboundFrame::Command(cmd)));
                                }
                            }
                            Ok(Message::Ping(_)) => {
                                // tungstenite queues the pong itself and flushes it on the next read/write
                                did_work = true;
                                last_rx = Instant::now();
                            }
                            Ok(Message::Pong(_)) => {
                                did_work = true;
                                last_rx = Instant::now();
                            }
                            Ok(Message::Close(_)) => {
                                eprintln!("[net] Brain closed WebSocket");
                                break 'session;
                            }
                            Ok(_) => {
                                last_rx = Instant::now();
                            }
                            Err(tungstenite::Error::Io(ref e))
                                if e.kind() == ErrorKind::WouldBlock
                                    || e.kind() == ErrorKind::TimedOut =>
                            {
                                break;
                            }
                            Err(e) => {
                                eprintln!("[net] WS read error: {}", e);
                                break 'session;
                            }
                        }
                    }

                    if last_rx.elapsed() >= RX_LIVENESS_TIMEOUT {
                        eprintln!(
                            "[net] No frames from brain for {}s, reconnecting",
                            RX_LIVENESS_TIMEOUT.as_secs()
                        );
                        break 'session;
                    }

                    if !did_work {
                        thread::sleep(Duration::from_millis(5));
                    }
                }

                connected.store(false, Ordering::Relaxed);
                let _ = ws.close(None);
            }
            Err(e) => {
                eprintln!("[net] Connect failed ({}), retrying in {}ms", e, backoff_ms);
            }
        }

        // Interruptible backoff sleep
        let end = Instant::now() + Duration::from_millis(backoff_ms);
        while Instant::now() < end && !stop.load(Ordering::Relaxed) {
            thread::sleep(Duration::from_millis(100));
        }
        backoff_ms = (backoff_ms * 2).min(5000);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parses_ws_endpoints() {
        assert_eq!(
            parse_ws_endpoint("ws://192.168.1.2:8765/ws/body"),
            Ok(("192.168.1.2".to_string(), 8765))
        );
        assert_eq!(
            parse_ws_endpoint("ws://brain.local/ws/body"),
            Ok(("brain.local".to_string(), 80))
        );
        assert_eq!(
            parse_ws_endpoint("ws://[::1]:9000/ws"),
            Ok(("::1".to_string(), 9000))
        );
        assert!(parse_ws_endpoint("wss://brain.local/ws/body").is_err());
        assert!(parse_ws_endpoint("http://brain.local/").is_err());
        assert!(parse_ws_endpoint("not a url").is_err());
    }

    #[test]
    fn media_frames_are_shed_before_events() {
        assert!(OutboundFrame::MicPcm16k(vec![0; 4]).is_droppable());
        assert!(OutboundFrame::CameraJpeg(Arc::from(&[1u8, 2, 3][..])).is_droppable());
        assert!(!OutboundFrame::Event(BodyEvent::TouchTap { timestamp_ms: 1 }).is_droppable());
    }

    #[test]
    fn outbound_frames_are_tagged() {
        let jpeg = encode_outbound(OutboundFrame::CameraJpeg(Arc::from(&[9u8, 8, 7][..]))).unwrap();
        assert_eq!(jpeg, vec![frame_tag::CAMERA_JPEG, 9, 8, 7]);

        let mic = encode_outbound(OutboundFrame::MicPcm16k(vec![0x0102, -2])).unwrap();
        assert_eq!(mic, vec![frame_tag::MIC_PCM_16K, 0x02, 0x01, 0xFE, 0xFF]);

        let ev = encode_outbound(OutboundFrame::Event(BodyEvent::TouchTap {
            timestamp_ms: 7,
        }))
        .unwrap();
        assert_eq!(ev[0], frame_tag::BODY_EVENT_JSON);
        assert!(std::str::from_utf8(&ev[1..]).unwrap().contains("touch_tap"));
    }

    #[test]
    fn write_buffer_bound_is_valid_for_tungstenite() {
        // tungstenite panics unless max_write_buffer_size > write_buffer_size
        let cfg = WebSocketConfig::default().max_write_buffer_size(MAX_WRITE_BUFFER);
        assert!(cfg.max_write_buffer_size > cfg.write_buffer_size);
    }
}
