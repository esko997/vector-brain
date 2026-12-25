use anyhow::Result;
use std::io::ErrorKind;
use std::net::TcpStream;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::mpsc::{self, Receiver, Sender};
use std::sync::Arc;
use std::thread::{self, JoinHandle};
use std::time::{Duration, Instant};
use tungstenite::stream::MaybeTlsStream;
use tungstenite::{connect, Message, WebSocket};
use vector_proto::{frame_tag, BodyCommand, BodyEvent};

pub enum OutboundFrame {
    Event(BodyEvent),
    MicPcm16k(Vec<i16>),
    CameraJpeg(Vec<u8>),
}

pub enum InboundFrame {
    Command(BodyCommand),
    SpeakerPcm32k(Vec<i16>),
}

pub struct BrainLink {
    tx: Sender<OutboundFrame>,
    rx: Receiver<InboundFrame>,
    connected: Arc<AtomicBool>,
    stop: Arc<AtomicBool>,
    handle: Option<JoinHandle<()>>,
}

impl BrainLink {
    pub fn start(ws_url: String, hello: BodyEvent) -> Result<Self> {
        let (out_tx, out_rx) = mpsc::channel::<OutboundFrame>();
        let (in_tx, in_rx) = mpsc::channel::<InboundFrame>();
        let connected = Arc::new(AtomicBool::new(false));
        let stop = Arc::new(AtomicBool::new(false));

        let conn_t = Arc::clone(&connected);
        let stop_t = Arc::clone(&stop);

        let handle = thread::Builder::new()
            .name("brain-ws".to_string())
            .spawn(move || ws_loop(ws_url, hello, out_rx, in_tx, conn_t, stop_t))?;

        Ok(Self {
            tx: out_tx,
            rx: in_rx,
            connected,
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

    pub fn try_recv(&self) -> Option<InboundFrame> {
        self.rx.try_recv().ok()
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

fn ws_loop(
    ws_url: String,
    hello: BodyEvent,
    out_rx: Receiver<OutboundFrame>,
    in_tx: Sender<InboundFrame>,
    connected: Arc<AtomicBool>,
    stop: Arc<AtomicBool>,
) {
    let mut backoff_ms = 1000u64;

    while !stop.load(Ordering::Relaxed) {
        // Drain stale outbound queue while disconnected
        while out_rx.try_recv().is_ok() {}

        eprintln!("[net] Connecting to {}", ws_url);
        match connect(&ws_url) {
            Ok((mut ws, _resp)) => {
                eprintln!("[net] Connected to brain!");
                backoff_ms = 1000;
                connected.store(true, Ordering::Relaxed);

                if let Some(bytes) = encode_outbound(OutboundFrame::Event(hello.clone())) {
                    let _ = ws.send(Message::Binary(bytes.into()));
                }
                set_nonblocking(&mut ws);

                let mut last_ping = Instant::now();
                'session: while !stop.load(Ordering::Relaxed) {
                    let mut did_work = false;

                    // Send queued outbound frames (bounded burst per tick so RX stays responsive)
                    for _ in 0..16 {
                        match out_rx.try_recv() {
                            Ok(frame) => {
                                did_work = true;
                                if let Some(bytes) = encode_outbound(frame) {
                                    match ws.send(Message::Binary(bytes.into())) {
                                        Ok(()) => {}
                                        Err(tungstenite::Error::Io(ref e))
                                            if e.kind() == ErrorKind::WouldBlock => {}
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

                    // Keepalive ping every 5s
                    if last_ping.elapsed() >= Duration::from_secs(5) {
                        let _ = ws.send(Message::Ping(vec![1, 2, 3].into()));
                        last_ping = Instant::now();
                    }

                    // Read all available inbound frames
                    for _ in 0..32 {
                        match ws.read() {
                            Ok(Message::Binary(data)) => {
                                did_work = true;
                                if data.is_empty() {
                                    continue;
                                }
                                match data[0] {
                                    frame_tag::BODY_CMD_JSON => {
                                        if let Ok(cmd) =
                                            serde_json::from_slice::<BodyCommand>(&data[1..])
                                        {
                                            let _ = in_tx.send(InboundFrame::Command(cmd));
                                        }
                                    }
                                    frame_tag::SPEAKER_PCM_32K => {
                                        let payload = &data[1..];
                                        let mut pcm = Vec::with_capacity(payload.len() / 2);
                                        for ch in payload.chunks_exact(2) {
                                            pcm.push(i16::from_le_bytes([ch[0], ch[1]]));
                                        }
                                        let _ = in_tx.send(InboundFrame::SpeakerPcm32k(pcm));
                                    }
                                    _ => {}
                                }
                            }
                            Ok(Message::Text(txt)) => {
                                did_work = true;
                                if let Ok(cmd) = serde_json::from_str::<BodyCommand>(&txt) {
                                    let _ = in_tx.send(InboundFrame::Command(cmd));
                                }
                            }
                            Ok(Message::Ping(p)) => {
                                did_work = true;
                                let _ = ws.send(Message::Pong(p));
                            }
                            Ok(Message::Pong(_)) => {
                                did_work = true;
                            }
                            Ok(Message::Close(_)) => {
                                eprintln!("[net] Brain closed WebSocket");
                                break 'session;
                            }
                            Ok(_) => {}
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
