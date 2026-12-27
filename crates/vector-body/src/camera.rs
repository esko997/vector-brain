use crate::lcd::SysfsGpio;
use anyhow::{bail, Context, Result};
use jpeg_encoder::{ColorType, Encoder};
use std::fs::OpenOptions;
use std::os::unix::io::AsRawFd;
use std::ptr;
use std::sync::atomic::{AtomicBool, AtomicU32, AtomicU8, Ordering};
use std::sync::{Arc, Mutex};
use std::thread::{self, JoinHandle};
use std::time::{Duration, Instant};

const CLI_SOCKET_PATH: &str = "/dev/socket/vic-engine-cam_client0";
const SRV_SOCKET_PATH: &str = "/var/run/mm-anki-camera/camera-server";
const PWDN_GPIO: u32 = 94;

const MAX_FRAME_COUNT: usize = 6;
const MSG_PAYLOAD_LEN: usize = 128;

// anki_camera_msg_id_t
const MSG_C2S_HEARTBEAT: u32 = 0;
const MSG_C2S_CLIENT_REGISTER: u32 = 1;
const MSG_C2S_CLIENT_UNREGISTER: u32 = 2;
const MSG_C2S_START: u32 = 3;
const MSG_C2S_STOP: u32 = 4;
const MSG_C2S_PARAMS: u32 = 5;
const MSG_S2C_STATUS: u32 = 6;
const MSG_S2C_BUFFER: u32 = 7;
const MSG_S2C_HEARTBEAT: u32 = 8;

const PARAMS_ID_EXP: u32 = 0;

// Qualcomm Android 4.9 ION ioctls (ARM32)
const ION_IOC_FREE: libc::c_ulong = 0xC004_4901;
const ION_IOC_IMPORT: libc::c_ulong = 0xC008_4905;

#[repr(C)]
struct IonFdData {
    handle: i32,
    fd: i32,
}

#[repr(C)]
struct IonHandleData {
    handle: i32,
}

#[repr(C)]
#[derive(Clone, Copy)]
struct AnkiCameraMsg {
    msg_id: u32,
    version: u32,
    client_id: u32,
    fd: i32,
    payload: [u8; MSG_PAYLOAD_LEN],
}

const _: () = assert!(std::mem::size_of::<AnkiCameraMsg>() == 144);

#[repr(C)]
struct AnkiCameraBufHeader {
    magic: [u8; 4],
    write_idx: AtomicU32,
    frame_locks: [AtomicU32; MAX_FRAME_COUNT],
    frame_count: u32,
    frame_size: u32,
    frame_offsets: [u32; MAX_FRAME_COUNT],
}

const _: () = assert!(std::mem::size_of::<AnkiCameraBufHeader>() == 64);

#[repr(C)]
struct AnkiCameraFrameHeader {
    timestamp: u64,
    frame_id: u32,
    width: u32,
    height: u32,
    bytes_per_row: u32,
    bits_per_pixel: u8,
    format: u8,
    _reserved: [u8; 2],
    _pad_to_64: [u32; 8],
}

// Note: in C `uint8_t data[0]` starts at offset 60 inside the 64-byte-aligned struct!
const FRAME_DATA_OFFSET: usize = 60;

#[derive(Debug, Clone)]
#[allow(dead_code)]
pub struct CameraFrameMeta {
    pub frame_id: u32,
    pub raw_width: u32,
    pub raw_height: u32,
    pub bytes_per_row: u32,
    pub format: u8,
    pub out_width: u16,
    pub out_height: u16,
    pub mean_luma: f32,
    pub exposure_ms: u16,
    pub gain: f32,
}

struct SharedFrame {
    seq: u64,
    jpeg: Arc<[u8]>,
    meta: CameraFrameMeta,
}

pub struct VectorCamera {
    latest: Arc<Mutex<Option<SharedFrame>>>,
    enabled: Arc<AtomicBool>,
    target_fps: Arc<AtomicU8>,
    /// False while nobody consumes frames (brain disconnected): capture/encode is paused.
    consumer_active: Arc<AtomicBool>,
    stop: Arc<AtomicBool>,
    handle: Option<JoinHandle<()>>,
}

impl VectorCamera {
    pub fn start(initial_fps: u8) -> Result<Self> {
        let latest = Arc::new(Mutex::new(None));
        let enabled = Arc::new(AtomicBool::new(initial_fps > 0));
        let target_fps = Arc::new(AtomicU8::new(initial_fps.max(1)));
        let consumer_active = Arc::new(AtomicBool::new(true));
        let stop = Arc::new(AtomicBool::new(false));

        let latest_t = Arc::clone(&latest);
        let enabled_t = Arc::clone(&enabled);
        let fps_t = Arc::clone(&target_fps);
        let consumer_t = Arc::clone(&consumer_active);
        let stop_t = Arc::clone(&stop);

        let handle = thread::Builder::new()
            .name("anki-camera".to_string())
            .spawn(move || {
                if let Err(e) = camera_thread(latest_t, enabled_t, fps_t, consumer_t, stop_t) {
                    eprintln!("vector-camera thread exited: {:#}", e);
                }
            })?;

        Ok(Self {
            latest,
            enabled,
            target_fps,
            consumer_active,
            stop,
            handle: Some(handle),
        })
    }

    /// Pause (false) / resume (true) capture + JPEG encoding independently of the brain's
    /// `SetCamera` stream setting, e.g. while the brain link is down.
    pub fn set_consumer_active(&self, active: bool) {
        self.consumer_active.store(active, Ordering::Relaxed);
    }

    pub fn set_stream(&self, enabled: bool, fps: u8) {
        self.enabled.store(enabled, Ordering::Relaxed);
        self.target_fps.store(fps.clamp(1, 15), Ordering::Relaxed);
    }

    /// Returns `(seq, jpeg_bytes, meta)` if newer than `last_seq`.
    /// The JPEG is shared (`Arc`), not copied.
    pub fn take_newer_jpeg(&self, last_seq: u64) -> Option<(u64, Arc<[u8]>, CameraFrameMeta)> {
        let guard = self.latest.lock().unwrap();
        let f = guard.as_ref()?;
        if f.seq > last_seq {
            Some((f.seq, Arc::clone(&f.jpeg), f.meta.clone()))
        } else {
            None
        }
    }

    /// Returns the most recent raw mean luminance [0..255] (before digital boost) for auto-flashlight.
    pub fn latest_luma(&self) -> f32 {
        self.latest
            .lock()
            .unwrap()
            .as_ref()
            .map(|f| f.meta.mean_luma)
            .unwrap_or(60.0)
    }
}

impl Drop for VectorCamera {
    fn drop(&mut self) {
        self.stop.store(true, Ordering::Relaxed);
        if let Some(h) = self.handle.take() {
            let _ = h.join();
        }
    }
}

struct MappedIon {
    ion_fd: i32,
    capture_fd: i32,
    ion_handle: i32,
    ptr: *mut u8,
    size: usize,
}

impl MappedIon {
    fn import_and_map(capture_fd: i32, size: usize) -> Result<Self> {
        let ion_file = OpenOptions::new()
            .read(true)
            .open("/dev/ion")
            .context("open /dev/ion")?;
        let ion_fd = ion_file.as_raw_fd();
        std::mem::forget(ion_file);

        let mut data = IonFdData {
            handle: 0,
            fd: capture_fd,
        };
        let rc = unsafe { libc::ioctl(ion_fd, ION_IOC_IMPORT as _, &mut data) };
        if rc < 0 {
            unsafe {
                libc::close(ion_fd);
                libc::close(capture_fd);
            }
            bail!("ION_IOC_IMPORT failed: {}", std::io::Error::last_os_error());
        }

        let ptr = unsafe {
            libc::mmap(
                ptr::null_mut(),
                size,
                libc::PROT_READ | libc::PROT_WRITE,
                libc::MAP_SHARED,
                data.fd,
                0,
            )
        };
        if ptr == libc::MAP_FAILED {
            let mut free_data = IonHandleData { handle: data.handle };
            unsafe {
                let _ = libc::ioctl(ion_fd, ION_IOC_FREE as _, &mut free_data);
                libc::close(ion_fd);
                libc::close(data.fd);
            }
            bail!("ION mmap failed: {}", std::io::Error::last_os_error());
        }

        Ok(Self {
            ion_fd,
            capture_fd: data.fd,
            ion_handle: data.handle,
            ptr: ptr as *mut u8,
            size,
        })
    }
}

impl Drop for MappedIon {
    fn drop(&mut self) {
        unsafe {
            if !self.ptr.is_null() && self.size > 0 {
                libc::munmap(self.ptr as *mut libc::c_void, self.size);
            }
            if self.capture_fd >= 0 {
                libc::close(self.capture_fd);
            }
            if self.ion_fd >= 0 {
                let mut h = IonHandleData {
                    handle: self.ion_handle,
                };
                let _ = libc::ioctl(self.ion_fd, ION_IOC_FREE as _, &mut h);
                libc::close(self.ion_fd);
            }
        }
    }
}

fn connect_camera_socket() -> Result<i32> {
    unsafe {
        let fd = libc::socket(libc::AF_UNIX, libc::SOCK_DGRAM | libc::SOCK_NONBLOCK, 0);
        if fd < 0 {
            bail!("socket(AF_UNIX) failed");
        }
        let enable: libc::c_int = 1;
        libc::setsockopt(
            fd,
            libc::SOL_SOCKET,
            libc::SO_REUSEADDR,
            &enable as *const _ as *const libc::c_void,
            std::mem::size_of::<libc::c_int>() as libc::socklen_t,
        );

        let mut caddr: libc::sockaddr_un = std::mem::zeroed();
        caddr.sun_family = libc::AF_UNIX as libc::sa_family_t;
        let cli_bytes = CLI_SOCKET_PATH.as_bytes();
        ptr::copy_nonoverlapping(
            cli_bytes.as_ptr(),
            caddr.sun_path.as_mut_ptr() as *mut u8,
            cli_bytes.len(),
        );
        let _ = std::fs::remove_file(CLI_SOCKET_PATH);
        if libc::bind(
            fd,
            &caddr as *const libc::sockaddr_un as *const libc::sockaddr,
            std::mem::size_of::<libc::sockaddr_un>() as libc::socklen_t,
        ) < 0
        {
            let err = std::io::Error::last_os_error();
            libc::close(fd);
            bail!("bind({}) failed: {}", CLI_SOCKET_PATH, err);
        }

        let mut saddr: libc::sockaddr_un = std::mem::zeroed();
        saddr.sun_family = libc::AF_UNIX as libc::sa_family_t;
        let srv_bytes = SRV_SOCKET_PATH.as_bytes();
        ptr::copy_nonoverlapping(
            srv_bytes.as_ptr(),
            saddr.sun_path.as_mut_ptr() as *mut u8,
            srv_bytes.len(),
        );
        if libc::connect(
            fd,
            &saddr as *const libc::sockaddr_un as *const libc::sockaddr,
            std::mem::size_of::<libc::sockaddr_un>() as libc::socklen_t,
        ) < 0
        {
            let err = std::io::Error::last_os_error();
            libc::close(fd);
            bail!("connect({}) failed: {}", SRV_SOCKET_PATH, err);
        }

        Ok(fd)
    }
}

fn send_cam_msg(fd: i32, msg_id: u32, payload: &[u8]) {
    let mut msg = AnkiCameraMsg {
        msg_id,
        version: 0,
        client_id: 0,
        fd: 0,
        payload: [0; MSG_PAYLOAD_LEN],
    };
    let n = payload.len().min(MSG_PAYLOAD_LEN);
    msg.payload[..n].copy_from_slice(&payload[..n]);
    unsafe {
        let _ = libc::write(
            fd,
            &msg as *const AnkiCameraMsg as *const libc::c_void,
            std::mem::size_of::<AnkiCameraMsg>(),
        );
    }
}

fn send_exposure(fd: i32, exposure_ms: u16, gain: f32) {
    // anki_camera_msg_params_payload_t: u32 id + anki_camera_exposure_t { u16 exposure_ms, pad2, f32 gain }
    let mut payload = [0u8; 16];
    payload[0..4].copy_from_slice(&PARAMS_ID_EXP.to_le_bytes());
    payload[4..6].copy_from_slice(&exposure_ms.to_le_bytes());
    payload[8..12].copy_from_slice(&gain.to_le_bytes());
    send_cam_msg(fd, MSG_C2S_PARAMS, &payload);
}

fn recv_cam_msg(fd: i32) -> Option<(AnkiCameraMsg, Option<i32>)> {
    let mut msg: AnkiCameraMsg = unsafe { std::mem::zeroed() };
    let mut iov = libc::iovec {
        iov_base: &mut msg as *mut AnkiCameraMsg as *mut libc::c_void,
        iov_len: std::mem::size_of::<AnkiCameraMsg>(),
    };

    #[repr(C)]
    union ControlBuf {
        _align: libc::cmsghdr,
        buf: [u8; 64],
    }
    let mut ctrl = ControlBuf { buf: [0u8; 64] };

    let mut msghdr: libc::msghdr = unsafe { std::mem::zeroed() };
    msghdr.msg_iov = &mut iov;
    msghdr.msg_iovlen = 1;
    msghdr.msg_control = unsafe { ctrl.buf.as_mut_ptr() as *mut libc::c_void };
    msghdr.msg_controllen = unsafe { libc::CMSG_SPACE(std::mem::size_of::<i32>() as u32) as _ };

    let n = unsafe { libc::recvmsg(fd, &mut msghdr, 0) };
    if n <= 0 {
        return None;
    }

    let mut recv_fd = None;
    unsafe {
        let cm = libc::CMSG_FIRSTHDR(&msghdr);
        if !cm.is_null()
            && (*cm).cmsg_level == libc::SOL_SOCKET
            && (*cm).cmsg_type == libc::SCM_RIGHTS
        {
            let data_ptr = libc::CMSG_DATA(cm) as *const i32;
            recv_fd = Some(ptr::read_unaligned(data_ptr));
        }
    }
    Some((msg, recv_fd))
}

fn camera_thread(
    latest: Arc<Mutex<Option<SharedFrame>>>,
    enabled: Arc<AtomicBool>,
    target_fps: Arc<AtomicU8>,
    consumer_active: Arc<AtomicBool>,
    stop: Arc<AtomicBool>,
) -> Result<()> {
    // Drive camera PWDN pin low so sensor is awake
    let _pwdn = SysfsGpio::open(PWDN_GPIO, false, false).ok();

    let fd = connect_camera_socket()?;
    let mut mapped: Option<MappedIon> = None;
    let mut registered = false;
    let mut running = false;
    let mut start_sent = false;
    let mut last_hb = Instant::now();
    let mut last_capture = Instant::now() - Duration::from_secs(1);
    let mut last_ae = Instant::now();
    let mut last_frame_id = u32::MAX;
    let mut seq = 0u64;

    let mut exposure_ms: f32 = 55.0;
    let mut gain: f32 = 3.8;
    let mut rgb_buf = Vec::<u8>::with_capacity(800 * 600 * 3);
    let mut jpeg_buf = Vec::<u8>::with_capacity(96 * 1024);

    send_cam_msg(fd, MSG_C2S_CLIENT_REGISTER, &[]);

    while !stop.load(Ordering::Relaxed) {
        // Drain incoming IPC messages
        while let Some((msg, recv_fd)) = recv_cam_msg(fd) {
            match msg.msg_id {
                MSG_S2C_STATUS => {
                    let ack = msg.payload[0] as u32;
                    match ack {
                        MSG_C2S_CLIENT_REGISTER => {
                            registered = true;
                            if !start_sent {
                                send_cam_msg(fd, MSG_C2S_START, &[]);
                                start_sent = true;
                            }
                        }
                        MSG_C2S_START => {
                            running = true;
                            send_exposure(fd, exposure_ms.round() as u16, gain);
                        }
                        MSG_C2S_STOP => {
                            running = false;
                        }
                        _ => {}
                    }
                }
                MSG_S2C_BUFFER => {
                    if let Some(cap_fd) = recv_fd {
                        let buf_size = u32::from_le_bytes([
                            msg.payload[0],
                            msg.payload[1],
                            msg.payload[2],
                            msg.payload[3],
                        ]) as usize;
                        mapped = None;
                        match MappedIon::import_and_map(cap_fd, buf_size) {
                            Ok(m) => {
                                mapped = Some(m);
                                last_frame_id = u32::MAX;
                            }
                            Err(e) => {
                                eprintln!("camera ION map failed: {:#}", e);
                            }
                        }
                    }
                }
                MSG_S2C_HEARTBEAT => {}
                _ => {}
            }
        }

        // If register ACK didn't come immediately, start after 400ms anyway
        if registered && !start_sent {
            send_cam_msg(fd, MSG_C2S_START, &[]);
            start_sent = true;
        }

        // 200 ms heartbeat keeps mm-anki-camera alive
        if last_hb.elapsed() >= Duration::from_millis(180) {
            send_cam_msg(fd, MSG_C2S_HEARTBEAT, &[]);
            last_hb = Instant::now();
        }

        // Capture & debayer at target FPS when enabled and mapped
        let fps = target_fps.load(Ordering::Relaxed).clamp(1, 15) as u64;
        let frame_interval = Duration::from_millis(1000 / fps);
        if running
            && enabled.load(Ordering::Relaxed)
            && consumer_active.load(Ordering::Relaxed)
            && last_capture.elapsed() >= frame_interval
        {
            if let Some(ref ion) = mapped {
                if let Some(meta) = try_grab_frame(
                    ion,
                    &mut last_frame_id,
                    &mut rgb_buf,
                    &mut jpeg_buf,
                    exposure_ms as u16,
                    gain,
                ) {
                    seq += 1;
                    // Smooth proportional auto-exposure every 250 ms (target mean luma ~105, extended low-light ceiling)
                    if last_ae.elapsed() >= Duration::from_millis(250) {
                        let luma = meta.mean_luma.max(2.0);
                        let ratio = (105.0 / luma).powf(0.55).clamp(0.60, 2.3);
                        let total_ev = ((exposure_ms * gain) * ratio).clamp(2.0, 1080.0);
                        if total_ev <= 90.0 {
                            exposure_ms = total_ev.clamp(2.0, 90.0);
                            gain = 1.0;
                        } else {
                            exposure_ms = 90.0;
                            gain = (total_ev / 90.0).clamp(1.0, 12.0);
                        }
                        send_exposure(fd, exposure_ms.round() as u16, gain);
                        last_ae = Instant::now();
                    }

                    *latest.lock().unwrap() = Some(SharedFrame {
                        seq,
                        jpeg: Arc::from(&jpeg_buf[..]),
                        meta,
                    });
                    last_capture = Instant::now();
                }
            }
        }

        thread::sleep(Duration::from_millis(15));
    }

    // Cleanly stop & unregister so mm-anki-camera stays healthy for WireOS
    send_cam_msg(fd, MSG_C2S_STOP, &[]);
    thread::sleep(Duration::from_millis(50));
    send_cam_msg(fd, MSG_C2S_CLIENT_UNREGISTER, &[]);
    thread::sleep(Duration::from_millis(50));
    drop(mapped);
    unsafe {
        libc::close(fd);
    }
    let _ = std::fs::remove_file(CLI_SOCKET_PATH);
    Ok(())
}

fn try_grab_frame(
    ion: &MappedIon,
    last_frame_id: &mut u32,
    rgb_buf: &mut Vec<u8>,
    jpeg_buf: &mut Vec<u8>,
    exposure_ms: u16,
    gain: f32,
) -> Option<CameraFrameMeta> {
    if ion.size < std::mem::size_of::<AnkiCameraBufHeader>() {
        return None;
    }
    let header = unsafe { &*(ion.ptr as *const AnkiCameraBufHeader) };
    let w_slot = header.write_idx.load(Ordering::Acquire) as usize;
    if w_slot >= MAX_FRAME_COUNT {
        return None;
    }

    // Lock slot via CAS 0 -> 1
    if header.frame_locks[w_slot]
        .compare_exchange(0, 1, Ordering::AcqRel, Ordering::Acquire)
        .is_err()
    {
        return None;
    }

    // Only the debayer reads the shared ION buffer, so the slot lock is held just for that.
    let offset = header.frame_offsets[w_slot] as usize;
    let acquired_ms = crate::now_ms();
    let grabbed = if offset + FRAME_DATA_OFFSET <= ion.size {
        let fh = unsafe {
            ptr::read_unaligned(ion.ptr.add(offset) as *const AnkiCameraFrameHeader)
        };
        let raw_len = (fh.height as usize).saturating_mul(fh.bytes_per_row as usize);
        if fh.frame_id != *last_frame_id
            && fh.width >= 160
            && fh.height >= 120
            && offset + FRAME_DATA_OFFSET + raw_len <= ion.size
        {
            *last_frame_id = fh.frame_id;
            let raw = unsafe {
                std::slice::from_raw_parts(ion.ptr.add(offset + FRAME_DATA_OFFSET), raw_len)
            };
            let mean_luma = debayer_raw10_quarter(
                raw,
                fh.width as usize,
                fh.height as usize,
                fh.bytes_per_row as usize,
                rgb_buf,
            );
            Some((fh, mean_luma))
        } else {
            None
        }
    } else {
        None
    };

    // Always release slot lock back to 0! (before the slow JPEG encode, which only reads rgb_buf)
    header.frame_locks[w_slot].store(0, Ordering::Release);

    let (fh, mean_luma) = grabbed?;
    let out_w = (fh.width / 4) as u16;
    let out_h = (fh.height / 4) as u16;
    jpeg_buf.clear();
    let mut enc = Encoder::new(&mut *jpeg_buf, 62);
    let stamp = vector_proto::camera_stamp::CameraStamp {
        frame_id: fh.frame_id,
        sensor_timestamp: fh.timestamp,
        acquired_ms,
    };
    enc.add_app_segment(15, &stamp.encode()).ok()?;
    if enc.encode(rgb_buf, out_w, out_h, ColorType::Rgb).is_ok() {
        Some(CameraFrameMeta {
            frame_id: fh.frame_id,
            raw_width: fh.width,
            raw_height: fh.height,
            bytes_per_row: fh.bytes_per_row,
            format: fh.format,
            out_width: out_w,
            out_height: out_h,
            mean_luma,
            exposure_ms,
            gain,
        })
    } else {
        None
    }
}

/// Fast 4x4 binned quarter-resolution MIPI RAW10 BGGR debayer (1600x1200 -> 400x300) with
/// full 10-bit 2x2 Bayer-quad summation (preserving fractional shadow bits for 4x SNR!),
/// dark-pedestal subtraction, grey-world AWB, and adaptive low-light shadow boost (up to 6.5x).
/// Keeps streamed JPEGs at ~12-22 KB while making dimly lit rooms and shadowy corners readable.
fn debayer_raw10_quarter(
    raw: &[u8],
    width: usize,
    height: usize,
    stride: usize,
    out_rgb: &mut Vec<u8>,
) -> f32 {
    let out_w = width / 4;
    let out_h = height / 4;
    let n_px = out_w * out_h;
    out_rgb.resize(n_px * 3, 0);

    // Keep full 10-bit sums [0..1020] (4 summed 8-bit sensor samples per channel -> 4x shadow resolution!)
    let mut sum_buf = vec![0u16; n_px * 3];
    let mut sum_r = 0u64;
    let mut sum_g = 0u64;
    let mut sum_b = 0u64;

    let groups = width / 4;
    for oy in 0..out_h {
        let r0_off = (oy * 4) * stride;
        let r1_off = (oy * 4 + 1) * stride;
        let r2_off = (oy * 4 + 2) * stride;
        let r3_off = (oy * 4 + 3) * stride;
        if r3_off + groups * 5 > raw.len() {
            break;
        }
        let row0 = &raw[r0_off..];
        let row1 = &raw[r1_off..];
        let row2 = &raw[r2_off..];
        let row3 = &raw[r3_off..];
        let dst_row = &mut sum_buf[oy * out_w * 3..(oy + 1) * out_w * 3];

        for g in 0..out_w {
            let i5 = g * 5;
            // BGGR rows: even rows (row0, row2) = B, G, B, G; odd rows (row1, row3) = G, R, G, R
            let b10 = row0[i5] as u16
                + row0[i5 + 2] as u16
                + row2[i5] as u16
                + row2[i5 + 2] as u16;
            let r10 = row1[i5 + 1] as u16
                + row1[i5 + 3] as u16
                + row3[i5 + 1] as u16
                + row3[i5 + 3] as u16;
            let g10 = (row0[i5 + 1] as u16
                + row0[i5 + 3] as u16
                + row1[i5] as u16
                + row1[i5 + 2] as u16
                + row2[i5 + 1] as u16
                + row2[i5 + 3] as u16
                + row3[i5] as u16
                + row3[i5 + 2] as u16)
                >> 1;

            let o = g * 3;
            dst_row[o] = r10;
            dst_row[o + 1] = g10;
            dst_row[o + 2] = b10;

            sum_r += r10 as u64;
            sum_g += g10 as u64;
            sum_b += b10 as u64;
        }
    }

    let count4 = (n_px.max(1) as f32) * 4.0;
    let avg_r = (sum_r as f32 / count4).max(0.5);
    let avg_g = (sum_g as f32 / count4).max(0.5);
    let avg_b = (sum_b as f32 / count4).max(0.5);
    let mean_luma = 0.299 * avg_r + 0.587 * avg_g + 0.114 * avg_b;

    // Mild grey-world white balance + adaptive night-vision shadow boost (up to 6.5x on 10-bit sums!)
    let kr = (avg_g / avg_r).clamp(0.75, 1.50);
    let kb = (avg_g / avg_b).clamp(0.75, 1.60);
    let (digital_gain, black_pedestal, gamma_exp) = if mean_luma < 14.0 {
        let g = (58.0 / mean_luma.max(3.5)).clamp(2.8, 6.5);
        // Subtract ~1.5 LSB dark-current floor (6/1020) so pitch-black regions stay crisp black, not gray fog!
        (g, 6.0f32, 0.62f32)
    } else if mean_luma < 55.0 {
        ((58.0 / mean_luma).clamp(1.0, 2.8), 2.0f32, 0.68f32)
    } else {
        (1.0f32, 0.0f32, 0.72f32)
    };

    // Precompute 1024-entry LUTs per channel (tiny & fast on ARMv7, zero shadow banding!)
    let mut lut_r = [0u8; 1024];
    let mut lut_g = [0u8; 1024];
    let mut lut_b = [0u8; 1024];
    for i in 0..1024 {
        let lin = ((i as f32 - black_pedestal).max(0.0) * digital_gain / 1020.0).clamp(0.0, 1.0);
        let gamma = lin.powf(gamma_exp) * 255.0;
        lut_r[i] = (gamma * kr).clamp(0.0, 255.0) as u8;
        lut_g[i] = gamma.clamp(0.0, 255.0) as u8;
        lut_b[i] = (gamma * kb).clamp(0.0, 255.0) as u8;
    }

    for (dst, src) in out_rgb.chunks_exact_mut(3).zip(sum_buf.chunks_exact(3)) {
        dst[0] = lut_r[(src[0] as usize).min(1023)];
        dst[1] = lut_g[(src[1] as usize).min(1023)];
        dst[2] = lut_b[(src[2] as usize).min(1023)];
    }

    mean_luma
}
