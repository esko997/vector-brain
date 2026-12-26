use anyhow::{Context, Result};
use std::fs::{self, File, OpenOptions};
use std::io::{Read, Write};
use std::os::unix::io::AsRawFd;
use std::path::Path;
use std::process::Command;
use std::thread;
use std::time::Duration;

const GPIO_LCD_WRX: u32 = 110;
const GPIO_LCD_RESET_MIDAS: u32 = 96;
const GPIO_LCD_RESET_SANTEK: u32 = 55;

const LCD_W_MIDAS: usize = 160;
const LCD_H_MIDAS: usize = 80;
const LCD_W_SANTEK: usize = 184;
const LCD_H_SANTEK: usize = 96;

const RSHIFT_SANTEK: u8 = 0x1C;
const XSHIFT_MIDAS: u16 = 0;
const YSHIFT_MIDAS: u16 = 0x18;

const SPI_IOC_RD_MODE: libc::c_ulong = 0x8001_6b01;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PanelKind {
    Midas,
    Santek,
}

impl PanelKind {
    pub fn width(self) -> usize {
        match self {
            PanelKind::Midas => LCD_W_MIDAS,
            PanelKind::Santek => LCD_W_SANTEK,
        }
    }

    pub fn height(self) -> usize {
        match self {
            PanelKind::Midas => LCD_H_MIDAS,
            PanelKind::Santek => LCD_H_SANTEK,
        }
    }
}

pub struct SysfsGpio {
    pin: u32,
    open_drain: bool,
    val_file: File,
}

impl SysfsGpio {
    pub fn base_offset() -> u32 {
        for p in [
            "/sys/devices/platform/soc/1000000.pinctrl/gpio/gpiochip0/base",
            "/sys/devices/soc/1000000.pinctrl/gpio/gpiochip0/base",
            "/sys/devices/soc.0/1000000.pinctrl/gpio/gpiochip911/base",
        ] {
            if let Ok(s) = fs::read_to_string(p) {
                if let Ok(v) = s.trim().parse::<u32>() {
                    return v;
                }
            }
        }
        0
    }

    fn export_if_needed(pin_num: u32) -> Result<()> {
        let dir = format!("/sys/class/gpio/gpio{}", pin_num);
        if Path::new(&dir).exists() {
            return Ok(());
        }
        if let Ok(mut f) = OpenOptions::new().write(true).open("/sys/class/gpio/export") {
            let _ = write!(f, "{}", pin_num);
        }
        if !Path::new(&dir).exists() {
            let _ = Command::new("/sbin/export-gpio")
                .arg(pin_num.to_string())
                .status();
        }
        for _ in 0..10 {
            if Path::new(&dir).exists() {
                return Ok(());
            }
            thread::sleep(Duration::from_millis(50));
        }
        anyhow::bail!("failed to export GPIO {}", pin_num);
    }

    pub fn open(gpio_num: u32, open_drain: bool, initial_high: bool) -> Result<Self> {
        let pin = gpio_num + Self::base_offset();
        Self::export_if_needed(pin)?;

        let dir_path = format!("/sys/class/gpio/gpio{}/direction", pin);
        let val_path = format!("/sys/class/gpio/gpio{}/value", pin);

        let init_dir = if open_drain {
            if initial_high { "in" } else { "out" }
        } else {
            "out"
        };
        fs::write(&dir_path, init_dir).with_context(|| format!("set direction {}", dir_path))?;

        let mut val_file = OpenOptions::new()
            .write(true)
            .open(&val_path)
            .with_context(|| format!("open {}", val_path))?;
        let _ = val_file.write_all(if open_drain || !initial_high { b"0" } else { b"1" });

        Ok(Self {
            pin,
            open_drain,
            val_file,
        })
    }

    pub fn set(&mut self, high: bool) {
        if self.open_drain {
            let dir_path = format!("/sys/class/gpio/gpio{}/direction", self.pin);
            let _ = fs::write(&dir_path, if high { "in" } else { "out" });
        } else {
            let _ = self.val_file.write_all(if high { b"1" } else { b"0" });
        }
    }
}

pub fn read_hw_version() -> u32 {
    let mut f = match File::open("/dev/mmcblk0p29") {
        Ok(f) => f,
        Err(_) => return 0x20,
    };
    let mut buf = [0u8; 8];
    if f.read_exact(&mut buf).is_ok() {
        u32::from_le_bytes([buf[4], buf[5], buf[6], buf[7]])
    } else {
        0x20
    }
}

pub fn read_esn() -> String {
    let mut f = match File::open("/dev/mmcblk0p29") {
        Ok(f) => f,
        Err(_) => return "00000000".to_string(),
    };
    let mut buf = [0u8; 4];
    if f.read_exact(&mut buf).is_ok() {
        let esn = u32::from_le_bytes(buf);
        format!("{:08x}", esn)
    } else {
        "00000000".to_string()
    }
}

pub fn set_backlight(level: u8) {
    let clamped = level.min(20);
    let text = format!("{:02}\n", clamped);
    for path in [
        "/sys/class/leds/face-backlight-left/brightness",
        "/sys/class/leds/face-backlight-right/brightness",
    ] {
        let _ = fs::write(path, &text);
    }
}

/// Force a real LCD write at least every this many identical (skipped) frames (~1 s at 60 Hz).
const LCD_MAX_SKIPPED_FRAMES: u32 = 60;

pub struct VectorLcd {
    pub kind: PanelKind,
    spi: File,
    max_transfer: usize,
    dnc: SysfsGpio,
    reset_midas: SysfsGpio,
    reset_santek: SysfsGpio,
    tx_scratch: Vec<u8>,
    /// True when the panel is known to show exactly `tx_scratch` (lets identical frames be skipped).
    frame_synced: bool,
    /// Identical frames skipped since the last real SPI write (bounded by a periodic refresh).
    skipped_frames: u32,
}

impl VectorLcd {
    pub fn init() -> Result<Self> {
        let hw = read_hw_version();
        let kind = if hw >= 0x20 {
            PanelKind::Midas
        } else {
            PanelKind::Santek
        };

        set_backlight(12);

        let dnc = SysfsGpio::open(GPIO_LCD_WRX, false, true)?;
        let reset_midas = SysfsGpio::open(GPIO_LCD_RESET_MIDAS, true, true)?;
        let reset_santek = SysfsGpio::open(GPIO_LCD_RESET_SANTEK, false, true)?;

        let spi = OpenOptions::new()
            .read(true)
            .write(true)
            .open("/dev/spidev1.0")
            .context("open /dev/spidev1.0")?;

        let mut mode: u8 = 0;
        unsafe {
            libc::ioctl(spi.as_raw_fd(), SPI_IOC_RD_MODE as _, &mut mode);
        }

        let max_transfer = fs::read_to_string("/sys/module/spidev/parameters/bufsiz")
            .ok()
            .and_then(|s| s.trim().parse::<usize>().ok())
            .unwrap_or(4096)
            .max(512);

        let pixel_bytes = kind.width() * kind.height() * 2;
        let mut lcd = Self {
            kind,
            spi,
            max_transfer,
            dnc,
            reset_midas,
            reset_santek,
            tx_scratch: vec![0u8; pixel_bytes],
            frame_synced: false,
            skipped_frames: 0,
        };

        // Hardware reset pulse
        thread::sleep(Duration::from_micros(50));
        lcd.reset_midas.set(false);
        lcd.reset_santek.set(false);
        thread::sleep(Duration::from_micros(50));
        lcd.reset_midas.set(true);
        lcd.reset_santek.set(true);
        thread::sleep(Duration::from_millis(120));

        lcd.init_panel();
        lcd.clear();
        Ok(lcd)
    }

    fn spi_write(&mut self, is_cmd: bool, data: &[u8]) {
        if data.is_empty() {
            return;
        }
        self.dnc.set(!is_cmd);
        let mut offset = 0;
        while offset < data.len() {
            let end = (offset + self.max_transfer).min(data.len());
            let _ = self.spi.write(&data[offset..end]);
            offset = end;
        }
    }

    fn cmd(&mut self, cmd: u8, data: &[u8], delay_ms: u64) {
        self.spi_write(true, &[cmd]);
        if !data.is_empty() {
            self.spi_write(false, data);
        }
        if delay_ms > 0 {
            thread::sleep(Duration::from_millis(delay_ms));
        }
    }

    fn init_panel(&mut self) {
        match self.kind {
            PanelKind::Midas => {
                let x_end = (LCD_W_MIDAS as u16) + XSHIFT_MIDAS - 1;
                let y_end = (LCD_H_MIDAS as u16) + YSHIFT_MIDAS - 1;
                self.cmd(0x01, &[], 150); // Software reset
                self.cmd(0x11, &[], 500); // Sleep out
                self.cmd(0x20, &[], 0); // Display inversion off
                self.cmd(0x36, &[0xA8], 0); // MADCTL
                self.cmd(0x3A, &[0x05], 0); // 16-bit RGB565
                self.cmd(
                    0xE0,
                    &[
                        0x07, 0x0e, 0x08, 0x07, 0x10, 0x07, 0x02, 0x07, 0x09, 0x0f, 0x25, 0x36,
                        0x00, 0x08, 0x04, 0x10,
                    ],
                    0,
                );
                self.cmd(
                    0xE1,
                    &[
                        0x0a, 0x0d, 0x08, 0x07, 0x0f, 0x07, 0x02, 0x07, 0x09, 0x0f, 0x25, 0x35,
                        0x00, 0x09, 0x04, 0x10,
                    ],
                    0,
                );
                self.cmd(0xFC, &[192], 0);
                self.cmd(0x13, &[], 100); // Normal display mode on
                self.cmd(0x26, &[0x02], 10); // Gamma
                self.cmd(0x29, &[], 10); // Display on
                self.cmd(
                    0x2A,
                    &[
                        (XSHIFT_MIDAS >> 8) as u8,
                        (XSHIFT_MIDAS & 0xFF) as u8,
                        (x_end >> 8) as u8,
                        (x_end & 0xFF) as u8,
                    ],
                    0,
                );
                self.cmd(
                    0x2B,
                    &[
                        (YSHIFT_MIDAS >> 8) as u8,
                        (YSHIFT_MIDAS & 0xFF) as u8,
                        (y_end >> 8) as u8,
                        (y_end & 0xFF) as u8,
                    ],
                    0,
                );
                // Ensure awake and on
                self.cmd(0x11, &[0x00], 120);
                self.cmd(0x29, &[0x00], 120);
            }
            PanelKind::Santek => {
                let x_end = (LCD_W_SANTEK as u16) + (RSHIFT_SANTEK as u16) - 1;
                let y_end = (LCD_H_SANTEK as u16) - 1;
                self.cmd(0x10, &[0x00], 120);
                self.cmd(
                    0x2A,
                    &[0x00, RSHIFT_SANTEK, (x_end >> 8) as u8, (x_end & 0xFF) as u8],
                    0,
                );
                self.cmd(
                    0x2B,
                    &[0x00, 0x00, (y_end >> 8) as u8, (y_end & 0xFF) as u8],
                    0,
                );
                self.cmd(0x36, &[0x00], 0);
                self.cmd(0x3A, &[0x55], 0);
                self.cmd(0xB0, &[0x00, 0x08], 0);
                self.cmd(0xB2, &[0x0C, 0x0C, 0x00, 0x33, 0x33], 0);
                self.cmd(0xB7, &[0x72], 0);
                self.cmd(0xBB, &[0x3B], 0);
                self.cmd(0xC0, &[0x2C], 0);
                self.cmd(0xC2, &[0x01], 0);
                self.cmd(0xC3, &[0x14], 0);
                self.cmd(0xC4, &[0x20], 0);
                self.cmd(0xC6, &[0x0F], 0);
                self.cmd(0xD0, &[0xA4, 0xA1], 0);
                self.cmd(
                    0xE0,
                    &[
                        0xD0, 0x10, 0x16, 0x0A, 0x0A, 0x26, 0x3C, 0x53, 0x53, 0x18, 0x15, 0x12,
                        0x36, 0x3C,
                    ],
                    0,
                );
                self.cmd(
                    0xE1,
                    &[
                        0xD0, 0x11, 0x19, 0x0A, 0x09, 0x25, 0x3D, 0x35, 0x54, 0x17, 0x15, 0x12,
                        0x36, 0x3C,
                    ],
                    0,
                );
                self.cmd(0xE9, &[0x05, 0x05, 0x01], 0);
                self.cmd(0x21, &[0x00], 0);
                self.cmd(0x11, &[0x00], 120);
                self.cmd(0x29, &[0x00], 120);
            }
        }
    }

    pub fn clear(&mut self) {
        self.frame_synced = false;
        self.tx_scratch.fill(0);
        self.spi_write(true, &[0x2C]);
        let mut offset = 0;
        let len = self.tx_scratch.len();
        self.dnc.set(true);
        while offset < len {
            let end = (offset + self.max_transfer).min(len);
            let _ = self.spi.write(&self.tx_scratch[offset..end]);
            offset = end;
        }
    }

    /// Push a full RGB565 frame (native panel dimensions). Zero heap allocations.
    pub fn draw_rgb565(&mut self, pixels: &[u16]) {
        let expected = self.kind.width() * self.kind.height();
        let n = pixels.len().min(expected);
        let mut changed = false;
        match self.kind {
            PanelKind::Midas => {
                // Midas panel expects big-endian RGB565 bytes
                for i in 0..n {
                    let b = pixels[i].to_be_bytes();
                    changed |= self.tx_scratch[i * 2] != b[0] || self.tx_scratch[i * 2 + 1] != b[1];
                    self.tx_scratch[i * 2] = b[0];
                    self.tx_scratch[i * 2 + 1] = b[1];
                }
            }
            PanelKind::Santek => {
                for i in 0..n {
                    let b = pixels[i].to_le_bytes();
                    changed |= self.tx_scratch[i * 2] != b[0] || self.tx_scratch[i * 2 + 1] != b[1];
                    self.tx_scratch[i * 2] = b[0];
                    self.tx_scratch[i * 2 + 1] = b[1];
                }
            }
        }
        // Skip the (slow, blocking) SPI write when the frame is byte-identical to what the panel
        // already shows; still refresh once in a while in case the panel lost its contents.
        if !changed && self.frame_synced && self.skipped_frames < LCD_MAX_SKIPPED_FRAMES {
            self.skipped_frames += 1;
            return;
        }
        self.skipped_frames = 0;
        self.frame_synced = n == expected;
        self.spi_write(true, &[0x2C]);
        self.dnc.set(true);
        let len = n * 2;
        let mut offset = 0;
        while offset < len {
            let end = (offset + self.max_transfer).min(len);
            let _ = self.spi.write(&self.tx_scratch[offset..end]);
            offset = end;
        }
    }

    pub fn set_brightness(&self, level: u8) {
        set_backlight(level);
    }

    pub fn shutdown(&mut self) {
        self.clear();
        self.cmd(0x10, &[0x00], 5);
    }
}
