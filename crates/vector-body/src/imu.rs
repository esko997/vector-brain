use anyhow::{bail, Context, Result};
use std::fs::{File, OpenOptions};
use std::os::unix::io::AsRawFd;
use std::thread;
use std::time::Duration;
use vector_proto::ImuSample;

const BMI160_SPI_READ_BIT: u8 = 0x80;
const BMI160_RA_CHIP_ID: u8 = 0x00;
const BMI160_RA_PMU_STATUS: u8 = 0x03;
const BMI160_RA_GYRO_X_L: u8 = 0x0C;
const BMI160_RA_ACCEL_X_L: u8 = 0x12;
const BMI160_RA_ACCEL_RANGE: u8 = 0x41;
const BMI160_RA_GYRO_RANGE: u8 = 0x43;
const BMI160_RA_CMD: u8 = 0x7E;
const BMI160_CMD_SOFT_RESET: u8 = 0xB6;
const BMI160_CMD_ACC_NORMAL: u8 = 0x11;
const BMI160_CMD_GYR_NORMAL: u8 = 0x15;
const BMI160_ACCEL_RANGE_2G: u8 = 0x03;
const BMI160_GYRO_RANGE_500: u8 = 0x02;

const SPI_IOC_WR_MODE: libc::c_ulong = 0x4001_6b01;
const SPI_IOC_WR_BITS_PER_WORD: libc::c_ulong = 0x4001_6b03;
const SPI_IOC_WR_MAX_SPEED_HZ: libc::c_ulong = 0x4004_6b04;
// _IOW('k', 0, struct spi_ioc_transfer[N]) where sizeof(spi_ioc_transfer) == 32
const SPI_IOC_MESSAGE_1: libc::c_ulong = 0x4020_6b00;
const SPI_IOC_MESSAGE_2: libc::c_ulong = 0x4040_6b00;

#[repr(C)]
#[derive(Default, Clone, Copy)]
struct SpiIocTransfer {
    tx_buf: u64,
    rx_buf: u64,
    len: u32,
    speed_hz: u32,
    delay_usecs: u16,
    bits_per_word: u8,
    cs_change: u8,
    tx_nbits: u8,
    rx_nbits: u8,
    pad: u16,
}

const _: () = assert!(std::mem::size_of::<SpiIocTransfer>() == 32);

pub struct Bmi160Imu {
    file: File,
    pub chip_id: u8,
    pub gyro_bias_dps: [f32; 3],
}

impl Bmi160Imu {
    pub fn open() -> Result<Self> {
        let file = OpenOptions::new()
            .read(true)
            .write(true)
            .open("/dev/spidev0.0")
            .context("open /dev/spidev0.0")?;
        let fd = file.as_raw_fd();

        let mode: u8 = 0;
        let bits: u8 = 8;
        let speed: u32 = 15_000_000;
        unsafe {
            if libc::ioctl(fd, SPI_IOC_WR_MODE as _, &mode) < 0 {
                bail!("IMU SPI_IOC_WR_MODE failed");
            }
            if libc::ioctl(fd, SPI_IOC_WR_BITS_PER_WORD as _, &bits) < 0 {
                bail!("IMU SPI_IOC_WR_BITS_PER_WORD failed");
            }
            if libc::ioctl(fd, SPI_IOC_WR_MAX_SPEED_HZ as _, &speed) < 0 {
                bail!("IMU SPI_IOC_WR_MAX_SPEED_HZ failed");
            }
        }

        let mut imu = Self {
            file,
            chip_id: 0,
            gyro_bias_dps: [0.0; 3],
        };
        imu.init_chip()?;
        Ok(imu)
    }

    fn spi_read(&self, reg: u8, out: &mut [u8]) -> Result<()> {
        let tx = [reg | BMI160_SPI_READ_BIT];
        let xfer = [
            SpiIocTransfer {
                tx_buf: tx.as_ptr() as u64,
                len: 1,
                ..Default::default()
            },
            SpiIocTransfer {
                rx_buf: out.as_mut_ptr() as u64,
                len: out.len() as u32,
                ..Default::default()
            },
        ];
        let rc = unsafe { libc::ioctl(self.file.as_raw_fd(), SPI_IOC_MESSAGE_2 as _, xfer.as_ptr()) };
        if rc < 0 {
            bail!("BMI160 spi_read failed");
        }
        Ok(())
    }

    fn spi_write(&self, reg: u8, val: u8) -> Result<()> {
        let tx = [reg & 0x7F, val];
        let xfer = SpiIocTransfer {
            tx_buf: tx.as_ptr() as u64,
            len: 2,
            ..Default::default()
        };
        let rc = unsafe { libc::ioctl(self.file.as_raw_fd(), SPI_IOC_MESSAGE_1 as _, &xfer) };
        if rc < 0 {
            bail!("BMI160 spi_write failed");
        }
        Ok(())
    }

    fn reg_read(&self, reg: u8) -> u8 {
        let mut b = [0u8; 1];
        let _ = self.spi_read(reg, &mut b);
        b[0]
    }

    fn init_chip(&mut self) -> Result<()> {
        self.spi_write(BMI160_RA_CMD, BMI160_CMD_SOFT_RESET)?;
        thread::sleep(Duration::from_millis(5));
        // Dummy read 0x7F switches BMI160 into SPI comms mode
        let _ = self.reg_read(0x7F);
        thread::sleep(Duration::from_millis(2));

        self.spi_write(BMI160_RA_CMD, BMI160_CMD_ACC_NORMAL)?;
        for _ in 0..40 {
            thread::sleep(Duration::from_millis(2));
            let pmu = self.reg_read(BMI160_RA_PMU_STATUS);
            if ((pmu >> 4) & 0x03) == 1 {
                break;
            }
        }

        self.spi_write(BMI160_RA_CMD, BMI160_CMD_GYR_NORMAL)?;
        for _ in 0..60 {
            thread::sleep(Duration::from_millis(2));
            let pmu = self.reg_read(BMI160_RA_PMU_STATUS);
            if ((pmu >> 2) & 0x03) == 1 {
                break;
            }
        }

        // ±500 deg/s gyro, ±2g accel
        self.spi_write(BMI160_RA_GYRO_RANGE, BMI160_GYRO_RANGE_500)?;
        self.spi_write(BMI160_RA_ACCEL_RANGE, BMI160_ACCEL_RANGE_2G)?;
        thread::sleep(Duration::from_millis(10));

        self.chip_id = self.reg_read(BMI160_RA_CHIP_ID);
        Ok(())
    }

    pub fn read_sample(&self) -> Result<ImuSample> {
        let mut buf = [0u8; 12];
        // Burst read 0x0C..0x17: 6 bytes gyro + 6 bytes accel in a single SPI transaction
        self.spi_read(BMI160_RA_GYRO_X_L, &mut buf)?;

        let gx = i16::from_le_bytes([buf[0], buf[1]]) as f32 * (500.0 / 32768.0);
        let gy = i16::from_le_bytes([buf[2], buf[3]]) as f32 * (500.0 / 32768.0);
        let gz = i16::from_le_bytes([buf[4], buf[5]]) as f32 * (500.0 / 32768.0);

        let ax = i16::from_le_bytes([buf[6], buf[7]]) as f32 * (2.0 / 32768.0);
        let ay = i16::from_le_bytes([buf[8], buf[9]]) as f32 * (2.0 / 32768.0);
        let az = i16::from_le_bytes([buf[10], buf[11]]) as f32 * (2.0 / 32768.0);

        Ok(ImuSample {
            gyro_dps: [
                gx - self.gyro_bias_dps[0],
                gy - self.gyro_bias_dps[1],
                gz - self.gyro_bias_dps[2],
            ],
            accel_g: [ax, ay, az],
        })
    }

    /// Quick stationary bias calibration (~100 ms).
    pub fn calibrate_gyro_bias(&mut self) {
        let mut sum = [0.0f32; 3];
        let mut n = 0;
        for _ in 0..20 {
            if let Ok(s) = self.read_sample() {
                for i in 0..3 {
                    sum[i] += s.gyro_dps[i] + self.gyro_bias_dps[i];
                }
                n += 1;
            }
            thread::sleep(Duration::from_millis(5));
        }
        if n > 0 {
            for i in 0..3 {
                self.gyro_bias_dps[i] = sum[i] / (n as f32);
            }
        }
    }
}
