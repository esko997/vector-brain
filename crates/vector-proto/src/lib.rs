use serde::{Deserialize, Serialize};

/// Binary WebSocket framing tags (1-byte prefix).
pub mod frame_tag {
    /// Body -> Brain: UTF-8 JSON `BodyEvent`
    pub const BODY_EVENT_JSON: u8 = 0x01;
    /// Body -> Brain: 16 kHz mono signed 16-bit LE beamformed mic PCM
    pub const MIC_PCM_16K: u8 = 0x02;
    /// Body -> Brain: JPEG camera frame
    pub const CAMERA_JPEG: u8 = 0x03;
    /// Brain -> Body: UTF-8 JSON `BodyCommand`
    pub const BODY_CMD_JSON: u8 = 0x10;
    /// Brain -> Body: 32 kHz mono signed 16-bit LE TTS audio chunk
    pub const SPEAKER_PCM_32K: u8 = 0x11;
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize, Default)]
#[serde(rename_all = "snake_case")]
pub enum Emotion {
    #[default]
    Neutral,
    Happy,
    Curious,
    Listening,
    Thinking,
    Speaking,
    Sleepy,
    Startled,
    Alert,
    Docking,
    Charging,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum ChirpPreset {
    Hello,
    Happy,
    Curious,
    Listening,
    Thinking,
    Startled,
    Sleepy,
    Alert,
    Dock,
    Ack,
    Error,
}

#[derive(Debug, Clone, Serialize, Deserialize, Default)]
pub struct FaceState {
    pub emotion: Emotion,
    /// Horizontal gaze in [-1.0, 1.0]
    pub gaze_x: f32,
    /// Vertical gaze in [-1.0, 1.0]
    pub gaze_y: f32,
    /// Optional accent RGB override [r, g, b]
    pub accent_rgb: Option<[u8; 3]>,
    /// Optional short status/caption line drawn at bottom of LCD
    pub overlay_text: Option<String>,
    /// Backlight brightness 0..=20
    pub brightness: Option<u8>,
}

#[derive(Debug, Clone, Copy, Serialize, Deserialize, Default)]
pub struct MotorEncoder {
    pub pos: i32,
    pub delta: i32,
    pub timestamp: u32,
}

#[derive(Debug, Clone, Copy, Serialize, Deserialize, Default)]
pub struct ImuSample {
    /// Gyroscope deg/s (x, y, z)
    pub gyro_dps: [f32; 3],
    /// Accelerometer g (x, y, z)
    pub accel_g: [f32; 3],
}

#[derive(Debug, Clone, Copy, Serialize, Deserialize, Default)]
pub struct ProxSample {
    pub raw_range_mm: u16,
    pub sigma_mm: u8,
    pub signal_rate_mcps: u16,
    pub ambient: u16,
    pub spad_count: u16,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize, Default)]
#[serde(rename_all = "snake_case")]
pub enum SafetyTrip {
    #[default]
    None,
    Cliff,
    PickedUp,
    Stall,
    LowBattery,
    LinkTimeout,
    Thermal,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize, Default)]
#[serde(rename_all = "snake_case")]
pub enum FlashlightMode {
    #[default]
    Off,
    /// Bright pure-white LCD background (20/20 backlight) with dark expressive pupils
    Visor,
    /// 100% solid white LCD (20/20 backlight) + bright white backpack LEDs for max floodlight
    FullWhite,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum CliffCalibStage {
    /// Vector held in mid-air (open drop-off baseline)
    Air,
    /// Vector placed on darkest floor/rug surface
    DarkFloor,
}

#[derive(Debug, Clone, Serialize, Deserialize, Default)]
pub struct TelemetryFrame {
    pub seq: u32,
    pub timestamp_ms: u64,
    /// [left_wheel, right_wheel, lift, head]
    pub encoders: [MotorEncoder; 4],
    /// 4 IR cliff sensors [FL, FR, BL, BR]
    pub cliffs: [u16; 4],
    pub battery_volts: f32,
    pub charger_volts: f32,
    pub on_charger: bool,
    /// Raw Spine `battery_flags` bitmask (e.g. syscon battery-disconnected float after full charge)
    #[serde(default)]
    pub battery_flags: u16,
    pub body_temp_c: i16,
    pub touch_raw: u16,
    pub touched: bool,
    pub button_pressed: bool,
    pub prox: ProxSample,
    pub imu: ImuSample,
    pub safety_trip: SafetyTrip,
    pub emotion: Emotion,
    /// Latest mean camera luminance [0..255] before digital boost (for auto-flashlight & dark-room mode)
    #[serde(default)]
    pub cam_luma: f32,
    #[serde(default)]
    pub flashlight: FlashlightMode,
    /// Bitmask of currently tripped cliffs: bit0=FL, bit1=FR, bit2=BL, bit3=BR
    #[serde(default)]
    pub cliff_mask: u8,
    /// Bitmask of sensors in the uncertain gray zone [thresh..thresh+38] for single-sensor creep-and-verify
    #[serde(default)]
    pub cliff_gray_mask: u8,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(tag = "type", rename_all = "snake_case")]
pub enum BodyEvent {
    Hello {
        esn: String,
        hw_version: u32,
        lcd_width: u16,
        lcd_height: u16,
        os_version: String,
    },
    Telemetry(TelemetryFrame),
    TouchTap {
        timestamp_ms: u64,
    },
    ButtonPress {
        timestamp_ms: u64,
        long_press: bool,
    },
    CliffCalibrated {
        thresholds: [u16; 4],
        baseline: [u16; 4],
        #[serde(default)]
        air_baseline: [u16; 4],
        #[serde(default)]
        stage: Option<CliffCalibStage>,
    },
    SafetyEvent {
        trip: SafetyTrip,
        detail: String,
    },
}

#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(tag = "type", rename_all = "snake_case")]
pub enum BodyCommand {
    /// Direct normalized motor command: wheels [-1.0..1.0], lift [-1.0..1.0], head [-1.0..1.0], ttl_ms auto-stops
    SetMotors {
        left: f32,
        right: f32,
        lift: f32,
        head: f32,
        ttl_ms: u32,
    },
    /// Backpack RGB LEDs [front, middle, back] as [r, g, b]
    SetLeds {
        front: [u8; 3],
        middle: [u8; 3],
        back: [u8; 3],
    },
    SetFace(FaceState),
    PlayChirp {
        preset: ChirpPreset,
    },
    /// Cancel any queued/playing TTS audio
    ClearAudio,
    /// Calibrate cliff thresholds from current dark floor readings (legacy single-step)
    CalibrateCliffs,
    /// Guided two-point cliff calibration: sample mid-air open drop-off or darkest floor/rug
    CalibrateCliffsStage {
        stage: CliffCalibStage,
    },
    /// Configure local safety thresholds / quiet hours
    SetSafetyConfig {
        cliff_thresholds: Option<[u16; 4]>,
        quiet_mode: Option<bool>,
        low_battery_volts: Option<f32>,
    },
    /// Enable/disable camera streaming and target FPS
    SetCamera {
        enabled: bool,
        fps: u8,
    },
    /// Control LCD/LED low-light flashlight mode
    SetFlashlight {
        mode: FlashlightMode,
    },
    EmergencyStop,
}
