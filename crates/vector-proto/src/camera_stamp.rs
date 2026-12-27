//! Optional JPEG APP15 metadata. Existing receivers skip the application
//! segment. The camera service's native timestamp has unspecified units, so
//! also record the body clock at buffer acquisition, before debayer/encode.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct CameraStamp {
    pub frame_id: u32,
    pub sensor_timestamp: u64,
    pub acquired_ms: u64,
}

impl CameraStamp {
    pub fn encode(self) -> [u8; 24] {
        let mut data = [0; 24];
        data[..4].copy_from_slice(b"VC01");
        data[4..8].copy_from_slice(&self.frame_id.to_le_bytes());
        data[8..16].copy_from_slice(&self.sensor_timestamp.to_le_bytes());
        data[16..].copy_from_slice(&self.acquired_ms.to_le_bytes());
        data
    }

    pub fn from_jpeg(jpeg: &[u8]) -> Option<Self> {
        let mut rest = jpeg.strip_prefix(&[0xff, 0xd8])?;
        // Walk header segments only. Never interpret compressed image bytes.
        while rest.len() >= 4 && rest[0] == 0xff && rest[1] != 0xda {
            let len = u16::from_be_bytes([rest[2], rest[3]]) as usize;
            let data = rest.get(4..2 + len)?;
            if rest[1] == 0xef && data.len() == 24 && data.starts_with(b"VC01") {
                return Some(Self {
                    frame_id: u32::from_le_bytes(data[4..8].try_into().ok()?),
                    sensor_timestamp: u64::from_le_bytes(data[8..16].try_into().ok()?),
                    acquired_ms: u64::from_le_bytes(data[16..].try_into().ok()?),
                });
            }
            rest = &rest[2 + len..];
        }
        None
    }
}

#[test]
fn read_stamp_after_jfif_and_reject_incomplete_or_legacy_jpegs() {
    let stamp = CameraStamp {
        frame_id: 7,
        sensor_timestamp: 123456,
        acquired_ms: 900,
    };
    let mut jpg = vec![255, 216, 255, 224, 0, 4, 0, 0, 255, 239, 0, 26];
    jpg.extend(stamp.encode());
    for len in 0..jpg.len() {
        assert_eq!(CameraStamp::from_jpeg(&jpg[..len]), None);
    }
    assert_eq!(CameraStamp::from_jpeg(&jpg), Some(stamp));
    jpg[9] = 0xda;
    assert_eq!(CameraStamp::from_jpeg(&jpg), None);
}
