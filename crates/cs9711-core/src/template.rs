//! Multi-sample fingerprint template storage with CRC32 integrity protection.

use crate::protocol::{Error, Result, IMAGE_HEIGHT, IMAGE_WIDTH};
use crate::sigfm::{match_score, Keypoint, SigfmInfo, DEFAULT_MATCH_THRESHOLD};

const MAGIC: &[u8; 8] = b"CS97TPL1";
const VERSION: u8 = 1;
const DESC_LEN: usize = 128;

/// Verification outcome across all enrolled samples in a [`FingerprintTemplate`].
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct MatchResult {
    pub matched: bool,
    pub best_score: u32,
    pub matched_sample: Option<usize>,
    pub scores: Vec<u32>,
}

/// Multi-stage enrolled fingerprint template (up to e.g. 15 press captures).
#[derive(Debug, Clone, PartialEq)]
pub struct FingerprintTemplate {
    pub width: u16,
    pub height: u16,
    pub samples: Vec<SigfmInfo>,
}

impl Default for FingerprintTemplate {
    fn default() -> Self {
        Self::new(IMAGE_WIDTH as u16, IMAGE_HEIGHT as u16)
    }
}

impl FingerprintTemplate {
    pub fn new(width: u16, height: u16) -> Self {
        Self {
            width,
            height,
            samples: Vec::new(),
        }
    }

    pub fn add_sample(&mut self, info: SigfmInfo) {
        self.samples.push(info);
    }

    pub fn sample_count(&self) -> usize {
        self.samples.len()
    }

    pub fn verify(&self, probe: &SigfmInfo, threshold: u32) -> MatchResult {
        let mut best_score = 0u32;
        let mut matched_sample = None;
        let mut scores = Vec::with_capacity(self.samples.len());

        for (idx, sample) in self.samples.iter().enumerate() {
            let s = match_score(probe, sample);
            scores.push(s);
            if s > best_score {
                best_score = s;
                matched_sample = Some(idx);
            }
        }

        MatchResult {
            matched: best_score >= threshold,
            best_score,
            matched_sample: if best_score >= threshold {
                matched_sample
            } else {
                None
            },
            scores,
        }
    }

    pub fn verify_default(&self, probe: &SigfmInfo) -> MatchResult {
        self.verify(probe, DEFAULT_MATCH_THRESHOLD)
    }

    /// Serialize template into a compact binary format protected by IEEE CRC32.
    pub fn serialize(&self) -> Vec<u8> {
        let mut body = Vec::with_capacity(16 + self.samples.len() * 1024);
        body.push(VERSION);
        body.extend_from_slice(&self.width.to_le_bytes());
        body.extend_from_slice(&self.height.to_le_bytes());
        body.extend_from_slice(&(self.samples.len() as u16).to_le_bytes());

        for sample in &self.samples {
            body.extend_from_slice(&sample.width.to_le_bytes());
            body.extend_from_slice(&sample.height.to_le_bytes());
            body.extend_from_slice(&(sample.keypoints.len() as u16).to_le_bytes());
            for kp in &sample.keypoints {
                body.extend_from_slice(&kp.x.to_le_bytes());
                body.extend_from_slice(&kp.y.to_le_bytes());
                body.extend_from_slice(&kp.scale.to_le_bytes());
                body.extend_from_slice(&kp.angle.to_le_bytes());
                body.extend_from_slice(&kp.response.to_le_bytes());
                body.extend_from_slice(&kp.descriptor);
            }
        }

        let checksum = crc32_ieee(&body);
        let mut out = Vec::with_capacity(MAGIC.len() + 4 + body.len());
        out.extend_from_slice(MAGIC);
        out.extend_from_slice(&checksum.to_le_bytes());
        out.extend_from_slice(&body);
        out
    }

    /// Deserialize and validate a binary template produced by [`Self::serialize`].
    pub fn deserialize(bytes: &[u8]) -> Result<Self> {
        if bytes.len() < MAGIC.len() + 4 + 7 {
            return Err(Error::CorruptTemplate("buffer too short".into()));
        }
        if &bytes[..MAGIC.len()] != MAGIC {
            return Err(Error::CorruptTemplate("invalid magic header".into()));
        }
        let expected_crc = u32::from_le_bytes([bytes[8], bytes[9], bytes[10], bytes[11]]);
        let body = &bytes[12..];
        let actual_crc = crc32_ieee(body);
        if actual_crc != expected_crc {
            return Err(Error::CorruptTemplate(format!(
                "CRC32 mismatch: expected {expected_crc:#010x}, got {actual_crc:#010x}"
            )));
        }

        let mut c = Cursor::new(body);
        let version = c.read_u8()?;
        if version != VERSION {
            return Err(Error::CorruptTemplate(format!(
                "unsupported template version {version}"
            )));
        }
        let width = c.read_u16()?;
        let height = c.read_u16()?;
        let sample_count = c.read_u16()? as usize;

        let mut samples = Vec::with_capacity(sample_count);
        for _ in 0..sample_count {
            let sw = c.read_u16()?;
            let sh = c.read_u16()?;
            let kp_count = c.read_u16()? as usize;
            let mut keypoints = Vec::with_capacity(kp_count);
            for _ in 0..kp_count {
                let x = c.read_f32()?;
                let y = c.read_f32()?;
                let scale = c.read_f32()?;
                let angle = c.read_f32()?;
                let response = c.read_f32()?;
                let desc_slice = c.read_bytes(DESC_LEN)?;
                let mut descriptor = [0u8; DESC_LEN];
                descriptor.copy_from_slice(desc_slice);
                keypoints.push(Keypoint {
                    x,
                    y,
                    scale,
                    angle,
                    response,
                    descriptor,
                });
            }
            samples.push(SigfmInfo {
                width: sw,
                height: sh,
                keypoints,
            });
        }

        if !c.is_empty() {
            return Err(Error::CorruptTemplate("unexpected trailing bytes".into()));
        }

        Ok(Self {
            width,
            height,
            samples,
        })
    }
}

struct Cursor<'a> {
    data: &'a [u8],
    pos: usize,
}

impl<'a> Cursor<'a> {
    fn new(data: &'a [u8]) -> Self {
        Self { data, pos: 0 }
    }

    fn is_empty(&self) -> bool {
        self.pos >= self.data.len()
    }

    fn read_bytes(&mut self, len: usize) -> Result<&'a [u8]> {
        let end = self
            .pos
            .checked_add(len)
            .ok_or_else(|| Error::CorruptTemplate("offset overflow".into()))?;
        if end > self.data.len() {
            return Err(Error::CorruptTemplate("unexpected EOF".into()));
        }
        let s = &self.data[self.pos..end];
        self.pos = end;
        Ok(s)
    }

    fn read_u8(&mut self) -> Result<u8> {
        Ok(self.read_bytes(1)?[0])
    }

    fn read_u16(&mut self) -> Result<u16> {
        let b = self.read_bytes(2)?;
        Ok(u16::from_le_bytes([b[0], b[1]]))
    }

    fn read_f32(&mut self) -> Result<f32> {
        let b = self.read_bytes(4)?;
        Ok(f32::from_le_bytes([b[0], b[1], b[2], b[3]]))
    }
}

/// Standard IEEE 802.3 CRC32 (polynomial `0xEDB88320`).
pub fn crc32_ieee(data: &[u8]) -> u32 {
    let mut crc = 0xFFFF_FFFFu32;
    for &byte in data {
        crc ^= byte as u32;
        for _ in 0..8 {
            let mask = (crc & 1).wrapping_neg();
            crc = (crc >> 1) ^ (0xEDB8_8320 & mask);
        }
    }
    !crc
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn crc32_matches_standard_vector() {
        assert_eq!(crc32_ieee(b"123456789"), 0xCBF4_3926);
    }

    #[test]
    fn template_serialize_deserialize_roundtrip() {
        let mut tpl = FingerprintTemplate::default();
        tpl.add_sample(SigfmInfo {
            width: 68,
            height: 118,
            keypoints: vec![Keypoint {
                x: 12.5,
                y: 44.25,
                scale: 2.0,
                angle: 1.5,
                response: 0.08,
                descriptor: [7u8; DESC_LEN],
            }],
        });

        let raw = tpl.serialize();
        let restored = FingerprintTemplate::deserialize(&raw).unwrap();
        assert_eq!(restored, tpl);
    }

    #[test]
    fn template_rejects_bitflip_and_bad_magic() {
        let mut tpl = FingerprintTemplate::default();
        tpl.add_sample(SigfmInfo {
            width: 68,
            height: 118,
            keypoints: Vec::new(),
        });
        let mut raw = tpl.serialize();
        assert!(FingerprintTemplate::deserialize(&raw).is_ok());

        let last = raw.len() - 1;
        raw[last] ^= 0x01;
        assert!(matches!(
            FingerprintTemplate::deserialize(&raw),
            Err(Error::CorruptTemplate(_))
        ));

        let mut bad_magic = tpl.serialize();
        bad_magic[0] = b'X';
        assert!(matches!(
            FingerprintTemplate::deserialize(&bad_magic),
            Err(Error::CorruptTemplate(_))
        ));
    }
}
