//! Chipsailing CS9711 USB wire protocol and device state machine.
//!
//! Hardware IDs:
//! - `2541:0236` (generic USB dongles, "CS9711Fingprint")
//! - `2541:9711` (embedded variants such as GPD Win Max 2)
//!
//! Transport:
//! - Interface 0, Vendor Specific (255/17/34)
//! - Bulk OUT endpoint `0x01` (8-byte framed commands)
//! - Bulk IN  endpoint `0x81` (8-byte status reply or 8000 + 24 byte raw frame)

use std::fmt;
use std::time::Duration;

use crate::image::GrayImage;

pub const VID_CHIPSAILING: u16 = 0x2541;
pub const PID_CS9711: u16 = 0x0236;
pub const PID_CS9711_ALT: u16 = 0x9711;

pub const SUPPORTED_IDS: &[(u16, u16)] = &[
    (VID_CHIPSAILING, PID_CS9711),
    (VID_CHIPSAILING, PID_CS9711_ALT),
];

pub const INTERFACE_NUM: u8 = 0;
pub const EP_OUT: u8 = 0x01;
pub const EP_IN: u8 = 0x81;

pub const CMD_LEN: usize = 8;
pub const RECV_LEN_1: usize = 8000;
pub const RECV_LEN_2: usize = 24;
pub const FRAME_SIZE: usize = RECV_LEN_1 + RECV_LEN_2; // 8024

pub const IMAGE_WIDTH: usize = 68;
pub const IMAGE_HEIGHT: usize = 118;
pub const SENSOR_WIDTH: usize = 34;
pub const SENSOR_HEIGHT: usize = 236;

pub const DEFAULT_WAIT_TIMEOUT_MS: u32 = 300;
pub const DEFAULT_RESET_SLEEP_MS: u64 = 250;

pub const EXPECTED_INIT_RESPONSE: [u8; CMD_LEN] =
    [0xEA, 0x01, 0x62, 0xA0, 0x00, 0x00, 0xC3, 0xEA];

/// Protocol error type shared across transport, image, template, and matcher modules.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum Error {
    DeviceNotFound,
    PermissionDenied,
    Timeout,
    Cancelled,
    Protocol(String),
    InvalidFrameSize { expected: usize, actual: usize },
    Io(String),
    NoFeatures,
    CorruptTemplate(String),
}

impl fmt::Display for Error {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Error::DeviceNotFound => write!(f, "CS9711 fingerprint device not found (2541:0236 / 2541:9711)"),
            Error::PermissionDenied => write!(
                f,
                "permission denied opening USB device (install udev rule or run with appropriate privileges)"
            ),
            Error::Timeout => write!(f, "USB transfer timed out"),
            Error::Cancelled => write!(f, "operation cancelled"),
            Error::Protocol(msg) => write!(f, "protocol error: {msg}"),
            Error::InvalidFrameSize { expected, actual } => {
                write!(f, "invalid USB payload size: expected {expected} bytes, got {actual}")
            }
            Error::Io(msg) => write!(f, "I/O error: {msg}"),
            Error::NoFeatures => write!(f, "no usable fingerprint features detected"),
            Error::CorruptTemplate(msg) => write!(f, "corrupt fingerprint template: {msg}"),
        }
    }
}

impl std::error::Error for Error {}

pub type Result<T> = std::result::Result<T, Error>;

/// CS9711 command opcodes sent over bulk OUT endpoint `0x01`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum Command {
    Init = 0x01,
    Reset = 0x02,
    Scan = 0x04,
}

impl Command {
    /// Encode a command into the 8-byte wire frame: `[0xEA, op, 0, 0, 0, 0, op, 0xEA]`.
    pub const fn encode(self) -> [u8; CMD_LEN] {
        let op = self as u8;
        [0xEA, op, 0x00, 0x00, 0x00, 0x00, op, 0xEA]
    }
}

/// Result returned by [`Cs9711Device::init`].
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct InitReport {
    pub raw_response: [u8; CMD_LEN],
    pub matched_expected: bool,
    pub used_recovery: bool,
}

/// Raw 8024-byte interleaved frame captured from the CS9711 sensor.
#[derive(Debug, Clone)]
pub struct RawFrame {
    pub data: Box<[u8; FRAME_SIZE]>,
}

impl RawFrame {
    pub fn new(data: [u8; FRAME_SIZE]) -> Self {
        Self {
            data: Box::new(data),
        }
    }

    pub fn from_slices(block1: &[u8], block2: &[u8]) -> Result<Self> {
        if block1.len() != RECV_LEN_1 {
            return Err(Error::InvalidFrameSize {
                expected: RECV_LEN_1,
                actual: block1.len(),
            });
        }
        if block2.len() != RECV_LEN_2 {
            return Err(Error::InvalidFrameSize {
                expected: RECV_LEN_2,
                actual: block2.len(),
            });
        }
        let mut buf = Box::new([0u8; FRAME_SIZE]);
        buf[..RECV_LEN_1].copy_from_slice(block1);
        buf[RECV_LEN_1..].copy_from_slice(block2);
        Ok(Self { data: buf })
    }

    pub fn as_bytes(&self) -> &[u8; FRAME_SIZE] {
        &self.data
    }

    /// Deinterleave the `34x236` sensor layout into a `68x118` grayscale image.
    pub fn deinterleave(&self) -> GrayImage {
        deinterleave(&self.data)
    }
}

/// Deinterleave a raw CS9711 frame (`34x236`) into a `68x118` row-major grayscale image.
///
/// Even rows of the raw sensor feed even columns (`dx = 2*x`), and odd rows feed
/// odd columns (`dx = 2*x + 1`), producing `dy = y / 2`.
pub fn deinterleave(raw: &[u8; FRAME_SIZE]) -> GrayImage {
    debug_assert_eq!(SENSOR_WIDTH * SENSOR_HEIGHT, FRAME_SIZE);
    debug_assert_eq!(IMAGE_WIDTH * IMAGE_HEIGHT, FRAME_SIZE);

    let mut pixels = vec![0u8; FRAME_SIZE];
    for y in 0..SENSOR_HEIGHT {
        let dy = y / 2;
        let parity = y % 2;
        let src_row = y * SENSOR_WIDTH;
        let dst_row = dy * IMAGE_WIDTH;
        for x in 0..SENSOR_WIDTH {
            let dx = x * 2 + parity;
            pixels[dst_row + dx] = raw[src_row + x];
        }
    }

    GrayImage {
        width: IMAGE_WIDTH,
        height: IMAGE_HEIGHT,
        pixels,
    }
}

/// Abstract USB bulk transport so protocol logic is 100% testable without hardware.
pub trait UsbTransport {
    fn bulk_write(&mut self, endpoint: u8, data: &[u8], timeout_ms: u32) -> Result<usize>;
    fn bulk_read(&mut self, endpoint: u8, buf: &mut [u8], timeout_ms: u32) -> Result<usize>;

    /// Queue the first bulk IN read (8000 bytes) and send the `SCAN` command.
    ///
    /// Hardware backends should override this to submit the IN transfer asynchronously
    /// before sending `cmd` so no bytes are dropped when the sensor responds immediately.
    fn scan_and_read_first_block(
        &mut self,
        cmd: &[u8; CMD_LEN],
        buf: &mut [u8],
        timeout_ms: u32,
    ) -> Result<usize> {
        self.bulk_write(EP_OUT, cmd, DEFAULT_WAIT_TIMEOUT_MS)?;
        self.bulk_read(EP_IN, buf, timeout_ms)
    }

    fn sleep_ms(&self, ms: u64) {
        std::thread::sleep(Duration::from_millis(ms));
    }
}

/// High-level CS9711 device driver generic over [`UsbTransport`].
pub struct Cs9711Device<T: UsbTransport> {
    transport: T,
    initialized: bool,
}

impl<T: UsbTransport> Cs9711Device<T> {
    pub fn new(transport: T) -> Self {
        Self {
            transport,
            initialized: false,
        }
    }

    pub fn is_initialized(&self) -> bool {
        self.initialized
    }

    pub fn transport(&self) -> &T {
        &self.transport
    }

    pub fn transport_mut(&mut self) -> &mut T {
        &mut self.transport
    }

    pub fn into_inner(self) -> T {
        self.transport
    }

    pub fn send_command(&mut self, cmd: Command) -> Result<()> {
        let packet = cmd.encode();
        let written = self
            .transport
            .bulk_write(EP_OUT, &packet, DEFAULT_WAIT_TIMEOUT_MS)?;
        if written != CMD_LEN {
            return Err(Error::Protocol(format!(
                "short command write for {cmd:?}: wrote {written} of {CMD_LEN} bytes"
            )));
        }
        Ok(())
    }

    /// Perform the CS9711 initialization handshake, including the single-retry
    /// reset recovery sequence if the first INIT write times out.
    pub fn init(&mut self) -> Result<InitReport> {
        let mut buf = vec![0u8; RECV_LEN_1];
        let mut used_recovery = false;

        match self.send_command(Command::Init) {
            Ok(()) => {}
            Err(Error::Timeout) => {
                used_recovery = true;
                // Drain stale data from the previous command (may be any length)
                let _ = self
                    .transport
                    .bulk_read(EP_IN, &mut buf, DEFAULT_WAIT_TIMEOUT_MS);
                self.send_command(Command::Reset)?;
                let _ = self
                    .transport
                    .bulk_read(EP_IN, &mut buf, DEFAULT_WAIT_TIMEOUT_MS);
                self.send_command(Command::Init)?;
            }
            Err(e) => return Err(e),
        }

        let n = self
            .transport
            .bulk_read(EP_IN, &mut buf, DEFAULT_WAIT_TIMEOUT_MS)?;
        if n != CMD_LEN {
            return Err(Error::InvalidFrameSize {
                expected: CMD_LEN,
                actual: n,
            });
        }

        let mut raw_response = [0u8; CMD_LEN];
        raw_response.copy_from_slice(&buf[..CMD_LEN]);
        let matched_expected = raw_response == EXPECTED_INIT_RESPONSE;
        self.initialized = true;

        Ok(InitReport {
            raw_response,
            matched_expected,
            used_recovery,
        })
    }

    /// Send a reset command to return the sensor to idle state.
    pub fn reset(&mut self) -> Result<()> {
        self.send_command(Command::Reset)
    }

    /// Capture one raw 8024-byte frame from the sensor.
    ///
    /// `timeout_ms = 0` waits indefinitely until a finger is placed or the
    /// transport cancels the operation.
    pub fn capture_raw(&mut self, timeout_ms: u32) -> Result<RawFrame> {
        if !self.initialized {
            self.init()?;
        }

        self.transport.sleep_ms(DEFAULT_RESET_SLEEP_MS);

        let mut block1 = vec![0u8; RECV_LEN_1];
        let scan_cmd = Command::Scan.encode();
        let n1 = self
            .transport
            .scan_and_read_first_block(&scan_cmd, &mut block1, timeout_ms)?;
        if n1 != RECV_LEN_1 {
            return Err(Error::InvalidFrameSize {
                expected: RECV_LEN_1,
                actual: n1,
            });
        }

        let mut block2 = vec![0u8; RECV_LEN_1];
        let n2 = self
            .transport
            .bulk_read(EP_IN, &mut block2, DEFAULT_WAIT_TIMEOUT_MS)?;
        if n2 != RECV_LEN_2 {
            return Err(Error::InvalidFrameSize {
                expected: RECV_LEN_2,
                actual: n2,
            });
        }

        // Return sensor to ready state after frame download.
        let _ = self.send_command(Command::Reset);

        RawFrame::from_slices(&block1[..n1], &block2[..n2])
    }

    /// Capture one frame and deinterleave it into a `68x118` grayscale image.
    pub fn capture_image(&mut self, timeout_ms: u32) -> Result<GrayImage> {
        let raw = self.capture_raw(timeout_ms)?;
        Ok(raw.deinterleave())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::collections::VecDeque;

    #[derive(Default)]
    struct MockTransport {
        writes: Vec<Vec<u8>>,
        write_results: VecDeque<Result<usize>>,
        reads: VecDeque<Result<Vec<u8>>>,
        scan_used: bool,
    }

    impl UsbTransport for MockTransport {
        fn bulk_write(&mut self, endpoint: u8, data: &[u8], _timeout_ms: u32) -> Result<usize> {
            assert_eq!(endpoint, EP_OUT);
            self.writes.push(data.to_vec());
            if let Some(res) = self.write_results.pop_front() {
                res
            } else {
                Ok(data.len())
            }
        }

        fn bulk_read(&mut self, endpoint: u8, buf: &mut [u8], _timeout_ms: u32) -> Result<usize> {
            assert_eq!(endpoint, EP_IN);
            match self.reads.pop_front() {
                Some(Ok(bytes)) => {
                    assert!(bytes.len() <= buf.len());
                    buf[..bytes.len()].copy_from_slice(&bytes);
                    Ok(bytes.len())
                }
                Some(Err(e)) => Err(e),
                None => Err(Error::Protocol("unexpected mock bulk_read".into())),
            }
        }

        fn scan_and_read_first_block(
            &mut self,
            cmd: &[u8; CMD_LEN],
            buf: &mut [u8],
            timeout_ms: u32,
        ) -> Result<usize> {
            self.scan_used = true;
            self.bulk_write(EP_OUT, cmd, DEFAULT_WAIT_TIMEOUT_MS)?;
            self.bulk_read(EP_IN, buf, timeout_ms)
        }

        fn sleep_ms(&self, _ms: u64) {}
    }

    #[test]
    fn command_encoding_matches_protocol() {
        assert_eq!(
            Command::Init.encode(),
            [0xEA, 0x01, 0x00, 0x00, 0x00, 0x00, 0x01, 0xEA]
        );
        assert_eq!(
            Command::Reset.encode(),
            [0xEA, 0x02, 0x00, 0x00, 0x00, 0x00, 0x02, 0xEA]
        );
        assert_eq!(
            Command::Scan.encode(),
            [0xEA, 0x04, 0x00, 0x00, 0x00, 0x00, 0x04, 0xEA]
        );
    }

    #[test]
    fn init_happy_path() {
        let mut mock = MockTransport::default();
        mock.reads.push_back(Ok(EXPECTED_INIT_RESPONSE.to_vec()));

        let mut dev = Cs9711Device::new(mock);
        let report = dev.init().unwrap();
        assert!(report.matched_expected);
        assert!(!report.used_recovery);
        assert!(dev.is_initialized());
        assert_eq!(dev.transport().writes, vec![Command::Init.encode().to_vec()]);
    }

    #[test]
    fn init_recovers_after_write_timeout() {
        let mut mock = MockTransport::default();
        mock.write_results.push_back(Err(Error::Timeout));
        mock.reads.push_back(Ok(vec![0xAA; 8])); // drained stale
        mock.reads.push_back(Ok(vec![0xBB; 8])); // drained reset reply
        mock.reads.push_back(Ok(EXPECTED_INIT_RESPONSE.to_vec()));

        let mut dev = Cs9711Device::new(mock);
        let report = dev.init().unwrap();
        assert!(report.matched_expected);
        assert!(report.used_recovery);
        assert_eq!(
            dev.transport().writes,
            vec![
                Command::Init.encode().to_vec(),
                Command::Reset.encode().to_vec(),
                Command::Init.encode().to_vec(),
            ]
        );
    }

    #[test]
    fn init_accepts_unknown_8byte_status_with_flag() {
        let mut mock = MockTransport::default();
        let alt_status = [0xEA, 0x01, 0x00, 0x00, 0x00, 0x00, 0x01, 0xEA];
        mock.reads.push_back(Ok(alt_status.to_vec()));

        let mut dev = Cs9711Device::new(mock);
        let report = dev.init().unwrap();
        assert!(!report.matched_expected);
        assert_eq!(report.raw_response, alt_status);
        assert!(dev.is_initialized());
    }

    #[test]
    fn init_rejects_wrong_length() {
        let mut mock = MockTransport::default();
        mock.reads.push_back(Ok(vec![0xEA, 0x01, 0x02]));

        let mut dev = Cs9711Device::new(mock);
        let err = dev.init().unwrap_err();
        assert_eq!(
            err,
            Error::InvalidFrameSize {
                expected: 8,
                actual: 3
            }
        );
        assert!(!dev.is_initialized());
    }

    #[test]
    fn deinterleave_roundtrip_mapping() {
        let mut raw = [0u8; FRAME_SIZE];
        for y in 0..SENSOR_HEIGHT {
            for x in 0..SENSOR_WIDTH {
                let dy = y / 2;
                let dx = x * 2 + (y % 2);
                let val = ((dy.wrapping_mul(7) + dx.wrapping_mul(3)) & 0xFF) as u8;
                raw[y * SENSOR_WIDTH + x] = val;
            }
        }
        let img = deinterleave(&raw);
        assert_eq!(img.width, IMAGE_WIDTH);
        assert_eq!(img.height, IMAGE_HEIGHT);
        for dy in 0..IMAGE_HEIGHT {
            for dx in 0..IMAGE_WIDTH {
                let expected = ((dy.wrapping_mul(7) + dx.wrapping_mul(3)) & 0xFF) as u8;
                assert_eq!(img.pixels[dy * IMAGE_WIDTH + dx], expected, "mismatch at ({dx},{dy})");
            }
        }
    }

    #[test]
    fn capture_image_auto_inits_and_resets() {
        let mut mock = MockTransport::default();
        mock.reads.push_back(Ok(EXPECTED_INIT_RESPONSE.to_vec()));
        mock.reads.push_back(Ok(vec![0x42u8; RECV_LEN_1]));
        mock.reads.push_back(Ok(vec![0x99u8; RECV_LEN_2]));

        let mut dev = Cs9711Device::new(mock);
        let img = dev.capture_image(5000).unwrap();
        assert_eq!(img.width, IMAGE_WIDTH);
        assert_eq!(img.height, IMAGE_HEIGHT);
        assert!(dev.transport().scan_used);
        assert_eq!(
            dev.transport().writes,
            vec![
                Command::Init.encode().to_vec(),
                Command::Scan.encode().to_vec(),
                Command::Reset.encode().to_vec(),
            ]
        );
        // Bottom row ends with tail bytes (0x99)
        assert_eq!(img.pixels[FRAME_SIZE - 1], 0x99);
        // Top row starts with block1 bytes (0x42)
        assert_eq!(img.pixels[0], 0x42);
    }

    #[test]
    fn capture_rejects_bad_tail_size() {
        let mut mock = MockTransport::default();
        mock.reads.push_back(Ok(EXPECTED_INIT_RESPONSE.to_vec()));
        mock.reads.push_back(Ok(vec![0x42u8; RECV_LEN_1]));
        mock.reads.push_back(Ok(vec![0x99u8; 10]));

        let mut dev = Cs9711Device::new(mock);
        let err = dev.capture_raw(1000).unwrap_err();
        assert_eq!(
            err,
            Error::InvalidFrameSize {
                expected: RECV_LEN_2,
                actual: 10
            }
        );
    }
}
