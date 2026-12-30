//! Pure-Rust driver core for Chipsailing CS9711 USB fingerprint readers.

pub mod ffi;
pub mod image;
pub mod protocol;
pub mod sigfm;
pub mod template;
#[cfg(feature = "libusb")]
pub mod usb;

pub use image::GrayImage;
pub use protocol::{
    deinterleave, Command, Cs9711Device, Error, InitReport, RawFrame, Result, UsbTransport,
    CMD_LEN, DEFAULT_RESET_SLEEP_MS, DEFAULT_WAIT_TIMEOUT_MS, EP_IN, EP_OUT,
    EXPECTED_INIT_RESPONSE, FRAME_SIZE, IMAGE_HEIGHT, IMAGE_WIDTH, INTERFACE_NUM, PID_CS9711,
    PID_CS9711_ALT, RECV_LEN_1, RECV_LEN_2, SENSOR_HEIGHT, SENSOR_WIDTH, SUPPORTED_IDS,
    VID_CHIPSAILING,
};
pub use sigfm::{Keypoint, SigfmInfo, DEFAULT_MATCH_THRESHOLD};
pub use template::{FingerprintTemplate, MatchResult};
