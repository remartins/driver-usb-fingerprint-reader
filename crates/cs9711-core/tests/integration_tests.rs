//! Integration tests covering end-to-end CS9711 driver, protocol, image,
//! SIGFM matcher, and CRC32-protected template workflows without hardware.

use std::collections::VecDeque;

use cs9711_core::protocol::{
    Command, Cs9711Device, Error, Result, UsbTransport, CMD_LEN, DEFAULT_WAIT_TIMEOUT_MS, EP_IN,
    EP_OUT, EXPECTED_INIT_RESPONSE, FRAME_SIZE, IMAGE_HEIGHT, IMAGE_WIDTH, RECV_LEN_1, RECV_LEN_2,
    SENSOR_HEIGHT, SENSOR_WIDTH,
};
use cs9711_core::{sigfm, FingerprintTemplate, GrayImage, DEFAULT_MATCH_THRESHOLD};

#[derive(Default)]
struct FakeCs9711 {
    writes: Vec<Vec<u8>>,
    write_errs: VecDeque<Error>,
    reads: VecDeque<Result<Vec<u8>>>,
}

impl FakeCs9711 {
    fn queue_init_ok(&mut self) {
        self.reads.push_back(Ok(EXPECTED_INIT_RESPONSE.to_vec()));
    }

    fn queue_frame(&mut self, img: &GrayImage) {
        assert_eq!(img.width, IMAGE_WIDTH);
        assert_eq!(img.height, IMAGE_HEIGHT);
        let raw = interleave(img);
        self.reads.push_back(Ok(raw[..RECV_LEN_1].to_vec()));
        self.reads.push_back(Ok(raw[RECV_LEN_1..].to_vec()));
    }
}

impl UsbTransport for FakeCs9711 {
    fn bulk_write(&mut self, endpoint: u8, data: &[u8], _timeout_ms: u32) -> Result<usize> {
        assert_eq!(endpoint, EP_OUT);
        self.writes.push(data.to_vec());
        if let Some(err) = self.write_errs.pop_front() {
            return Err(err);
        }
        Ok(data.len())
    }

    fn bulk_read(&mut self, endpoint: u8, buf: &mut [u8], _timeout_ms: u32) -> Result<usize> {
        assert_eq!(endpoint, EP_IN);
        match self.reads.pop_front() {
            Some(Ok(bytes)) => {
                buf[..bytes.len()].copy_from_slice(&bytes);
                Ok(bytes.len())
            }
            Some(Err(e)) => Err(e),
            None => Err(Error::Timeout),
        }
    }

    fn scan_and_read_first_block(
        &mut self,
        cmd: &[u8; CMD_LEN],
        buf: &mut [u8],
        timeout_ms: u32,
    ) -> Result<usize> {
        self.bulk_write(EP_OUT, cmd, DEFAULT_WAIT_TIMEOUT_MS)?;
        self.bulk_read(EP_IN, buf, timeout_ms)
    }

    fn sleep_ms(&self, _ms: u64) {}
}

fn interleave(img: &GrayImage) -> [u8; FRAME_SIZE] {
    let mut raw = [0u8; FRAME_SIZE];
    for y in 0..SENSOR_HEIGHT {
        let dy = y / 2;
        let parity = y % 2;
        for x in 0..SENSOR_WIDTH {
            let dx = x * 2 + parity;
            raw[y * SENSOR_WIDTH + x] = img.pixels[dy * IMAGE_WIDTH + dx];
        }
    }
    raw
}

fn make_print(seed: f32) -> GrayImage {
    let mut px = vec![0u8; IMAGE_WIDTH * IMAGE_HEIGHT];
    for y in 0..IMAGE_HEIGHT {
        for x in 0..IMAGE_WIDTH {
            let fx = (x as f32 - IMAGE_WIDTH as f32 * 0.5) / 10.0;
            let fy = (y as f32 - IMAGE_HEIGHT as f32 * 0.5) / 12.0;
            let r = (fx * fx + fy * fy).sqrt();
            let theta = fy.atan2(fx);
            let whorl = (r * (6.5 + seed * 0.8) + seed * theta + 1.1 * (fx * (1.7 + seed * 0.3)).sin()).sin();
            let f1 = 0.55 + seed * 0.17;
            let f2 = 0.67 + seed * 0.11;
            let f3 = 1.05 + seed * 0.23;
            let h1 = (x as f32 * f1 + seed * 3.1).sin() * (y as f32 * f2 - seed * 2.3).cos() * 0.55;
            let h2 = (x as f32 * f3 - y as f32 * (0.49 + seed * 0.09) + seed * 1.7).sin() * 0.45;
            px[y * IMAGE_WIDTH + x] = ((whorl * 0.6 + h1 + h2) * 72.0 + 128.0).clamp(0.0, 255.0) as u8;
        }
    }
    GrayImage::new(IMAGE_WIDTH, IMAGE_HEIGHT, px).unwrap()
}

#[test]
fn full_enroll_serialize_verify_workflow() {
    let finger_a = make_print(1.0);
    let finger_a_rot = finger_a.rotate_and_translate(0.18, 2.0, -2.0);
    let finger_b = make_print(5.3);

    let mut fake = FakeCs9711::default();
    fake.queue_init_ok();
    // 3 enrollment captures (straight, slight shift, slight tilt)
    fake.queue_frame(&finger_a);
    fake.queue_frame(&finger_a.rotate_and_translate(0.08, -1.5, 1.0));
    fake.queue_frame(&finger_a.rotate_and_translate(-0.10, 1.0, 1.5));
    // 2 verification captures (genuine rotated + impostor)
    fake.queue_frame(&finger_a_rot);
    fake.queue_frame(&finger_b);

    let mut dev = Cs9711Device::new(fake);
    let report = dev.init().unwrap();
    assert!(report.matched_expected);
    assert!(!report.used_recovery);

    let mut tpl = FingerprintTemplate::default();
    for _ in 0..3 {
        let img = dev.capture_image(5000).unwrap();
        assert!(img.has_finger());
        let info = sigfm::extract(&img);
        assert!(info.keypoint_count() >= 10);
        tpl.add_sample(info);
    }

    // Roundtrip template bytes as fprintd stores in fpi-data
    let blob = tpl.serialize();
    let loaded = FingerprintTemplate::deserialize(&blob).unwrap();
    assert_eq!(loaded.sample_count(), 3);

    // Genuine rotated probe should match
    let probe_ok = sigfm::extract(&dev.capture_image(5000).unwrap());
    let res_ok = loaded.verify_default(&probe_ok);
    assert!(
        res_ok.matched,
        "genuine probe rejected (best_score={}, threshold={DEFAULT_MATCH_THRESHOLD})",
        res_ok.best_score
    );

    // Impostor probe must be rejected
    let probe_bad = sigfm::extract(&dev.capture_image(5000).unwrap());
    let res_bad = loaded.verify_default(&probe_bad);
    assert!(
        !res_bad.matched,
        "impostor probe accepted (best_score={}, threshold={DEFAULT_MATCH_THRESHOLD})",
        res_bad.best_score
    );
}

#[test]
fn recovery_after_init_timeout_then_capture() {
    let img = make_print(2.0);
    let mut fake = FakeCs9711::default();
    fake.write_errs.push_back(Error::Timeout);
    fake.reads.push_back(Ok(vec![0xFF; 12])); // stale junk drained
    fake.reads.push_back(Ok(vec![0x00; 8]));  // reset reply drained
    fake.queue_init_ok();
    fake.queue_frame(&img);

    let mut dev = Cs9711Device::new(fake);
    let report = dev.init().unwrap();
    assert!(report.used_recovery);
    assert!(report.matched_expected);

    let captured = dev.capture_image(5000).unwrap();
    assert_eq!(captured, img);
    assert_eq!(
        dev.transport().writes,
        vec![
            Command::Init.encode().to_vec(),
            Command::Reset.encode().to_vec(),
            Command::Init.encode().to_vec(),
            Command::Scan.encode().to_vec(),
            Command::Reset.encode().to_vec(),
        ]
    );
}

#[test]
fn pgm_interleave_and_protocol_error_cases() {
    let img = make_print(1.5);
    let pgm = img.to_pgm();
    let parsed = GrayImage::from_pgm(&pgm).unwrap();
    assert_eq!(parsed, img);

    // Short first block must fail
    let mut fake = FakeCs9711::default();
    fake.queue_init_ok();
    fake.reads.push_back(Ok(vec![0u8; 4096]));
    let mut dev = Cs9711Device::new(fake);
    assert_eq!(
        dev.capture_raw(1000).unwrap_err(),
        Error::InvalidFrameSize {
            expected: RECV_LEN_1,
            actual: 4096
        }
    );

    // Bad tail size must fail
    let mut fake2 = FakeCs9711::default();
    fake2.queue_init_ok();
    fake2.reads.push_back(Ok(vec![0u8; RECV_LEN_1]));
    fake2.reads.push_back(Ok(vec![0u8; 2]));
    let mut dev2 = Cs9711Device::new(fake2);
    assert_eq!(
        dev2.capture_raw(1000).unwrap_err(),
        Error::InvalidFrameSize {
            expected: RECV_LEN_2,
            actual: 2
        }
    );

    // Blank frame must fail has_finger()
    let blank = GrayImage::filled(IMAGE_WIDTH, IMAGE_HEIGHT, 240);
    assert!(!blank.has_finger());
    assert_eq!(sigfm::extract(&blank).keypoint_count(), 0);
}

#[test]
fn corrupt_templates_are_rejected() {
    assert!(FingerprintTemplate::deserialize(&[]).is_err());
    assert!(FingerprintTemplate::deserialize(b"CS97TPL1").is_err());

    let mut tpl = FingerprintTemplate::default();
    tpl.add_sample(sigfm::extract(&make_print(1.0)));
    let mut data = tpl.serialize();

    // Truncate
    assert!(FingerprintTemplate::deserialize(&data[..data.len() - 5]).is_err());
    // Bitflip in payload
    data[20] ^= 0x80;
    assert!(FingerprintTemplate::deserialize(&data).is_err());
    // Trailing garbage
    let mut trailing = tpl.serialize();
    trailing.push(0x42);
    assert!(FingerprintTemplate::deserialize(&trailing).is_err());
}
