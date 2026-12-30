//! C ABI exports for integrating `cs9711-core` with the `libfprint-2-tod-1` GObject shim.

use std::ptr;
use std::slice;

use crate::image::GrayImage;
use crate::protocol::{
    deinterleave, Command, CMD_LEN, DEFAULT_RESET_SLEEP_MS, DEFAULT_WAIT_TIMEOUT_MS, EP_IN,
    EP_OUT, EXPECTED_INIT_RESPONSE, FRAME_SIZE, IMAGE_HEIGHT, IMAGE_WIDTH, INTERFACE_NUM,
    PID_CS9711, PID_CS9711_ALT, RECV_LEN_1, RECV_LEN_2, VID_CHIPSAILING,
};
use crate::sigfm::{self, SigfmInfo, DEFAULT_MATCH_THRESHOLD};
use crate::template::FingerprintTemplate;

/// Protocol & matcher constants shared with C callers (single source of truth).
#[repr(C)]
pub struct Cs9711Constants {
    pub vid: u16,
    pub pid_primary: u16,
    pub pid_alt: u16,
    pub interface_num: u8,
    pub ep_out: u8,
    pub ep_in: u8,
    pub cmd_len: usize,
    pub recv_len_1: usize,
    pub recv_len_2: usize,
    pub frame_size: usize,
    pub image_width: usize,
    pub image_height: usize,
    pub default_wait_timeout_ms: u32,
    pub default_reset_sleep_ms: u32,
    pub default_match_threshold: u32,
    pub expected_init_response: [u8; CMD_LEN],
    pub cmd_init: [u8; CMD_LEN],
    pub cmd_reset: [u8; CMD_LEN],
    pub cmd_scan: [u8; CMD_LEN],
}

#[no_mangle]
pub extern "C" fn cs9711_get_constants() -> Cs9711Constants {
    Cs9711Constants {
        vid: VID_CHIPSAILING,
        pid_primary: PID_CS9711,
        pid_alt: PID_CS9711_ALT,
        interface_num: INTERFACE_NUM,
        ep_out: EP_OUT,
        ep_in: EP_IN,
        cmd_len: CMD_LEN,
        recv_len_1: RECV_LEN_1,
        recv_len_2: RECV_LEN_2,
        frame_size: FRAME_SIZE,
        image_width: IMAGE_WIDTH,
        image_height: IMAGE_HEIGHT,
        default_wait_timeout_ms: DEFAULT_WAIT_TIMEOUT_MS,
        default_reset_sleep_ms: DEFAULT_RESET_SLEEP_MS as u32,
        default_match_threshold: DEFAULT_MATCH_THRESHOLD,
        expected_init_response: EXPECTED_INIT_RESPONSE,
        cmd_init: Command::Init.encode(),
        cmd_reset: Command::Reset.encode(),
        cmd_scan: Command::Scan.encode(),
    }
}

/// Deinterleave `raw` (8024 bytes) into `out_pixels` (68x118 = 8024 bytes).
/// Returns 0 on success, -1 on invalid arguments.
#[no_mangle]
pub unsafe extern "C" fn cs9711_deinterleave(
    raw: *const u8,
    raw_len: usize,
    out_pixels: *mut u8,
    out_len: usize,
) -> i32 {
    if raw.is_null() || out_pixels.is_null() || raw_len != FRAME_SIZE || out_len != FRAME_SIZE {
        return -1;
    }
    let arr: &[u8; FRAME_SIZE] = match slice::from_raw_parts(raw, FRAME_SIZE).try_into() {
        Ok(a) => a,
        Err(_) => return -1,
    };
    let img = deinterleave(arr);
    ptr::copy_nonoverlapping(img.pixels.as_ptr(), out_pixels, FRAME_SIZE);
    0
}

/// Returns 1 if the deinterleaved image likely contains a finger, 0 otherwise, -1 on error.
#[no_mangle]
pub unsafe extern "C" fn cs9711_image_has_finger(
    pixels: *const u8,
    width: usize,
    height: usize,
) -> i32 {
    if pixels.is_null() || width == 0 || height == 0 {
        return -1;
    }
    let len = match width.checked_mul(height) {
        Some(n) => n,
        None => return -1,
    };
    let buf = slice::from_raw_parts(pixels, len).to_vec();
    match GrayImage::new(width, height, buf) {
        Ok(img) => i32::from(img.has_finger()),
        Err(_) => -1,
    }
}

/// Extract SIGFM features from a raw 8024-byte CS9711 frame.
/// Caller must release the handle with `cs9711_sigfm_free`.
#[no_mangle]
pub unsafe extern "C" fn cs9711_extract_from_raw(raw: *const u8, raw_len: usize) -> *mut SigfmInfo {
    if raw.is_null() || raw_len != FRAME_SIZE {
        return ptr::null_mut();
    }
    let arr: &[u8; FRAME_SIZE] = match slice::from_raw_parts(raw, FRAME_SIZE).try_into() {
        Ok(a) => a,
        Err(_) => return ptr::null_mut(),
    };
    let img = deinterleave(arr);
    if !img.has_finger() {
        return ptr::null_mut();
    }
    let info = sigfm::extract(&img);
    Box::into_raw(Box::new(info))
}

#[no_mangle]
pub unsafe extern "C" fn cs9711_sigfm_keypoint_count(info: *const SigfmInfo) -> usize {
    if info.is_null() {
        return 0;
    }
    (*info).keypoint_count()
}

#[no_mangle]
pub unsafe extern "C" fn cs9711_sigfm_free(info: *mut SigfmInfo) {
    if !info.is_null() {
        drop(Box::from_raw(info));
    }
}

#[no_mangle]
pub extern "C" fn cs9711_template_new() -> *mut FingerprintTemplate {
    Box::into_raw(Box::new(FingerprintTemplate::default()))
}

#[no_mangle]
pub unsafe extern "C" fn cs9711_template_free(tpl: *mut FingerprintTemplate) {
    if !tpl.is_null() {
        drop(Box::from_raw(tpl));
    }
}

/// Moves/clones a `SigfmInfo` sample into `tpl`. Returns 0 on success, -1 on error.
#[no_mangle]
pub unsafe extern "C" fn cs9711_template_add_sample(
    tpl: *mut FingerprintTemplate,
    sample: *const SigfmInfo,
) -> i32 {
    if tpl.is_null() || sample.is_null() {
        return -1;
    }
    (*tpl).add_sample((*sample).clone());
    0
}

#[no_mangle]
pub unsafe extern "C" fn cs9711_template_sample_count(tpl: *const FingerprintTemplate) -> usize {
    if tpl.is_null() {
        return 0;
    }
    (*tpl).sample_count()
}

/// Serialize `tpl` into a heap buffer allocated by Rust.
/// Caller must release with `cs9711_bytes_free(ptr, len)`.
#[no_mangle]
pub unsafe extern "C" fn cs9711_template_serialize(
    tpl: *const FingerprintTemplate,
    out_ptr: *mut *mut u8,
    out_len: *mut usize,
) -> i32 {
    if tpl.is_null() || out_ptr.is_null() || out_len.is_null() {
        return -1;
    }
    let mut bytes = (*tpl).serialize().into_boxed_slice();
    let len = bytes.len();
    let ptr = bytes.as_mut_ptr();
    std::mem::forget(bytes);
    *out_ptr = ptr;
    *out_len = len;
    0
}

#[no_mangle]
pub unsafe extern "C" fn cs9711_bytes_free(ptr: *mut u8, len: usize) {
    if !ptr.is_null() && len > 0 {
        let slice = slice::from_raw_parts_mut(ptr, len);
        drop(Box::from_raw(slice));
    }
}

#[no_mangle]
pub unsafe extern "C" fn cs9711_template_deserialize(
    data: *const u8,
    len: usize,
) -> *mut FingerprintTemplate {
    if data.is_null() || len == 0 {
        return ptr::null_mut();
    }
    let slice = slice::from_raw_parts(data, len);
    match FingerprintTemplate::deserialize(slice) {
        Ok(tpl) => Box::into_raw(Box::new(tpl)),
        Err(_) => ptr::null_mut(),
    }
}

/// Compare `probe` against `tpl` using `threshold` (pass 0 to use default threshold).
/// Returns 1 on match, 0 on no-match, -1 on error.
#[no_mangle]
pub unsafe extern "C" fn cs9711_template_verify(
    tpl: *const FingerprintTemplate,
    probe: *const SigfmInfo,
    threshold: u32,
    out_score: *mut u32,
) -> i32 {
    if tpl.is_null() || probe.is_null() {
        return -1;
    }
    let th = if threshold == 0 {
        DEFAULT_MATCH_THRESHOLD
    } else {
        threshold
    };
    let res = (*tpl).verify(&*probe, th);
    if !out_score.is_null() {
        *out_score = res.best_score;
    }
    i32::from(res.matched)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::image::GrayImage;

    #[test]
    fn ffi_constants_match_rust_defs() {
        let c = cs9711_get_constants();
        assert_eq!(c.vid, 0x2541);
        assert_eq!(c.pid_primary, 0x0236);
        assert_eq!(c.pid_alt, 0x9711);
        assert_eq!(c.frame_size, 8024);
        assert_eq!(c.image_width, 68);
        assert_eq!(c.image_height, 118);
        assert_eq!(c.cmd_scan, Command::Scan.encode());
    }

    #[test]
    fn ffi_template_roundtrip_and_verify() {
        let mut raw = vec![0u8; FRAME_SIZE];
        for y in 0..crate::protocol::SENSOR_HEIGHT {
            for x in 0..crate::protocol::SENSOR_WIDTH {
                let dy = (y / 2) as f32;
                let dx = (x * 2 + (y % 2)) as f32;
                let fx = (dx - 34.0) / 10.0;
                let fy = (dy - 59.0) / 12.0;
                let r = (fx * fx + fy * fy).sqrt();
                let theta = fy.atan2(fx);
                let whorl = (r * 7.0 + theta + 1.1 * (fx * 1.9 + 1.0).sin()).sin();
                let h1 = (dx * 0.63 + 3.1).sin() * (dy * 0.71 - 2.3).cos() * 0.55;
                let h2 = (dx * 1.27 - dy * 0.59 + 1.7).sin() * 0.45;
                let v = ((whorl * 0.6 + h1 + h2) * 72.0 + 128.0).clamp(0.0, 255.0) as u8;
                raw[y * crate::protocol::SENSOR_WIDTH + x] = v;
            }
        }

        unsafe {
            let mut img_buf = vec![0u8; FRAME_SIZE];
            assert_eq!(
                cs9711_deinterleave(raw.as_ptr(), raw.len(), img_buf.as_mut_ptr(), img_buf.len()),
                0
            );
            assert_eq!(
                cs9711_image_has_finger(img_buf.as_ptr(), IMAGE_WIDTH, IMAGE_HEIGHT),
                1
            );

            let img = GrayImage::new(IMAGE_WIDTH, IMAGE_HEIGHT, img_buf).unwrap();
            let shifted = img.rotate_and_translate(0.15, 1.5, -1.5);

            let sample = cs9711_extract_from_raw(raw.as_ptr(), raw.len());
            assert!(!sample.is_null());
            assert!(cs9711_sigfm_keypoint_count(sample) > 10);

            let tpl = cs9711_template_new();
            assert_eq!(cs9711_template_add_sample(tpl, sample), 0);
            assert_eq!(cs9711_template_sample_count(tpl), 1);

            let mut out_ptr: *mut u8 = ptr::null_mut();
            let mut out_len: usize = 0;
            assert_eq!(cs9711_template_serialize(tpl, &mut out_ptr, &mut out_len), 0);
            assert!(!out_ptr.is_null() && out_len > 16);

            let restored = cs9711_template_deserialize(out_ptr, out_len);
            assert!(!restored.is_null());

            let probe = Box::into_raw(Box::new(sigfm::extract(&shifted)));
            let mut score = 0u32;
            let matched = cs9711_template_verify(restored, probe, 0, &mut score);
            assert_eq!(matched, 1, "expected FFI match on rotated/shifted print, score={score}");

            cs9711_sigfm_free(probe);
            cs9711_bytes_free(out_ptr, out_len);
            cs9711_template_free(restored);
            cs9711_template_free(tpl);
            cs9711_sigfm_free(sample);
        }
    }
}
