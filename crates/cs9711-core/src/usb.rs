//! Minimal, zero-crate safe wrapper around `libusb-1.0` for Linux USB communication.

#![cfg(feature = "libusb")]

use std::ffi::c_void;
use std::ptr;
use std::sync::atomic::{AtomicBool, AtomicI32, Ordering};
use std::sync::Arc;

use crate::protocol::{
    Error, Result, UsbTransport, CMD_LEN, DEFAULT_WAIT_TIMEOUT_MS, EP_IN, EP_OUT, INTERFACE_NUM,
    SUPPORTED_IDS,
};

#[repr(C)]
struct LibusbContext {
    _private: [u8; 0],
}

#[repr(C)]
struct LibusbDevice {
    _private: [u8; 0],
}

#[repr(C)]
struct LibusbDeviceHandle {
    _private: [u8; 0],
}

#[repr(C)]
struct LibusbDeviceDescriptor {
    b_length: u8,
    b_descriptor_type: u8,
    bcd_usb: u16,
    b_device_class: u8,
    b_device_sub_class: u8,
    b_device_protocol: u8,
    b_max_packet_size0: u8,
    id_vendor: u16,
    id_product: u16,
    bcd_device: u16,
    i_manufacturer: u8,
    i_product: u8,
    i_serial_number: u8,
    b_num_configurations: u8,
}

#[repr(C)]
struct Timeval {
    tv_sec: i64,
    tv_usec: i64,
}

type LibusbTransferCb = extern "C" fn(*mut LibusbTransfer);

#[repr(C)]
struct LibusbIsoPacketDescriptor {
    length: u32,
    actual_length: u32,
    status: i32,
}

#[repr(C)]
struct LibusbTransfer {
    dev_handle: *mut LibusbDeviceHandle,
    flags: u8,
    endpoint: u8,
    transfer_type: u8,
    timeout: u32,
    status: i32,
    length: i32,
    actual_length: i32,
    callback: Option<LibusbTransferCb>,
    user_data: *mut c_void,
    buffer: *mut u8,
    num_iso_packets: i32,
    iso_packet_desc: [LibusbIsoPacketDescriptor; 0],
}

const LIBUSB_SUCCESS: i32 = 0;
const LIBUSB_ERROR_ACCESS: i32 = -3;
const LIBUSB_ERROR_NO_DEVICE: i32 = -4;
const LIBUSB_ERROR_TIMEOUT: i32 = -7;
const LIBUSB_TRANSFER_TYPE_BULK: u8 = 2;
const LIBUSB_TRANSFER_COMPLETED: i32 = 0;
const LIBUSB_TRANSFER_TIMED_OUT: i32 = 2;
const LIBUSB_TRANSFER_CANCELLED: i32 = 3;

#[link(name = "usb-1.0")]
extern "C" {
    fn libusb_init(ctx: *mut *mut LibusbContext) -> i32;
    fn libusb_exit(ctx: *mut LibusbContext);
    fn libusb_get_device_list(
        ctx: *mut LibusbContext,
        list: *mut *mut *mut LibusbDevice,
    ) -> isize;
    fn libusb_free_device_list(list: *mut *mut LibusbDevice, unref_devices: i32);
    fn libusb_get_device_descriptor(
        dev: *mut LibusbDevice,
        desc: *mut LibusbDeviceDescriptor,
    ) -> i32;
    fn libusb_get_bus_number(dev: *mut LibusbDevice) -> u8;
    fn libusb_get_device_address(dev: *mut LibusbDevice) -> u8;
    fn libusb_open(dev: *mut LibusbDevice, handle: *mut *mut LibusbDeviceHandle) -> i32;
    fn libusb_close(handle: *mut LibusbDeviceHandle);
    fn libusb_kernel_driver_active(handle: *mut LibusbDeviceHandle, interface_number: i32) -> i32;
    fn libusb_detach_kernel_driver(handle: *mut LibusbDeviceHandle, interface_number: i32) -> i32;
    fn libusb_claim_interface(handle: *mut LibusbDeviceHandle, interface_number: i32) -> i32;
    fn libusb_release_interface(handle: *mut LibusbDeviceHandle, interface_number: i32) -> i32;
    fn libusb_bulk_transfer(
        handle: *mut LibusbDeviceHandle,
        endpoint: u8,
        data: *mut u8,
        length: i32,
        actual_length: *mut i32,
        timeout: u32,
    ) -> i32;
    fn libusb_alloc_transfer(iso_packets: i32) -> *mut LibusbTransfer;
    fn libusb_free_transfer(transfer: *mut LibusbTransfer);
    fn libusb_submit_transfer(transfer: *mut LibusbTransfer) -> i32;
    fn libusb_cancel_transfer(transfer: *mut LibusbTransfer) -> i32;
    fn libusb_handle_events_timeout_completed(
        ctx: *mut LibusbContext,
        tv: *mut Timeval,
        completed: *mut i32,
    ) -> i32;
    fn libusb_error_name(errcode: i32) -> *const i8;
}

fn err_name(code: i32) -> String {
    unsafe {
        let p = libusb_error_name(code);
        if p.is_null() {
            format!("libusb error {code}")
        } else {
            std::ffi::CStr::from_ptr(p).to_string_lossy().into_owned()
        }
    }
}

fn map_libusb_err(code: i32) -> Error {
    match code {
        LIBUSB_ERROR_TIMEOUT => Error::Timeout,
        LIBUSB_ERROR_ACCESS => Error::PermissionDenied,
        LIBUSB_ERROR_NO_DEVICE => Error::DeviceNotFound,
        _ => Error::Io(format!("{} ({code})", err_name(code))),
    }
}

/// Metadata about a discovered CS9711 USB device.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct DiscoveredDevice {
    pub bus: u8,
    pub address: u8,
    pub vid: u16,
    pub pid: u16,
    pub bcd_device: u16,
}

/// Enumerate all connected CS9711-compatible USB devices.
pub fn list_supported_devices() -> Result<Vec<DiscoveredDevice>> {
    let mut ctx: *mut LibusbContext = ptr::null_mut();
    let rc = unsafe { libusb_init(&mut ctx) };
    if rc != LIBUSB_SUCCESS {
        return Err(map_libusb_err(rc));
    }

    let mut found = Vec::new();
    unsafe {
        let mut list: *mut *mut LibusbDevice = ptr::null_mut();
        let count = libusb_get_device_list(ctx, &mut list);
        if count >= 0 {
            for i in 0..count as usize {
                let dev = *list.add(i);
                let mut desc = std::mem::zeroed::<LibusbDeviceDescriptor>();
                if libusb_get_device_descriptor(dev, &mut desc) == LIBUSB_SUCCESS {
                    let id = (desc.id_vendor, desc.id_product);
                    if SUPPORTED_IDS.contains(&id) {
                        found.push(DiscoveredDevice {
                            bus: libusb_get_bus_number(dev),
                            address: libusb_get_device_address(dev),
                            vid: desc.id_vendor,
                            pid: desc.id_product,
                            bcd_device: desc.bcd_device,
                        });
                    }
                }
            }
            libusb_free_device_list(list, 1);
        }
        libusb_exit(ctx);
    }

    Ok(found)
}

/// Active `libusb-1.0` transport handle for a claimed CS9711 interface.
pub struct LibusbTransport {
    ctx: *mut LibusbContext,
    handle: *mut LibusbDeviceHandle,
    info: DiscoveredDevice,
    cancel_flag: Arc<AtomicBool>,
}

// libusb handles are thread-safe when events are serialized by &mut self.
unsafe impl Send for LibusbTransport {}

impl LibusbTransport {
    pub fn open_first() -> Result<Self> {
        Self::open_matching(SUPPORTED_IDS)
    }

    pub fn open_vid_pid(vid: u16, pid: u16) -> Result<Self> {
        Self::open_matching(&[(vid, pid)])
    }

    pub fn info(&self) -> &DiscoveredDevice {
        &self.info
    }

    pub fn cancel_handle(&self) -> Arc<AtomicBool> {
        Arc::clone(&self.cancel_flag)
    }

    fn open_matching(ids: &[(u16, u16)]) -> Result<Self> {
        let mut ctx: *mut LibusbContext = ptr::null_mut();
        let rc = unsafe { libusb_init(&mut ctx) };
        if rc != LIBUSB_SUCCESS {
            return Err(map_libusb_err(rc));
        }

        let mut list: *mut *mut LibusbDevice = ptr::null_mut();
        let count = unsafe { libusb_get_device_list(ctx, &mut list) };
        if count < 0 {
            unsafe { libusb_exit(ctx) };
            return Err(map_libusb_err(count as i32));
        }

        let mut target: Option<(DiscoveredDevice, *mut LibusbDeviceHandle)> = None;
        let mut last_err: Option<Error> = None;

        unsafe {
            for i in 0..count as usize {
                let dev = *list.add(i);
                let mut desc = std::mem::zeroed::<LibusbDeviceDescriptor>();
                if libusb_get_device_descriptor(dev, &mut desc) != LIBUSB_SUCCESS {
                    continue;
                }
                if !ids.contains(&(desc.id_vendor, desc.id_product)) {
                    continue;
                }
                let mut handle: *mut LibusbDeviceHandle = ptr::null_mut();
                let open_rc = libusb_open(dev, &mut handle);
                if open_rc != LIBUSB_SUCCESS {
                    last_err = Some(map_libusb_err(open_rc));
                    continue;
                }

                if libusb_kernel_driver_active(handle, INTERFACE_NUM as i32) == 1 {
                    let _ = libusb_detach_kernel_driver(handle, INTERFACE_NUM as i32);
                }

                let claim_rc = libusb_claim_interface(handle, INTERFACE_NUM as i32);
                if claim_rc != LIBUSB_SUCCESS {
                    libusb_close(handle);
                    last_err = Some(map_libusb_err(claim_rc));
                    continue;
                }

                let info = DiscoveredDevice {
                    bus: libusb_get_bus_number(dev),
                    address: libusb_get_device_address(dev),
                    vid: desc.id_vendor,
                    pid: desc.id_product,
                    bcd_device: desc.bcd_device,
                };
                target = Some((info, handle));
                break;
            }
            libusb_free_device_list(list, 1);
        }

        match target {
            Some((info, handle)) => Ok(Self {
                ctx,
                handle,
                info,
                cancel_flag: Arc::new(AtomicBool::new(false)),
            }),
            None => {
                unsafe { libusb_exit(ctx) };
                Err(last_err.unwrap_or(Error::DeviceNotFound))
            }
        }
    }
}

impl Drop for LibusbTransport {
    fn drop(&mut self) {
        unsafe {
            let _ = libusb_release_interface(self.handle, INTERFACE_NUM as i32);
            libusb_close(self.handle);
            libusb_exit(self.ctx);
        }
    }
}

struct AsyncState {
    completed: AtomicI32,
    status: AtomicI32,
    actual_length: AtomicI32,
}

extern "C" fn on_async_transfer_done(transfer: *mut LibusbTransfer) {
    unsafe {
        let state = &*((*transfer).user_data as *const AsyncState);
        state.status.store((*transfer).status, Ordering::Release);
        state
            .actual_length
            .store((*transfer).actual_length, Ordering::Release);
        state.completed.store(1, Ordering::Release);
    }
}

impl UsbTransport for LibusbTransport {
    fn bulk_write(&mut self, endpoint: u8, data: &[u8], timeout_ms: u32) -> Result<usize> {
        let mut actual = 0i32;
        let rc = unsafe {
            libusb_bulk_transfer(
                self.handle,
                endpoint,
                data.as_ptr() as *mut u8,
                data.len() as i32,
                &mut actual,
                timeout_ms,
            )
        };
        if rc != LIBUSB_SUCCESS {
            return Err(map_libusb_err(rc));
        }
        Ok(actual.max(0) as usize)
    }

    fn bulk_read(&mut self, endpoint: u8, buf: &mut [u8], timeout_ms: u32) -> Result<usize> {
        let mut actual = 0i32;
        let rc = unsafe {
            libusb_bulk_transfer(
                self.handle,
                endpoint,
                buf.as_mut_ptr(),
                buf.len() as i32,
                &mut actual,
                timeout_ms,
            )
        };
        if rc != LIBUSB_SUCCESS {
            return Err(map_libusb_err(rc));
        }
        Ok(actual.max(0) as usize)
    }

    /// Submit an async bulk IN read BEFORE transmitting `SCAN` synchronously so
    /// the xHCI controller already has a pending URB when the sensor begins streaming.
    fn scan_and_read_first_block(
        &mut self,
        cmd: &[u8; CMD_LEN],
        buf: &mut [u8],
        timeout_ms: u32,
    ) -> Result<usize> {
        self.cancel_flag.store(false, Ordering::Release);

        let transfer = unsafe { libusb_alloc_transfer(0) };
        if transfer.is_null() {
            return Err(Error::Io("libusb_alloc_transfer failed".into()));
        }

        let state = Box::new(AsyncState {
            completed: AtomicI32::new(0),
            status: AtomicI32::new(-1),
            actual_length: AtomicI32::new(0),
        });
        let state_ptr = &*state as *const AsyncState as *mut c_void;

        unsafe {
            (*transfer).dev_handle = self.handle;
            (*transfer).flags = 0;
            (*transfer).endpoint = EP_IN;
            (*transfer).transfer_type = LIBUSB_TRANSFER_TYPE_BULK;
            (*transfer).timeout = timeout_ms;
            (*transfer).length = buf.len() as i32;
            (*transfer).buffer = buf.as_mut_ptr();
            (*transfer).callback = Some(on_async_transfer_done);
            (*transfer).user_data = state_ptr;
        }

        let submit_rc = unsafe { libusb_submit_transfer(transfer) };
        if submit_rc != LIBUSB_SUCCESS {
            unsafe { libusb_free_transfer(transfer) };
            return Err(map_libusb_err(submit_rc));
        }

        // Send SCAN command while the IN URB is already armed.
        if let Err(e) = self.bulk_write(EP_OUT, cmd, DEFAULT_WAIT_TIMEOUT_MS) {
            unsafe {
                let _ = libusb_cancel_transfer(transfer);
                while state.completed.load(Ordering::Acquire) == 0 {
                    let mut tv = Timeval {
                        tv_sec: 0,
                        tv_usec: 100_000,
                    };
                    let mut completed = 0i32;
                    let _ = libusb_handle_events_timeout_completed(
                        self.ctx,
                        &mut tv,
                        &mut completed,
                    );
                }
                libusb_free_transfer(transfer);
            }
            return Err(e);
        }

        let mut cancelled_sent = false;
        while state.completed.load(Ordering::Acquire) == 0 {
            if !cancelled_sent && self.cancel_flag.load(Ordering::Acquire) {
                cancelled_sent = true;
                unsafe {
                    let _ = libusb_cancel_transfer(transfer);
                }
            }
            let mut tv = Timeval {
                tv_sec: 0,
                tv_usec: 100_000,
            };
            let mut completed = 0i32;
            let rc =
                unsafe { libusb_handle_events_timeout_completed(self.ctx, &mut tv, &mut completed) };
            if rc != LIBUSB_SUCCESS && rc != LIBUSB_ERROR_TIMEOUT {
                if !cancelled_sent {
                    cancelled_sent = true;
                    unsafe {
                        let _ = libusb_cancel_transfer(transfer);
                    }
                }
            }
        }

        let status = state.status.load(Ordering::Acquire);
        let actual = state.actual_length.load(Ordering::Acquire);
        unsafe { libusb_free_transfer(transfer) };

        match status {
            LIBUSB_TRANSFER_COMPLETED => Ok(actual.max(0) as usize),
            LIBUSB_TRANSFER_TIMED_OUT => Err(Error::Timeout),
            LIBUSB_TRANSFER_CANCELLED => Err(Error::Cancelled),
            other => Err(Error::Io(format!("async USB transfer status {other}"))),
        }
    }
}
