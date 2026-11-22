// Platform layer of ST's VL53LX bare driver: the C functions declared in vl53lx_platform.h,
// implemented in Rust on top of the esp-idf-hal I2C driver. ST ships these as empty stubs for
// the integrator to fill in (see components/vl53l4cx/CMakeLists.txt).
//
// Only the functions the core actually calls are defined; the GPIO/timer helpers in the header
// are unused by the driver itself and left out.
//
// The driver passes `VL53LX_Dev_t *pdev` to every call. It is always the `dev` field at the start
// of a `Device` (see mod.rs), so the bus is found by casting the pointer back.

#![allow(non_snake_case)]

use std::ptr;
use std::time::Duration;

use esp_idf_svc::hal::delay::{Ets, FreeRtos, TickType};
use esp_idf_svc::hal::i2c::I2cDriver;
use esp_idf_svc::sys::vl53l4cx::{VL53LX_Dev_t, VL53LX_Error};

use crate::rtos;

/// The C header defines these as casts, which bindgen skips.
pub const ERROR_NONE: VL53LX_Error = 0;
pub const ERROR_TIME_OUT: VL53LX_Error = -7;
pub const ERROR_CONTROL_INTERFACE: VL53LX_Error = -13;

/// 7-bit I2C address (ST's documentation uses the 8-bit form 0x52).
pub const ADDR: u8 = 0x29;

/// The largest single transfer is ~100 bytes; a stuck bus fails after this.
const I2C_TIMEOUT: Duration = Duration::from_millis(20);

/// The driver state plus the bus it talks over. `dev` must stay the first field: the driver only
/// knows `&dev`, and the callbacks below cast that pointer back to the whole `Device`.
#[repr(C)]
pub struct Device {
    pub dev: VL53LX_Dev_t,
    pub i2c: I2cDriver<'static>,
}

/// The bus of the device `pdev` belongs to.
///
/// # Safety
/// `pdev` must point at the `dev` field of a live `Device`, with provenance over the whole
/// `Device` (mod.rs passes the pointer from `Box::into_raw`). Only the `i2c` field is borrowed,
/// so this does not alias the driver's own access to `dev`.
unsafe fn bus<'a>(pdev: *mut VL53LX_Dev_t) -> &'a mut I2cDriver<'static> {
    unsafe { &mut *ptr::addr_of_mut!((*pdev.cast::<Device>()).i2c) }
}

fn timeout() -> u32 {
    TickType::from(I2C_TIMEOUT).ticks()
}

fn status<E>(result: Result<(), E>) -> VL53LX_Error {
    match result {
        Ok(()) => ERROR_NONE,
        Err(_) => ERROR_CONTROL_INTERFACE,
    }
}

/// Write `data` starting at register `index` (16-bit, big endian on the wire).
fn write(pdev: *mut VL53LX_Dev_t, index: u16, data: &[u8]) -> VL53LX_Error {
    let i2c = unsafe { bus(pdev) };
    let mut small = [0u8; 2 + 256];
    let mut large = Vec::new();
    let buf: &mut [u8] = if data.len() <= 256 {
        &mut small[..2 + data.len()]
    } else {
        large.resize(2 + data.len(), 0);
        &mut large
    };
    buf[..2].copy_from_slice(&index.to_be_bytes());
    buf[2..].copy_from_slice(data);
    status(i2c.write(ADDR, buf, timeout()))
}

/// Read `data.len()` bytes starting at register `index`.
fn read(pdev: *mut VL53LX_Dev_t, index: u16, data: &mut [u8]) -> VL53LX_Error {
    let i2c = unsafe { bus(pdev) };
    status(i2c.write_read(ADDR, &index.to_be_bytes(), data, timeout()))
}

#[unsafe(no_mangle)]
pub unsafe extern "C" fn VL53LX_CommsInitialise(
    _pdev: *mut VL53LX_Dev_t,
    _comms_type: u8,
    _comms_speed_khz: u16,
) -> VL53LX_Error {
    ERROR_NONE
}

#[unsafe(no_mangle)]
pub unsafe extern "C" fn VL53LX_CommsClose(_pdev: *mut VL53LX_Dev_t) -> VL53LX_Error {
    ERROR_NONE
}

#[unsafe(no_mangle)]
pub unsafe extern "C" fn VL53LX_WriteMulti(
    pdev: *mut VL53LX_Dev_t,
    index: u16,
    pdata: *mut u8,
    count: u32,
) -> VL53LX_Error {
    let data = unsafe { std::slice::from_raw_parts(pdata, count as usize) };
    write(pdev, index, data)
}

#[unsafe(no_mangle)]
pub unsafe extern "C" fn VL53LX_ReadMulti(
    pdev: *mut VL53LX_Dev_t,
    index: u16,
    pdata: *mut u8,
    count: u32,
) -> VL53LX_Error {
    let data = unsafe { std::slice::from_raw_parts_mut(pdata, count as usize) };
    read(pdev, index, data)
}

#[unsafe(no_mangle)]
pub unsafe extern "C" fn VL53LX_WrByte(
    pdev: *mut VL53LX_Dev_t,
    index: u16,
    data: u8,
) -> VL53LX_Error {
    write(pdev, index, &[data])
}

#[unsafe(no_mangle)]
pub unsafe extern "C" fn VL53LX_WrWord(
    pdev: *mut VL53LX_Dev_t,
    index: u16,
    data: u16,
) -> VL53LX_Error {
    write(pdev, index, &data.to_be_bytes())
}

#[unsafe(no_mangle)]
pub unsafe extern "C" fn VL53LX_WrDWord(
    pdev: *mut VL53LX_Dev_t,
    index: u16,
    data: u32,
) -> VL53LX_Error {
    write(pdev, index, &data.to_be_bytes())
}

#[unsafe(no_mangle)]
pub unsafe extern "C" fn VL53LX_RdByte(
    pdev: *mut VL53LX_Dev_t,
    index: u16,
    pdata: *mut u8,
) -> VL53LX_Error {
    let mut buf = [0u8; 1];
    let status = read(pdev, index, &mut buf);
    unsafe { *pdata = buf[0] };
    status
}

#[unsafe(no_mangle)]
pub unsafe extern "C" fn VL53LX_RdWord(
    pdev: *mut VL53LX_Dev_t,
    index: u16,
    pdata: *mut u16,
) -> VL53LX_Error {
    let mut buf = [0u8; 2];
    let status = read(pdev, index, &mut buf);
    unsafe { *pdata = u16::from_be_bytes(buf) };
    status
}

#[unsafe(no_mangle)]
pub unsafe extern "C" fn VL53LX_RdDWord(
    pdev: *mut VL53LX_Dev_t,
    index: u16,
    pdata: *mut u32,
) -> VL53LX_Error {
    let mut buf = [0u8; 4];
    let status = read(pdev, index, &mut buf);
    unsafe { *pdata = u32::from_be_bytes(buf) };
    status
}

#[unsafe(no_mangle)]
pub unsafe extern "C" fn VL53LX_WaitUs(_pdev: *mut VL53LX_Dev_t, wait_us: i32) -> VL53LX_Error {
    let wait_us = wait_us.max(0) as u32;
    if wait_us < 1000 {
        Ets::delay_us(wait_us);
    } else {
        // Sleep instead of spinning, so the rest of core 1 gets the CPU
        FreeRtos::delay_ms(wait_us.div_ceil(1000));
    }
    ERROR_NONE
}

#[unsafe(no_mangle)]
pub unsafe extern "C" fn VL53LX_WaitMs(_pdev: *mut VL53LX_Dev_t, wait_ms: i32) -> VL53LX_Error {
    FreeRtos::delay_ms(wait_ms.max(0) as u32);
    ERROR_NONE
}

#[unsafe(no_mangle)]
pub unsafe extern "C" fn VL53LX_GetTickCount(
    _pdev: *mut VL53LX_Dev_t,
    ptime_ms: *mut u32,
) -> VL53LX_Error {
    unsafe { *ptime_ms = rtos::now_ms() };
    ERROR_NONE
}

/// Poll register `index` until `(value & mask) == value` (ST's reference implementation), or
/// time out.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn VL53LX_WaitValueMaskEx(
    pdev: *mut VL53LX_Dev_t,
    timeout_ms: u32,
    index: u16,
    value: u8,
    mask: u8,
    poll_delay_ms: u32,
) -> VL53LX_Error {
    let start = rtos::now_ms();
    loop {
        let mut byte = [0u8; 1];
        let status = read(pdev, index, &mut byte);
        if status != ERROR_NONE {
            return status;
        }
        if byte[0] & mask == value {
            return ERROR_NONE;
        }
        if rtos::now_ms().wrapping_sub(start) >= timeout_ms {
            return ERROR_TIME_OUT;
        }
        if poll_delay_ms > 0 {
            FreeRtos::delay_ms(poll_delay_ms);
        }
    }
}
