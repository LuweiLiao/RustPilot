//! AM32 ESC direction and EEPROM commands with their safety interlocks.

use super::{GcsHost, AM32_EEPROM_LEN};
use rp_ap_compat::mavlink_ext::*;

pub(super) fn set_direction<H: GcsHost>(h: &mut H, params: [f32; 7]) -> u8 {
    let m = if params[0].is_finite() && params[0] >= 0.0 {
        libm::roundf(params[0]) as u8
    } else {
        0
    };
    let s = h.read_snapshot();
    if s.armed
        || s.motor_test_active
        || s.dshot_rate_khz == 0
        || h.is_safety_engaged()
        || m == 0
        || (m & !0x0f) != 0
    {
        MAV_RESULT_DENIED
    } else if h.request_am32_direction(m, params[1] >= 0.5) {
        h.broadcast_statustext(6, "AM32 direction command queued");
        MAV_RESULT_ACCEPTED
    } else {
        MAV_RESULT_DENIED
    }
}

pub(super) fn read_params<H: GcsHost>(h: &mut H, params: [f32; 7]) -> u8 {
    let m = libm::roundf(params[0].max(0.0)) as u8;
    let s = h.read_snapshot();
    if s.armed || s.motor_test_active || h.is_safety_engaged() || m == 0 || (m & !0x0f) != 0 {
        MAV_RESULT_DENIED
    } else if h.request_am32_read_params(m) {
        h.broadcast_statustext(6, "AM32 EEPROM read queued");
        MAV_RESULT_ACCEPTED
    } else {
        MAV_RESULT_DENIED
    }
}

pub(super) fn write_param<H: GcsHost>(h: &mut H, params: [f32; 7]) -> u8 {
    let m = libm::roundf(params[0].max(0.0)) as u8;
    let off = libm::roundf(params[1]) as u8;
    let val = if params[2].is_finite() && params[2] >= 0.0 && params[2] <= 255.0 {
        Some(libm::roundf(params[2]) as u8)
    } else {
        None
    };
    let s = h.read_snapshot();
    if s.armed
        || s.motor_test_active
        || h.is_safety_engaged()
        || m == 0
        || (m & !0x0f) != 0
        || off < 5
        || off >= AM32_EEPROM_LEN as u8
        || !params[2].is_finite()
        || params[2] > 255.0
    {
        MAV_RESULT_DENIED
    } else if h.request_am32_write_param(m, off, val) {
        h.broadcast_statustext(6, "AM32 EEPROM write queued");
        MAV_RESULT_ACCEPTED
    } else {
        MAV_RESULT_DENIED
    }
}
