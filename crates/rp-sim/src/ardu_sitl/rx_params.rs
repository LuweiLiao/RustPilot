//! 参数协议：列表、单项读取与写入。

use rp_ap_compat::mavlink_gcs::ParamRequestRead;
use rp_ap_compat::{encode_param_value, encode_param_value_raw};
use rp_control::DynamicAllocator;
use rp_params::{CoreParams, ExtendedParams};
use rp_vehicles::VehicleClass;

use super::ArduSitl;

impl ArduSitl {
    pub(super) fn send_param_list(&mut self) {
        let sys_id = self.sys_id();
        let mut pkt = [0u8; 280];
        for idx in 0..CoreParams::param_count() {
            let seq = self.next_seq();
            if let Some(n) = encode_param_value(sys_id, 1, seq, &self.params, idx, &mut pkt) {
                self.queue_frame(&pkt[..n]);
            }
        }
        let total_count = CoreParams::param_count() + self.extended_params.count();
        for ext_idx in 0..self.extended_params.count() {
            let seq = self.next_seq();
            if let Some((meta, value)) = self.extended_params.get_ap_by_index(ext_idx) {
                if let Some(n) = encode_param_value_raw(
                    sys_id,
                    1,
                    seq,
                    meta,
                    value,
                    total_count,
                    CoreParams::param_count() + ext_idx,
                    &mut pkt,
                ) {
                    self.queue_frame(&pkt[..n]);
                }
            }
        }
    }

    pub(super) fn send_param_read(&mut self, req: ParamRequestRead) {
        let sys_id = self.sys_id();
        let total_count = CoreParams::param_count() + self.extended_params.count();
        let mut pkt = [0u8; 280];
        if req.param_index >= 0 {
            let idx = req.param_index as usize;
            let seq = self.next_seq();
            if idx < CoreParams::param_count() {
                if let Some(n) = encode_param_value(sys_id, 1, seq, &self.params, idx, &mut pkt) {
                    self.queue_frame(&pkt[..n]);
                }
            } else if let Some((meta, value)) = self
                .extended_params
                .get_ap_by_index(idx - CoreParams::param_count())
            {
                if let Some(n) =
                    encode_param_value_raw(sys_id, 1, seq, meta, value, total_count, idx, &mut pkt)
                {
                    self.queue_frame(&pkt[..n]);
                }
            }
        } else if let Ok(name) = core::str::from_utf8(&req.param_id[..req.param_id_len]) {
            let seq = self.next_seq();
            if let Some(idx) = CoreParams::find_index(name) {
                if let Some(n) = encode_param_value(sys_id, 1, seq, &self.params, idx, &mut pkt) {
                    self.queue_frame(&pkt[..n]);
                }
            } else if let Some(ext_idx) = ExtendedParams::<768>::find_index(name) {
                if let Some((meta, value)) = self.extended_params.get_ap_by_index(ext_idx) {
                    if let Some(n) = encode_param_value_raw(
                        sys_id,
                        1,
                        seq,
                        meta,
                        value,
                        total_count,
                        CoreParams::param_count() + ext_idx,
                        &mut pkt,
                    ) {
                        self.queue_frame(&pkt[..n]);
                    }
                }
            }
        }
    }

    pub(super) fn apply_param_set(&mut self, name_bytes: &[u8], value: f32) {
        let sys_id = self.sys_id();
        if let Ok(name) = core::str::from_utf8(name_bytes) {
            let core_idx = self.params.set_ap_by_name(name, value);
            let ext_idx = if core_idx.is_err() {
                self.extended_params
                    .set_ap_by_name(name, value)
                    .ok()
                    .map(|idx| CoreParams::param_count() + idx)
            } else {
                None
            };
            if let Ok(idx) = core_idx {
                if name == "FRAME_CLASS" {
                    self.vehicle = VehicleClass::from_frame_class(self.params.frame_class);
                    self.allocator = DynamicAllocator::from_frame_class(self.params.frame_class);
                } else if name == "RTL_ALT" {
                    self.mode_mgr.rtl_altitude_m = self.params.rtl_alt_m;
                } else if name == "LAND_SPEED" {
                    self.mode_mgr.land_descent_mps = self.params.land_speed_mps;
                }
                let mut pkt = [0u8; 280];
                let seq = self.next_seq();
                if let Some(n) = encode_param_value(sys_id, 1, seq, &self.params, idx, &mut pkt) {
                    self.queue_frame(&pkt[..n]);
                }
            } else if let Some(idx) = ext_idx {
                let mut pkt = [0u8; 280];
                let seq = self.next_seq();
                if let Some((meta, value)) = self
                    .extended_params
                    .get_ap_by_index(idx - CoreParams::param_count())
                {
                    if let Some(n) = encode_param_value_raw(
                        sys_id,
                        1,
                        seq,
                        meta,
                        value,
                        CoreParams::param_count() + self.extended_params.count(),
                        idx,
                        &mut pkt,
                    ) {
                        self.queue_frame(&pkt[..n]);
                    }
                }
            }
        }
    }
}
