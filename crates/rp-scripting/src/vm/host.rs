//! 主机导入函数调用：只读快照读取与受限控制指令生成。

use crate::{ScriptCommand, ScriptReadSnapshot};

use super::{
    commands::decode_flight_mode_id, host_import::HostImport, RustPilotWasmVm, MAX_VALUE_STACK,
};

impl<const MEM_BYTES: usize> RustPilotWasmVm<MEM_BYTES> {
    fn push_host_f32(&mut self, val_sp: &mut usize, value: f32) -> Result<(), ()> {
        if *val_sp >= MAX_VALUE_STACK {
            return Err(());
        }
        self.val_stack[*val_sp] = value.to_bits();
        *val_sp += 1;
        Ok(())
    }

    pub(super) fn invoke_host_import(
        &mut self,
        import: HostImport,
        snapshot: &ScriptReadSnapshot,
        val_sp: &mut usize,
        out_cmd: &mut Option<ScriptCommand>,
    ) -> Result<(), ()> {
        match import {
            HostImport::GetRoll => {
                if *val_sp >= MAX_VALUE_STACK {
                    return Err(());
                }
                let rpy = snapshot.state.att_b2n.to_euler();
                self.val_stack[*val_sp] = rpy.roll.to_bits();
                *val_sp += 1;
            }
            HostImport::GetPitch => {
                if *val_sp >= MAX_VALUE_STACK {
                    return Err(());
                }
                let rpy = snapshot.state.att_b2n.to_euler();
                self.val_stack[*val_sp] = rpy.pitch.to_bits();
                *val_sp += 1;
            }
            HostImport::GetYaw => {
                if *val_sp >= MAX_VALUE_STACK {
                    return Err(());
                }
                let rpy = snapshot.state.att_b2n.to_euler();
                self.val_stack[*val_sp] = rpy.yaw.to_bits();
                *val_sp += 1;
            }
            HostImport::GetAltM => {
                if *val_sp >= MAX_VALUE_STACK {
                    return Err(());
                }
                // NED 坐标系 Z 轴向下，高度（向上为正）取 -pos_ned.z()
                let alt_m = -snapshot.state.pos_ned.z();
                self.val_stack[*val_sp] = alt_m.to_bits();
                *val_sp += 1;
            }
            HostImport::GetBattV => {
                if *val_sp >= MAX_VALUE_STACK {
                    return Err(());
                }
                self.val_stack[*val_sp] = snapshot.battery.voltage_v.to_bits();
                *val_sp += 1;
            }
            HostImport::GetAttQw => self.push_host_f32(val_sp, snapshot.state.att_b2n.wxyz[0])?,
            HostImport::GetAttQx => self.push_host_f32(val_sp, snapshot.state.att_b2n.wxyz[1])?,
            HostImport::GetAttQy => self.push_host_f32(val_sp, snapshot.state.att_b2n.wxyz[2])?,
            HostImport::GetAttQz => self.push_host_f32(val_sp, snapshot.state.att_b2n.wxyz[3])?,
            HostImport::GetPosN => self.push_host_f32(val_sp, snapshot.state.pos_ned.x())?,
            HostImport::GetPosE => self.push_host_f32(val_sp, snapshot.state.pos_ned.y())?,
            HostImport::GetPosD => self.push_host_f32(val_sp, snapshot.state.pos_ned.z())?,
            HostImport::GetVelN => self.push_host_f32(val_sp, snapshot.state.vel_ned.x())?,
            HostImport::GetVelE => self.push_host_f32(val_sp, snapshot.state.vel_ned.y())?,
            HostImport::GetVelD => self.push_host_f32(val_sp, snapshot.state.vel_ned.z())?,
            HostImport::GetAirspeed => {
                self.push_host_f32(val_sp, snapshot.state.airspeed_mps.unwrap_or(0.0))?
            }
            HostImport::GetWindN => self.push_host_f32(val_sp, snapshot.wind_ne_mps[0])?,
            HostImport::GetWindE => self.push_host_f32(val_sp, snapshot.wind_ne_mps[1])?,
            HostImport::GetRangefinder => self.push_host_f32(val_sp, snapshot.rangefinder_m)?,
            HostImport::GetAdsbThreat => {
                if *val_sp >= MAX_VALUE_STACK {
                    return Err(());
                }
                self.val_stack[*val_sp] = snapshot.adsb_threat_level as u32;
                *val_sp += 1;
            }
            HostImport::IsArmed => {
                if *val_sp >= MAX_VALUE_STACK {
                    return Err(());
                }
                self.val_stack[*val_sp] = u32::from(snapshot.armed);
                *val_sp += 1;
            }
            HostImport::NowMs => {
                if *val_sp >= MAX_VALUE_STACK {
                    return Err(());
                }
                let ms = (snapshot.now.as_u64() / 1_000) as i32;
                self.val_stack[*val_sp] = ms as u32;
                *val_sp += 1;
            }
            HostImport::SetAuxServo => {
                if *val_sp < 2 {
                    return Err(());
                }
                let raw_norm = f32::from_bits(self.val_stack[*val_sp - 1]);
                let raw_ch = self.val_stack[*val_sp - 2] as i32;
                *val_sp -= 2;
                let ch = raw_ch.clamp(0, u8::MAX as i32) as u8;
                let norm = if raw_norm.is_finite() {
                    raw_norm.clamp(-1.0, 1.0)
                } else {
                    0.0
                };
                self.record_command(
                    ScriptCommand::SetAuxServo {
                        channel: ch,
                        normalized: norm,
                    },
                    out_cmd,
                );
            }
            HostImport::SendStatusText => {
                if *val_sp < 2 {
                    return Err(());
                }
                let raw_code = self.val_stack[*val_sp - 1] as i32;
                let raw_sev = self.val_stack[*val_sp - 2] as i32;
                *val_sp -= 2;
                let severity = raw_sev.clamp(0, 7) as u8;
                let code = raw_code.clamp(0, u16::MAX as i32) as u16;
                self.record_command(ScriptCommand::SendStatusText { severity, code }, out_cmd);
            }
            HostImport::RequestMode => {
                if *val_sp < 1 {
                    return Err(());
                }
                let mode_id = self.val_stack[*val_sp - 1] as i32;
                *val_sp -= 1;
                if let Some(mode) = decode_flight_mode_id(mode_id) {
                    self.record_command(ScriptCommand::RequestModeSwitch(mode), out_cmd);
                }
            }
            HostImport::SetNavTarget => {
                if *val_sp < 3 {
                    return Err(());
                }
                let down = f32::from_bits(self.val_stack[*val_sp - 1]);
                let east = f32::from_bits(self.val_stack[*val_sp - 2]);
                let north = f32::from_bits(self.val_stack[*val_sp - 3]);
                *val_sp -= 3;
                self.record_command(
                    ScriptCommand::SetNavTargetNed {
                        north_m: if north.is_finite() { north } else { 0.0 },
                        east_m: if east.is_finite() { east } else { 0.0 },
                        down_m: if down.is_finite() { down } else { 0.0 },
                    },
                    out_cmd,
                );
            }
            HostImport::SetAttitudeQuat => {
                if *val_sp < 5 {
                    return Err(());
                }
                let thrust = f32::from_bits(self.val_stack[*val_sp - 1]);
                let qz = f32::from_bits(self.val_stack[*val_sp - 2]);
                let qy = f32::from_bits(self.val_stack[*val_sp - 3]);
                let qx = f32::from_bits(self.val_stack[*val_sp - 4]);
                let qw = f32::from_bits(self.val_stack[*val_sp - 5]);
                *val_sp -= 5;
                let q = [qw, qx, qy, qz];
                if q.iter().all(|v| v.is_finite()) && thrust.is_finite() {
                    self.record_command(
                        ScriptCommand::SetAttitudeQuat {
                            q_wxyz: q,
                            thrust: thrust.clamp(0.0, 1.0),
                        },
                        out_cmd,
                    );
                }
            }
            HostImport::SetGimbalQuat => {
                if *val_sp < 4 {
                    return Err(());
                }
                let qz = f32::from_bits(self.val_stack[*val_sp - 1]);
                let qy = f32::from_bits(self.val_stack[*val_sp - 2]);
                let qx = f32::from_bits(self.val_stack[*val_sp - 3]);
                let qw = f32::from_bits(self.val_stack[*val_sp - 4]);
                *val_sp -= 4;
                let q = [qw, qx, qy, qz];
                if q.iter().all(|v| v.is_finite()) {
                    self.record_command(ScriptCommand::SetGimbalQuat { q_wxyz: q }, out_cmd);
                }
            }
            HostImport::CameraTrigger => {
                self.record_command(ScriptCommand::CameraTrigger, out_cmd);
            }
            HostImport::None => return Err(()),
        }
        Ok(())
    }
}
