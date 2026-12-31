//! 脚本控制请求记录、单输出槽优先级与飞行模式编号映射。

use rp_vehicles::FlightMode;

use crate::ScriptCommand;

use super::{RustPilotWasmVm, MAX_STEP_COMMANDS};

impl<const MEM_BYTES: usize> RustPilotWasmVm<MEM_BYTES> {
    pub(super) fn record_command(
        &mut self,
        cmd: ScriptCommand,
        out_cmd: &mut Option<ScriptCommand>,
    ) {
        if let ScriptCommand::SendStatusText { severity, code } = cmd {
            self.last_statustext = Some((severity, code));
        }
        if self.step_cmd_count < MAX_STEP_COMMANDS {
            self.step_cmds[self.step_cmd_count] = Some(cmd);
            self.step_cmd_count += 1;
        }
        // 单输出槽优先级：模式切换 (安全动作) > 舵机控制 > 状态文本，避免日志覆盖 RTL 切换
        let should_replace = match (*out_cmd, cmd) {
            (None, _) => true,
            (Some(prev), next) => command_priority(next) >= command_priority(prev),
        };
        if should_replace {
            *out_cmd = Some(cmd);
        }
    }
}

const fn command_priority(cmd: ScriptCommand) -> u8 {
    match cmd {
        ScriptCommand::SendStatusText { .. } => 1,
        ScriptCommand::SetAuxServo { .. } => 2,
        ScriptCommand::RequestModeSwitch(_) => 3,
        ScriptCommand::CameraTrigger => 2,
        ScriptCommand::SetGimbalQuat { .. } => 2,
        ScriptCommand::SetAttitudeQuat { .. } => 3,
        ScriptCommand::SetNavTargetNed { .. } => 3,
    }
}

/// 将 ArduPilot 标准 `custom_mode` 整数映射为内部统一 `FlightMode`
pub(super) const fn decode_flight_mode_id(mode_id: i32) -> Option<FlightMode> {
    match mode_id {
        0 => Some(FlightMode::Stabilize),
        1 => Some(FlightMode::Acro),
        2 => Some(FlightMode::AltHold),
        3 | 10 => Some(FlightMode::Auto),
        4 | 15 => Some(FlightMode::Guided),
        5 | 12 => Some(FlightMode::Loiter),
        6 | 11 => Some(FlightMode::Rtl),
        7 => Some(FlightMode::Cruise),
        9 | 20 => Some(FlightMode::Land),
        17 => Some(FlightMode::QStabilize),
        18 => Some(FlightMode::QHover),
        19 => Some(FlightMode::QLoiter),
        21 => Some(FlightMode::QRtl),
        8 => Some(FlightMode::Drift),
        13 => Some(FlightMode::Sport),
        16 => Some(FlightMode::PosHold),
        22 => Some(FlightMode::FlowHold),
        23 => Some(FlightMode::Follow),
        24 => Some(FlightMode::ZigZag),
        25 => Some(FlightMode::SystemId),
        26 => Some(FlightMode::Autorotate),
        27 => Some(FlightMode::Turtle),
        _ => None,
    }
}
