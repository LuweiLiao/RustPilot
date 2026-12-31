//! 统一的 ArduPilot MAVLink v2 周期遥测发射器。

#![forbid(unsafe_code)]

mod banner;
mod oneshot;
mod periodic;
mod types;

pub use banner::{emit_ardupilot_banner, frame_class_banner};
pub use oneshot::{
    emit_attitude_target, emit_autopilot_version, emit_home_position, emit_param_by_combined_index,
    emit_protocol_version, emit_sensor_offsets, heartbeat_sys_state,
};
pub use periodic::emit_periodic_telemetry;
pub use types::{TelemetryBoardInfo, TelemetryLinkKind, TelemetrySnapshotInput};

#[cfg(test)]
mod tests;
