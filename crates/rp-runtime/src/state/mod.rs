//! Shared runtime state: facade over the data types exchanged between loops and tasks.

mod banners;
mod packets;
mod power_tone;
mod snapshot;

pub use banners::{
    face_prompt_text, flight_mode_short_name, frame_class_banner, heartbeat_sys_state,
    mode_change_banner, prearm_reason_text, PREARM_BIT_ATTITUDE, PREARM_BIT_BATTERY,
    PREARM_BIT_ESTOP, PREARM_BIT_RC_FAILSAFE, PREARM_BIT_SAFETY, PREARM_BIT_THROTTLE,
};
pub use packets::{
    Am32DirectionJob, Am32DirectionRequest, BlackboxSample, CalCommand, CalEvent, DiagRecord,
    EskfToP1Anchor, ExtMagSample, GcsMissionState, GnssSnapshot, GuidedAttitudeCommand,
    ImuDecimPacket, LogDownloadJob, MissionSyncCmd, MotorTestCmd, RtControlInput,
};
pub use power_tone::{
    battery_voltage_range, power_lpf_step, power_raw_to_volts, tone_notes, PowerCalibration,
    PowerReadings, ToneNote, TonePattern, ADC_MAX_COUNTS, ADC_VREF_V, LPF_ALPHA,
    VDD_3V3_DIVIDER_SCALE, VDD_5V_DIVIDER_SCALE, VSERVO_DIVIDER_SCALE,
};
pub use snapshot::{cal_data_from_params, BoardHwSummary, RtSnapshot};
