//! Board independent fast (rate) and slow (estimation and navigation) flight loop kernels.

#[cfg(test)]
mod authority_tests;
mod decimation;
mod ekf_lanes;
mod fast_arm;
mod fast_cal;
mod fast_feedback;
mod fast_loop;
#[cfg(test)]
mod feedback_tests;
mod kernel_params;
mod slow_authority;
mod slow_loop;
mod slow_nav;
mod slow_sensors;
mod slow_telemetry;
#[cfg(test)]
mod tests;

pub use ekf_lanes::{EkfLanes, EKF_LANES};
pub use fast_feedback::{ERPM_NOTCH_MIN_HZ, ERPM_NOTCH_SLEW, ERPM_STALE_S, STALL_CONFIRM_S};
pub use fast_loop::{ArmStage, FastLoopInput, FastLoopKernel, FastLoopOutput};
pub use slow_authority::{ModeRequestError, OffboardTarget, SETPOINT_ENTRY_FRESH_US};
pub use slow_loop::{SlowLoopInput, SlowLoopKernel, SlowLoopOutput};
pub use slow_sensors::{
    AirspeedObservation, AuxObservations, OpticalFlowObservation, RangefinderObservation,
    SensorDelays,
};
