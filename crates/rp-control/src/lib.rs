#![no_std]
#![forbid(unsafe_code)]

//! RustPilot 全机型统一控制管线：
//! `Guidance / Transition -> InnerLoopController -> ControlWrench -> ControlAllocator -> 16-ch Actuators`
//!
//! 本文件只声明模块并再导出公共 API。

pub mod allocators;
pub mod autotune;
mod contracts;
mod controllers;
pub mod filters;
pub mod se3_control;
#[cfg(test)]
mod tests;

pub use allocators::{
    AntennaTrackerAllocator, DriveMode, DynamicAllocator, FixedWingAllocator,
    HelicopterSwashplateAllocator, HexaXAllocator, MatrixAllocator, MatrixFrame, MotorGeometry,
    OctoXAllocator, PinvMode, QuadXAllocator, RoverBoatAllocator, ServoChannelConfig,
    ServoFunction, ServoFunctionMap, Submarine6DofAllocator, TiltTricopterAllocator,
    VtolQuadPlaneAllocator, VtolTiltrotorAllocator,
};
pub use autotune::{
    AutoTuneConfig, AutoTuneController, AutoTuneGains, AutoTuneOutput, AutoTuneState,
    TunedAxisGains,
};
pub use contracts::{
    apply_multicopter_idle_scaling, apply_multicopter_idle_scaling_with_ground_state,
    ActuatorFeedback, AllocationStatus, AttitudeControlMode, AttitudeRateSetpoint,
    ControlAllocator, ControlWrench, InnerLoopController, DEFAULT_MOT_SPIN_ARM,
    DEFAULT_MOT_SPIN_MIN,
};
pub use controllers::{CascadedPidController, DEFAULT_PID_D_LPF_HZ};
pub use filters::{
    motor_health_from_erpm, BiquadLpf, BiquadNotch, FftPeakTracker, HarmonicNotchBank, FFT_SIZE,
};
pub use se3_control::{DualQuatSe3Config, DualQuatSe3Controller, Pose6DSetpoint};
