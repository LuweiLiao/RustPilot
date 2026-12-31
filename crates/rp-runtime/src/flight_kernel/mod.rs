//! Board independent fast (rate) and slow (estimation and navigation) flight loop kernels.

mod decimation;
mod fast_arm;
mod fast_cal;
mod fast_loop;
mod slow_loop;
mod slow_sensors;
mod slow_telemetry;
#[cfg(test)]
mod tests;

pub use fast_loop::{ArmStage, FastLoopInput, FastLoopKernel, FastLoopOutput};
pub use slow_loop::{SlowLoopInput, SlowLoopKernel, SlowLoopOutput};
