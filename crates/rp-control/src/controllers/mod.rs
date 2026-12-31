//! 单一职责：汇总并再导出内环控制器。

mod cascaded_pid;
mod so3_geometric;

pub use cascaded_pid::{CascadedPidController, DEFAULT_PID_D_LPF_HZ};
