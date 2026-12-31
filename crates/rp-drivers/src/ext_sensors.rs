//! 向后兼容门面：保留 `ext_sensors::*` 旧模块路径。
//!
//! 实现位于 [`crate::mag`]、[`crate::airspeed`] 与 [`crate::esc`]。

pub use crate::airspeed::ms4525do;
pub use crate::esc::dshot;
pub use crate::mag::{ist8310, qmc5883l};
