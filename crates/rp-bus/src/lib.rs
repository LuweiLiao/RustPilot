#![no_std]
#![forbid(unsafe_code)]

//! RustPilot 静态强类型内部数据总线（零堆分配版 uORB）。
//!
//! 职责：
//! - 统一单调微秒级时间戳 `TimestampUs`
//! - 带代数戳的 Topic 快照单元 `TopicCell<T>` 与双槽交换 `DoubleBuffer<T>`
//! - 固定容量保序队列 `EventRing<T, N>` / `SpscQueue<T, N>`
//! - 飞控核心强类型 Topic 消息定义（供录制与确定性回放共享）
//!
//! 并发模型：本 crate 禁用 `unsafe` 且不依赖外部库，因此所有写操作都要求
//! `&mut self`，由借用检查器在编译期保证读者看不到撕裂数据。跨中断/线程
//! 共享时，由持有方用临界区或互斥量包裹；这些类型本身不是无锁并发结构。

mod messages;
mod spsc;
mod topic;

#[cfg(test)]
mod tests;

pub use messages::*;
pub use spsc::{EventRing, SpscQueue};
pub use topic::{DoubleBuffer, TopicCell, TopicMeta};
