//! Topic 快照：单写者、多读者，以代数（generation）区分新旧数据。

use crate::TimestampUs;

/// 最近一次发布的元数据
#[derive(Copy, Clone, Debug, Default, PartialEq, Eq)]
pub struct TopicMeta {
    /// 每次发布加一；回绕时跳过 0，0 只表示“从未发布”
    pub generation: u32,
    pub last_pub_us: TimestampUs,
    /// 累计发布次数（饱和计数）
    pub publish_count: u32,
}

/// 带代数戳的最新值单元。
///
/// `publish` 独占借用、读取共享借用，所以单写者/多读者由编译器强制。
#[derive(Clone, Debug)]
pub struct TopicCell<T: Copy> {
    value: Option<T>,
    meta: TopicMeta,
}

impl<T: Copy> TopicCell<T> {
    pub const fn new() -> Self {
        Self {
            value: None,
            meta: TopicMeta {
                generation: 0,
                last_pub_us: TimestampUs(0),
                publish_count: 0,
            },
        }
    }

    /// 发布新值，返回本次的代数
    pub fn publish(&mut self, val: T, now_us: TimestampUs) -> u32 {
        self.value = Some(val);
        self.meta.generation = self.meta.generation.checked_add(1).unwrap_or(1);
        self.meta.last_pub_us = now_us;
        self.meta.publish_count = self.meta.publish_count.saturating_add(1);
        self.meta.generation
    }

    pub fn read(&self) -> Option<(T, TopicMeta)> {
        self.value.map(|v| (v, self.meta))
    }

    /// 仅当代数与 `last_gen` 不同时返回数据，并更新 `last_gen`（初值用 0）
    pub fn read_if_newer(&self, last_gen: &mut u32) -> Option<(T, TimestampUs)> {
        let value = self.value?;
        if self.meta.generation == *last_gen {
            return None;
        }
        *last_gen = self.meta.generation;
        Some((value, self.meta.last_pub_us))
    }

    /// 距最近一次发布的微秒数；从未发布时为 `u64::MAX`
    pub fn age_us(&self, now_us: TimestampUs) -> u64 {
        match self.value {
            Some(_) => now_us.saturating_sub(self.meta.last_pub_us),
            None => u64::MAX,
        }
    }

    /// 从未发布，或数据年龄超过 `max_age_us`
    pub fn is_stale(&self, now_us: TimestampUs, max_age_us: u64) -> bool {
        self.value.is_none() || self.age_us(now_us) > max_age_us
    }
}

impl<T: Copy> Default for TopicCell<T> {
    fn default() -> Self {
        Self::new()
    }
}

/// 双槽乒乓缓冲：写者在后台槽分步组装，`swap` 之后读者才能看到。
#[derive(Clone, Debug)]
pub struct DoubleBuffer<T: Copy> {
    slots: [T; 2],
    front: usize,
}

impl<T: Copy> DoubleBuffer<T> {
    pub const fn new(initial: T) -> Self {
        Self {
            slots: [initial; 2],
            front: 0,
        }
    }

    /// 当前对读者可见的快照
    pub fn read(&self) -> T {
        self.slots[self.front]
    }

    /// 后台槽；内容是更早的旧值，调用方应在 `swap` 前写全需要的字段
    pub fn back_mut(&mut self) -> &mut T {
        &mut self.slots[self.front ^ 1]
    }

    /// 把后台槽切换为可见快照
    pub fn swap(&mut self) {
        self.front ^= 1;
    }

    /// 整体写入后台槽并立即切换
    pub fn publish(&mut self, val: T) {
        *self.back_mut() = val;
        self.swap();
    }
}
