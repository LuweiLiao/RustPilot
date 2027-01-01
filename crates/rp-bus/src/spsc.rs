//! 固定容量无堆分配队列。写入与读取都要求 `&mut self`。

/// 固定容量无堆分配环形缓冲区（适用于单核顺序调度或通道封装）
#[derive(Clone, Debug)]
pub struct EventRing<T: Copy + Default, const N: usize> {
    buf: [T; N],
    head: usize,
    tail: usize,
    len: usize,
    dropped: u32,
}

impl<T: Copy + Default, const N: usize> EventRing<T, N> {
    pub fn new() -> Self {
        Self {
            buf: [T::default(); N],
            head: 0,
            tail: 0,
            len: 0,
            dropped: 0,
        }
    }

    #[inline]
    pub fn push(&mut self, item: T) -> bool {
        if N == 0 || self.len == N {
            self.dropped = self.dropped.saturating_add(1);
            return false;
        }
        self.buf[self.head] = item;
        self.head = (self.head + 1) % N;
        self.len += 1;
        true
    }

    #[inline]
    pub fn pop(&mut self) -> Option<T> {
        if self.len == 0 {
            return None;
        }
        let item = self.buf[self.tail];
        self.tail = (self.tail + 1) % N;
        self.len -= 1;
        Some(item)
    }

    #[inline]
    pub const fn len(&self) -> usize {
        self.len
    }

    #[inline]
    pub const fn is_empty(&self) -> bool {
        self.len == 0
    }

    #[inline]
    pub const fn dropped_count(&self) -> u32 {
        self.dropped
    }
}

impl<T: Copy + Default, const N: usize> Default for EventRing<T, N> {
    fn default() -> Self {
        Self::new()
    }
}

/// 单生产者单消费者语义的有界队列：满时拒收新元素并计数。
#[derive(Clone, Debug)]
pub struct SpscQueue<T: Copy + Default, const N: usize> {
    ring: EventRing<T, N>,
    high_water: usize,
}

impl<T: Copy + Default, const N: usize> SpscQueue<T, N> {
    pub fn new() -> Self {
        Self {
            ring: EventRing::new(),
            high_water: 0,
        }
    }

    /// 队列满时把元素原样退回
    pub fn try_push(&mut self, item: T) -> Result<(), T> {
        if !self.ring.push(item) {
            return Err(item);
        }
        self.high_water = self.high_water.max(self.ring.len());
        Ok(())
    }

    pub fn try_pop(&mut self) -> Option<T> {
        self.ring.pop()
    }

    /// 清空队列，只返回最新的一个元素
    pub fn drain_latest(&mut self) -> Option<T> {
        let mut latest = None;
        while let Some(item) = self.ring.pop() {
            latest = Some(item);
        }
        latest
    }

    pub const fn len(&self) -> usize {
        self.ring.len()
    }

    pub const fn is_empty(&self) -> bool {
        self.ring.is_empty()
    }

    /// 因队列满被拒收的元素总数
    pub const fn dropped_count(&self) -> u32 {
        self.ring.dropped_count()
    }

    /// 历史最大占用深度
    pub const fn high_water_mark(&self) -> usize {
        self.high_water
    }
}

impl<T: Copy + Default, const N: usize> Default for SpscQueue<T, N> {
    fn default() -> Self {
        Self::new()
    }
}
