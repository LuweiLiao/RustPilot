//! 周期遥测、参数全表与日志分块的发送缓冲。
//!
//! 编码回调是同步的、链路写是异步的：先攒进缓冲再整块写出，不经过定长回复队列，
//! 队列满时的 `try_send` 会静默丢帧。

/// 容得下一个节拍的全部周期遥测帧。
const CAPACITY: usize = 2048;

pub(super) struct TxBatch {
    buf: [u8; CAPACITY],
    len: usize,
}

impl TxBatch {
    pub(super) const fn new() -> Self {
        Self {
            buf: [0; CAPACITY],
            len: 0,
        }
    }

    pub(super) fn clear(&mut self) {
        self.len = 0;
    }

    /// 追加一整帧；放不下时丢弃整帧，不发送半帧。
    pub(super) fn push(&mut self, frame: &[u8]) {
        if let Some(dst) = self.buf.get_mut(self.len..self.len + frame.len()) {
            dst.copy_from_slice(frame);
            self.len += frame.len();
        }
    }

    pub(super) fn as_bytes(&self) -> &[u8] {
        &self.buf[..self.len]
    }
}
