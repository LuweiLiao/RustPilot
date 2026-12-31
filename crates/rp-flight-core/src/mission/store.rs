//! 固定容量航点任务存储与执行游标。

use super::commands::MAV_CMD_DO_JUMP;
use super::item::MissionItem;

/// 静态固定容量航点任务存储引擎（默认容量 `N = 64`，支持 MAVLink 上传协议与 `DO_JUMP` 循环执行）
#[derive(Clone, Debug)]
pub struct MissionStore<const N: usize = 64> {
    items: [MissionItem; N],
    present: [bool; N],
    jump_remaining: [i16; N],
    expected_count: u16,
    count: usize,
    current_idx: usize,
}

impl<const N: usize> Default for MissionStore<N> {
    fn default() -> Self {
        Self::new()
    }
}

impl<const N: usize> MissionStore<N> {
    pub fn new() -> Self {
        Self {
            items: [MissionItem::default(); N],
            present: [false; N],
            jump_remaining: [-1; N],
            expected_count: 0,
            count: 0,
            current_idx: 0,
        }
    }

    /// 清空全部任务条目并重置游标
    pub fn clear(&mut self) {
        self.present = [false; N];
        self.jump_remaining = [-1; N];
        self.expected_count = 0;
        self.count = 0;
        self.current_idx = 0;
    }

    /// 宣告任务总条数（对应 MAVLink `MISSION_COUNT`）；超出静态容量时返回 `false`
    pub fn set_expected_count(&mut self, count: u16) -> bool {
        if (count as usize) > N {
            return false;
        }
        self.clear();
        self.expected_count = count;
        true
    }

    /// 写入单条任务项（按 `item.seq` 索引存放）；若 `seq >= N` 返回 `false`
    pub fn set_item(&mut self, item: MissionItem) -> bool {
        let idx = item.seq as usize;
        if idx >= N {
            return false;
        }
        self.items[idx] = item;
        self.present[idx] = true;
        self.jump_remaining[idx] = if item.command == MAV_CMD_DO_JUMP {
            item.params[1] as i16
        } else {
            -1
        };
        if idx + 1 > self.count {
            self.count = idx + 1;
        }
        if self.expected_count < self.count as u16 {
            self.expected_count = self.count as u16;
        }
        if item.current {
            self.current_idx = idx;
        }
        true
    }

    /// 读取指定序号任务项
    pub fn get_item(&self, index: usize) -> Option<&MissionItem> {
        if index < self.count && self.present[index] {
            Some(&self.items[index])
        } else {
            None
        }
    }

    /// 读取当前正在执行的任务项
    pub fn current_item(&self) -> Option<&MissionItem> {
        self.get_item(self.current_idx)
    }

    /// 返回当前已存储的任务条数
    #[inline(always)]
    pub const fn len(&self) -> usize {
        self.count
    }

    #[inline(always)]
    pub const fn is_empty(&self) -> bool {
        self.count == 0
    }

    /// 检查 `0..expected_count` 全部航点是否接收完整
    pub fn is_complete(&self) -> bool {
        let exp = self.expected_count as usize;
        if exp == 0 || exp > N {
            return false;
        }
        self.present[..exp].iter().all(|&p| p)
    }

    #[inline(always)]
    pub const fn current_index(&self) -> usize {
        self.current_idx
    }

    /// 显式切换当前任务索引（如收到 `MISSION_SET_CURRENT`）
    pub fn set_current_index(&mut self, index: usize) -> bool {
        if index < self.count && self.present[index] {
            self.current_idx = index;
            true
        } else {
            false
        }
    }

    /// 重置任务执行游标至第 0 项，并恢复所有 `DO_JUMP` 重复计数器
    pub fn reset_to_start(&mut self) {
        self.current_idx = 0;
        for i in 0..self.count {
            if self.present[i] && self.items[i].command == MAV_CMD_DO_JUMP {
                self.jump_remaining[i] = self.items[i].params[1] as i16;
            }
        }
    }

    /// 推进到下一条可执行任务项（自动解析 `DO_JUMP` 循环跳转，防死循环）
    pub fn advance(&mut self) -> Option<&MissionItem> {
        if self.count == 0 || self.current_idx >= self.count {
            return None;
        }
        let mut next = self.current_idx + 1;
        let mut hops = 0usize;

        while next < self.count && hops < 8 {
            if !self.present[next] {
                next += 1;
                hops += 1;
                continue;
            }
            if self.items[next].command == MAV_CMD_DO_JUMP {
                let target_seq = self.items[next].params[0] as usize;
                let rem = self.jump_remaining[next];
                if target_seq < self.count && self.present[target_seq] && (rem > 0 || rem == -1) {
                    if rem > 0 {
                        self.jump_remaining[next] = rem - 1;
                    }
                    next = target_seq;
                    hops += 1;
                    continue;
                } else {
                    next += 1;
                    hops += 1;
                    continue;
                }
            }
            self.current_idx = next;
            return Some(&self.items[next]);
        }

        self.current_idx = self.count;
        None
    }
}
