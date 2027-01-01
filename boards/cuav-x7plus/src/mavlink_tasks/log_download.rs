//! 经典 MAVLink `LOG_DATA` 分块下载（Mission Planner "Download DataFlash Log Via Mavlink"）。

use rp_ap_compat::mavlink_ardupilot::encode_log_data;

use super::tx_batch::TxBatch;
use crate::board_state::{BLACKBOX, STORAGE};

/// 每个 50 ms 节拍至多推送的分块数（8×90 B = 720 B）。
const CHUNKS_PER_TICK: usize = 8;
const CHUNK_LEN: u32 = 90;

/// 把当前下载任务的下一批分块编码进 `batch`。读到日志末尾时回一个空分块并结束任务。
pub(super) async fn fill_log_data(sys_id: u8, seq: &mut u8, batch: &mut TxBatch) {
    if !STORAGE.log_dl_job.lock(|c| c.get()).active {
        return;
    }
    let bb = BLACKBOX.lock().await;
    // 拿到锁之后再读任务，避免覆盖等锁期间到达的新请求。
    let mut job = STORAGE.log_dl_job.lock(|c| c.get());
    if !job.active {
        return;
    }
    let data = bb.ram_bytes();
    let total = data.len() as u32;
    let mut frame = [0u8; 280];

    for _ in 0..CHUNKS_PER_TICK {
        if job.next_ofs >= job.end_ofs {
            break;
        }
        let n = (job.end_ofs - job.next_ofs)
            .min(total.saturating_sub(job.next_ofs))
            .min(CHUNK_LEN);
        let start = job.next_ofs.min(total) as usize;
        let chunk = &data[start..start + n as usize];
        if let Some(len) = encode_log_data(sys_id, 1, *seq, job.id, job.next_ofs, chunk, &mut frame)
        {
            *seq = seq.wrapping_add(1);
            batch.push(&frame[..len]);
        }
        job.next_ofs = job.next_ofs.saturating_add(n);
        if n == 0 || job.next_ofs >= job.end_ofs {
            job.active = false;
            break;
        }
    }
    STORAGE.log_dl_job.lock(|c| c.set(job));
}
