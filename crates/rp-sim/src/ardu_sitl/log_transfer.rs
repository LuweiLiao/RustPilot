//! 日志下载：经典 `LOG_REQUEST_*` / `LOG_DATA` 分块流与 MAVFTP。

use rp_ap_compat::mavlink_ardupilot::LogRequestData;
use rp_ap_compat::mavlink_ardupilot::{encode_log_data, encode_log_entry, LogEntryMsg};
use rp_ap_compat::mavlink_ext::MAV_SEVERITY_INFO;

use super::{ArduSitl, LogDownloadJob};

impl ArduSitl {
    pub(super) fn send_log_entry(&mut self) {
        let sys_id = self.sys_id();
        let entry = LogEntryMsg {
            time_utc: 0,
            size: self.blackbox.ram_used_bytes() as u32,
            id: 1,
            num_logs: 1,
            last_log_num: 1,
        };
        let mut pkt = [0u8; 280];
        let seq = self.next_seq();
        if let Some(n) = encode_log_entry(sys_id, 1, seq, &entry, &mut pkt) {
            self.queue_frame(&pkt[..n]);
        }
    }

    pub(super) fn start_log_download(&mut self, req: LogRequestData) {
        self.log_dl = LogDownloadJob {
            active: true,
            id: req.id,
            next_ofs: req.ofs,
            end_ofs: req.ofs.saturating_add(req.count),
        };
    }

    pub(super) fn erase_logs(&mut self) {
        self.blackbox
            .write_boot_header(&self.params, "RustPilot SITL Log Reset");
        self.push_statustext(MAV_SEVERITY_INFO, "Logs erased");
    }

    pub(super) fn end_log_download(&mut self) {
        self.log_dl.active = false;
    }

    pub(super) fn handle_ftp(&mut self, raw_frame: &[u8]) {
        let sys_id = self.sys_id();
        let mut pkt = [0u8; 280];
        let seq = self.next_seq();
        if let Some(n) = self.mavftp.handle_mavlink_frame_mut(
            &mut self.blackbox,
            sys_id,
            1,
            seq,
            raw_frame,
            &mut pkt,
        ) {
            self.queue_frame(&pkt[..n]);
        }
    }

    /// 经典 MAVLink LOG_DATA 分块下载（每次调度最多 8 块）
    pub(super) fn stream_log_chunks(&mut self, sys_id: u8) {
        let mut pkt = [0u8; 280];
        if self.log_dl.active {
            let mut chunks = [[0u8; 90]; 8];
            let mut chunk_ofs = [0u32; 8];
            let mut chunk_len = [0usize; 8];
            let mut chunk_cnt = 0usize;
            let data = self.blackbox.ram_bytes();
            let total = data.len() as u32;
            while chunk_cnt < 8 && self.log_dl.next_ofs < self.log_dl.end_ofs {
                if self.log_dl.next_ofs >= total {
                    chunk_ofs[chunk_cnt] = self.log_dl.next_ofs;
                    chunk_len[chunk_cnt] = 0;
                    chunk_cnt += 1;
                    self.log_dl.active = false;
                    break;
                }
                let rem_req = (self.log_dl.end_ofs - self.log_dl.next_ofs) as usize;
                let rem_buf = (total - self.log_dl.next_ofs) as usize;
                let n = rem_req.min(rem_buf).min(90);
                let s = self.log_dl.next_ofs as usize;
                chunks[chunk_cnt][..n].copy_from_slice(&data[s..s + n]);
                chunk_ofs[chunk_cnt] = self.log_dl.next_ofs;
                chunk_len[chunk_cnt] = n;
                chunk_cnt += 1;
                self.log_dl.next_ofs = self.log_dl.next_ofs.saturating_add(n as u32);
                if self.log_dl.next_ofs >= self.log_dl.end_ofs {
                    self.log_dl.active = false;
                }
            }
            let log_id = self.log_dl.id;
            for i in 0..chunk_cnt {
                let seq = self.next_seq();
                if let Some(n) = encode_log_data(
                    sys_id,
                    1,
                    seq,
                    log_id,
                    chunk_ofs[i],
                    &chunks[i][..chunk_len[i]],
                    &mut pkt,
                ) {
                    self.queue_frame(&pkt[..n]);
                }
            }
        }
    }
}
