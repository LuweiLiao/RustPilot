//! 单一职责：扫描日志目录，给出下一个 `NNNNNNNN.BIN` 顺序编号。

use super::{
    format_log_filename_83, parse_log_filename_83, AsyncBlockDevice512, BlockDevice512, Fat32Error,
    Fat32Volume, ATTR_DIRECTORY, ATTR_LONG_NAME, ATTR_LONG_NAME_MASK, ATTR_VOLUME_ID,
    DIR_ENTRIES_PER_SECTOR, DIR_ENTRY_SIZE, SECTOR_SIZE,
};

impl Fat32Volume {
    /// 扫描 `/APM/LOGS` 目录中已有的 `NNNNNNNN.BIN` 文件，返回下一个递增序号及对应 8.3 文件名。
    pub fn next_log_filename<D: BlockDevice512>(
        &self,
        dev: &mut D,
        logs_cluster: u32,
    ) -> Result<(u32, [u8; 11]), Fat32Error> {
        let mut max_num = 0u32;
        let mut cur = logs_cluster;
        let mut steps = 0u32;
        let mut sec = [0u8; SECTOR_SIZE];

        loop {
            if steps >= self.total_clusters {
                break;
            }
            steps += 1;
            let base_lba = self.cluster_to_lba(cur).ok_or(Fat32Error::Io)?;
            let mut hit_end = false;

            for s in 0..self.sectors_per_cluster as u32 {
                dev.read_sector(base_lba + s, &mut sec)
                    .map_err(|_| Fat32Error::Io)?;
                for i in 0..DIR_ENTRIES_PER_SECTOR {
                    let off = i * DIR_ENTRY_SIZE;
                    let first = sec[off];
                    if first == 0x00 {
                        hit_end = true;
                        break;
                    }
                    if first == 0xE5 {
                        continue;
                    }
                    let attr = sec[off + 11];
                    if (attr & ATTR_LONG_NAME_MASK) == ATTR_LONG_NAME
                        || (attr & ATTR_VOLUME_ID) != 0
                        || (attr & ATTR_DIRECTORY) != 0
                    {
                        continue;
                    }
                    let mut raw_name = [0u8; 11];
                    raw_name.copy_from_slice(&sec[off..off + 11]);
                    if let Some(n) = parse_log_filename_83(&raw_name) {
                        if n > max_num {
                            max_num = n;
                        }
                    }
                }
                if hit_end {
                    break;
                }
            }

            if hit_end {
                break;
            }
            let next = self.read_fat_entry(dev, cur)?;
            if !self.is_valid_next_cluster(next) {
                break;
            }
            cur = next;
        }

        if max_num >= 99_999_999 {
            return Err(Fat32Error::NoSpace);
        }
        let next_num = max_num + 1;
        Ok((next_num, format_log_filename_83(next_num)))
    }

    /// 异步扫描 `/APM/LOGS` 中已有 `NNNNNNNN.BIN`，返回下一个递增序号与 8.3 文件名
    pub async fn next_log_filename_async<D: AsyncBlockDevice512>(
        &self,
        dev: &mut D,
        logs_cluster: u32,
    ) -> Result<(u32, [u8; 11]), Fat32Error> {
        let mut max_num = 0u32;
        let mut cur = logs_cluster;
        let mut steps = 0u32;
        let mut sec = [0u8; SECTOR_SIZE];

        loop {
            if steps >= self.total_clusters {
                break;
            }
            steps += 1;
            let base_lba = self.cluster_to_lba(cur).ok_or(Fat32Error::Io)?;
            let mut hit_end = false;

            for s in 0..self.sectors_per_cluster as u32 {
                dev.read_sector(base_lba + s, &mut sec)
                    .await
                    .map_err(|_| Fat32Error::Io)?;
                for i in 0..DIR_ENTRIES_PER_SECTOR {
                    let off = i * DIR_ENTRY_SIZE;
                    let first = sec[off];
                    if first == 0x00 {
                        hit_end = true;
                        break;
                    }
                    if first == 0xE5 {
                        continue;
                    }
                    let attr = sec[off + 11];
                    if (attr & ATTR_LONG_NAME_MASK) == ATTR_LONG_NAME
                        || (attr & ATTR_VOLUME_ID) != 0
                        || (attr & ATTR_DIRECTORY) != 0
                    {
                        continue;
                    }
                    let mut raw_name = [0u8; 11];
                    raw_name.copy_from_slice(&sec[off..off + 11]);
                    if let Some(n) = parse_log_filename_83(&raw_name) {
                        if n > max_num {
                            max_num = n;
                        }
                    }
                }
                if hit_end {
                    break;
                }
            }

            if hit_end {
                break;
            }
            let next = self.read_fat_entry_async(dev, cur, &mut sec).await?;
            if !self.is_valid_next_cluster(next) {
                break;
            }
            cur = next;
        }

        if max_num >= 99_999_999 {
            return Err(Fat32Error::NoSpace);
        }
        let next_num = max_num + 1;
        Ok((next_num, format_log_filename_83(next_num)))
    }
}
