//! 单一职责：SD 卡 `.bin` 日志目录枚举与按任意偏移分块读取（MAVLink 日志下载用）。

use super::{
    parse_log_filename_83, AsyncBlockDevice512, BlockDevice512, Fat32Error, Fat32Volume,
    ATTR_DIRECTORY, ATTR_LONG_NAME, ATTR_LONG_NAME_MASK, ATTR_VOLUME_ID, DIR_ENTRY_SIZE,
    FAT32_MASK, FAT_ENTRIES_PER_SECTOR, SECTOR_SIZE,
};

/// 一个 `NNNNNNNN.BIN` 日志文件
#[derive(Copy, Clone, Debug, Default, PartialEq, Eq)]
pub struct LogFileEntry {
    /// 文件名中的序号
    pub number: u32,
    pub name83: [u8; 11],
    pub first_cluster: u32,
    pub file_size: u32,
}

/// 处理一个目录扇区；返回 `true` 表示遇到目录结束标记
fn collect_sector(sec: &[u8; SECTOR_SIZE], out: &mut [LogFileEntry], len: &mut usize) -> bool {
    for raw in sec.chunks_exact(DIR_ENTRY_SIZE) {
        match raw[0] {
            0x00 => return true,
            0xE5 => continue,
            _ => {}
        }
        let attr = raw[11];
        if (attr & ATTR_LONG_NAME_MASK) == ATTR_LONG_NAME
            || (attr & (ATTR_VOLUME_ID | ATTR_DIRECTORY)) != 0
        {
            continue;
        }
        let mut name83 = [0u8; 11];
        name83.copy_from_slice(&raw[..11]);
        let Some(number) = parse_log_filename_83(&name83) else {
            continue;
        };
        let hi = u32::from(u16::from_le_bytes([raw[20], raw[21]]));
        let lo = u32::from(u16::from_le_bytes([raw[26], raw[27]]));
        insert_sorted(
            out,
            len,
            LogFileEntry {
                number,
                name83,
                first_cluster: ((hi << 16) | lo) & FAT32_MASK,
                file_size: u32::from_le_bytes([raw[28], raw[29], raw[30], raw[31]]),
            },
        );
    }
    false
}

/// 按序号升序插入；`out` 已满时淘汰序号最小（最旧）的一项
fn insert_sorted(out: &mut [LogFileEntry], len: &mut usize, entry: LogFileEntry) {
    let pos = out[..*len].partition_point(|e| e.number < entry.number);
    if *len < out.len() {
        out.copy_within(pos..*len, pos + 1);
        out[pos] = entry;
        *len += 1;
    } else if pos > 0 {
        out.copy_within(1..pos, 0);
        out[pos - 1] = entry;
    }
}

fn fat_slot(cluster: u32) -> (u32, usize) {
    (
        cluster / FAT_ENTRIES_PER_SECTOR,
        (cluster % FAT_ENTRIES_PER_SECTOR) as usize * 4,
    )
}

fn fat_value(sec: &[u8; SECTOR_SIZE], off: usize) -> u32 {
    u32::from_le_bytes([sec[off], sec[off + 1], sec[off + 2], sec[off + 3]]) & FAT32_MASK
}

/// 沿簇链前进时缓存最近一个 FAT 扇区，避免大文件定位时逐簇重读
struct FatCursor {
    sector: Option<u32>,
    buf: [u8; SECTOR_SIZE],
}

impl FatCursor {
    const fn new() -> Self {
        Self {
            sector: None,
            buf: [0; SECTOR_SIZE],
        }
    }
}

/// 一次分块读取的范围
struct ChunkPlan {
    skip_clusters: u32,
    offset_in_cluster: u32,
    len: usize,
}

impl Fat32Volume {
    fn plan_chunk(&self, file_size: u32, offset: u32, dst_len: usize) -> Option<ChunkPlan> {
        let remain = file_size.checked_sub(offset)?;
        let len = dst_len.min(remain as usize);
        (len > 0).then(|| ChunkPlan {
            skip_clusters: offset / self.bytes_per_cluster(),
            offset_in_cluster: offset % self.bytes_per_cluster(),
            len,
        })
    }

    fn check_next(&self, next: u32) -> Result<u32, Fat32Error> {
        // 文件长度要求还有数据，簇链提前结束即为损坏
        if self.is_valid_next_cluster(next) {
            Ok(next)
        } else {
            Err(Fat32Error::Io)
        }
    }

    fn next_in_chain<D: BlockDevice512>(
        &self,
        dev: &mut D,
        fat: &mut FatCursor,
        cluster: u32,
    ) -> Result<u32, Fat32Error> {
        let (rel, off) = fat_slot(cluster);
        if fat.sector != Some(rel) {
            dev.read_sector(self.fat_start_lba + rel, &mut fat.buf)
                .map_err(|_| Fat32Error::Io)?;
            fat.sector = Some(rel);
        }
        self.check_next(fat_value(&fat.buf, off))
    }

    async fn next_in_chain_async<D: AsyncBlockDevice512>(
        &self,
        dev: &mut D,
        fat: &mut FatCursor,
        cluster: u32,
    ) -> Result<u32, Fat32Error> {
        let (rel, off) = fat_slot(cluster);
        if fat.sector != Some(rel) {
            dev.read_sector(self.fat_start_lba + rel, &mut fat.buf)
                .await
                .map_err(|_| Fat32Error::Io)?;
            fat.sector = Some(rel);
        }
        self.check_next(fat_value(&fat.buf, off))
    }

    /// 枚举 `dir_cluster` 下的日志文件，按序号升序写入 `out` 并返回写入条数。
    /// 文件多于 `out.len()` 时保留序号最大的那些。
    pub fn list_log_files<D: BlockDevice512>(
        &self,
        dev: &mut D,
        dir_cluster: u32,
        out: &mut [LogFileEntry],
    ) -> Result<usize, Fat32Error> {
        let mut len = 0;
        let mut cur = dir_cluster;
        let mut sec = [0u8; SECTOR_SIZE];
        for _ in 0..self.total_clusters {
            let base = self.cluster_to_lba(cur).ok_or(Fat32Error::Io)?;
            for s in 0..u32::from(self.sectors_per_cluster) {
                dev.read_sector(base + s, &mut sec)
                    .map_err(|_| Fat32Error::Io)?;
                if collect_sector(&sec, out, &mut len) {
                    return Ok(len);
                }
            }
            let next = self.read_fat_entry(dev, cur)?;
            if !self.is_valid_next_cluster(next) {
                break;
            }
            cur = next;
        }
        Ok(len)
    }

    /// [`Self::list_log_files`] 的异步版本
    pub async fn list_log_files_async<D: AsyncBlockDevice512>(
        &self,
        dev: &mut D,
        dir_cluster: u32,
        out: &mut [LogFileEntry],
    ) -> Result<usize, Fat32Error> {
        let mut len = 0;
        let mut cur = dir_cluster;
        let mut sec = [0u8; SECTOR_SIZE];
        for _ in 0..self.total_clusters {
            let base = self.cluster_to_lba(cur).ok_or(Fat32Error::Io)?;
            for s in 0..u32::from(self.sectors_per_cluster) {
                dev.read_sector(base + s, &mut sec)
                    .await
                    .map_err(|_| Fat32Error::Io)?;
                if collect_sector(&sec, out, &mut len) {
                    return Ok(len);
                }
            }
            let next = self.read_fat_entry_async(dev, cur, &mut sec).await?;
            if !self.is_valid_next_cluster(next) {
                break;
            }
            cur = next;
        }
        Ok(len)
    }

    /// 从 `offset` 起读取至多 `dst.len()` 字节，返回实际字节数（到达文件尾返回 0）
    pub fn read_file_chunk<D: BlockDevice512>(
        &self,
        dev: &mut D,
        first_cluster: u32,
        file_size: u32,
        offset: u32,
        dst: &mut [u8],
    ) -> Result<usize, Fat32Error> {
        let Some(plan) = self.plan_chunk(file_size, offset, dst.len()) else {
            return Ok(0);
        };
        let mut fat = FatCursor::new();
        let mut cluster = first_cluster;
        for _ in 0..plan.skip_clusters {
            cluster = self.next_in_chain(dev, &mut fat, cluster)?;
        }
        let mut in_cluster = plan.offset_in_cluster;
        let mut done = 0;
        let mut sec = [0u8; SECTOR_SIZE];
        while done < plan.len {
            if in_cluster == self.bytes_per_cluster() {
                cluster = self.next_in_chain(dev, &mut fat, cluster)?;
                in_cluster = 0;
            }
            let base = self.cluster_to_lba(cluster).ok_or(Fat32Error::Io)?;
            dev.read_sector(base + in_cluster / SECTOR_SIZE as u32, &mut sec)
                .map_err(|_| Fat32Error::Io)?;
            let start = in_cluster as usize % SECTOR_SIZE;
            let n = (SECTOR_SIZE - start).min(plan.len - done);
            dst[done..done + n].copy_from_slice(&sec[start..start + n]);
            done += n;
            in_cluster += n as u32;
        }
        Ok(done)
    }

    /// [`Self::read_file_chunk`] 的异步版本
    pub async fn read_file_chunk_async<D: AsyncBlockDevice512>(
        &self,
        dev: &mut D,
        first_cluster: u32,
        file_size: u32,
        offset: u32,
        dst: &mut [u8],
    ) -> Result<usize, Fat32Error> {
        let Some(plan) = self.plan_chunk(file_size, offset, dst.len()) else {
            return Ok(0);
        };
        let mut fat = FatCursor::new();
        let mut cluster = first_cluster;
        for _ in 0..plan.skip_clusters {
            cluster = self.next_in_chain_async(dev, &mut fat, cluster).await?;
        }
        let mut in_cluster = plan.offset_in_cluster;
        let mut done = 0;
        let mut sec = [0u8; SECTOR_SIZE];
        while done < plan.len {
            if in_cluster == self.bytes_per_cluster() {
                cluster = self.next_in_chain_async(dev, &mut fat, cluster).await?;
                in_cluster = 0;
            }
            let base = self.cluster_to_lba(cluster).ok_or(Fat32Error::Io)?;
            dev.read_sector(base + in_cluster / SECTOR_SIZE as u32, &mut sec)
                .await
                .map_err(|_| Fat32Error::Io)?;
            let start = in_cluster as usize % SECTOR_SIZE;
            let n = (SECTOR_SIZE - start).min(plan.len - done);
            dst[done..done + n].copy_from_slice(&sec[start..start + n]);
            done += n;
            in_cluster += n as u32;
        }
        Ok(done)
    }
}
