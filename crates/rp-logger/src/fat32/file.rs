//! 单一职责：文件句柄、流式顺序追加写与整文件读取。

use super::{
    AsyncBlockDevice512, BlockDevice512, Fat32Error, Fat32Volume, FatName83, ATTR_DIRECTORY,
    SECTOR_SIZE,
};

/// 已打开的可追加 FAT32 文件句柄（零堆分配）
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub struct Fat32FileHandle {
    pub(super) dir_entry_lba: u32,
    pub(super) dir_entry_offset: u16,
    pub(super) first_cluster: u32,
    pub(super) current_cluster: u32,
    pub(super) file_size: u32,
}

impl Fat32FileHandle {
    pub const fn first_cluster(&self) -> u32 {
        self.first_cluster
    }

    pub const fn current_cluster(&self) -> u32 {
        self.current_cluster
    }

    pub const fn file_size(&self) -> u32 {
        self.file_size
    }

    pub const fn dir_entry_lba(&self) -> u32 {
        self.dir_entry_lba
    }
}

impl Fat32Volume {
    /// 向已打开文件追加一个完整的 512 字节扇区（自动跨越簇边界并更新目录项 `file_size`）
    pub fn append_sector<D: BlockDevice512>(
        &mut self,
        dev: &mut D,
        file: &mut Fat32FileHandle,
        sector: &[u8; 512],
    ) -> Result<(), Fat32Error> {
        self.append_bytes(dev, file, sector)
    }

    /// 向已打开文件追加任意长度字节（扇区对齐时走零读直写快路径，自动跨簇分配并刷新目录项）
    pub fn append_bytes<D: BlockDevice512>(
        &mut self,
        dev: &mut D,
        file: &mut Fat32FileHandle,
        data: &[u8],
    ) -> Result<(), Fat32Error> {
        if data.is_empty() {
            return Ok(());
        }
        let add_len = u32::try_from(data.len()).map_err(|_| Fat32Error::FileTooLarge)?;
        if file.file_size.checked_add(add_len).is_none() {
            return Err(Fat32Error::FileTooLarge);
        }

        let bytes_per_clus = self.bytes_per_cluster();
        let mut pos = 0usize;
        let mut sec_buf = [0u8; SECTOR_SIZE];
        let mut write_err: Option<Fat32Error> = None;

        while pos < data.len() {
            let offset_in_clus = file.file_size % bytes_per_clus;
            if file.first_cluster == 0 || offset_in_clus == 0 {
                let new_clus = match self.alloc_cluster(dev) {
                    Ok(c) => c,
                    Err(e) => {
                        write_err = Some(e);
                        break;
                    }
                };
                if file.first_cluster == 0 {
                    file.first_cluster = new_clus;
                    file.current_cluster = new_clus;
                } else {
                    if let Err(e) = self.write_fat_entry(dev, file.current_cluster, new_clus) {
                        let _ = self.free_cluster_chain(dev, new_clus);
                        write_err = Some(e);
                        break;
                    }
                    file.current_cluster = new_clus;
                }
            }

            let base_lba = match self.cluster_to_lba(file.current_cluster) {
                Some(l) => l,
                None => {
                    write_err = Some(Fat32Error::Io);
                    break;
                }
            };
            let sec_in_clus = (file.file_size % bytes_per_clus) / (SECTOR_SIZE as u32);
            let off_in_sec = (file.file_size % (SECTOR_SIZE as u32)) as usize;
            let lba = base_lba + sec_in_clus;
            let take = (SECTOR_SIZE - off_in_sec).min(data.len() - pos);

            if off_in_sec == 0 && take == SECTOR_SIZE {
                // 512 字节整扇区对齐快路径：免去读-改-写，直接刷盘
                sec_buf.copy_from_slice(&data[pos..pos + SECTOR_SIZE]);
                if dev.write_sector(lba, &sec_buf).is_err() {
                    write_err = Some(Fat32Error::Io);
                    break;
                }
            } else {
                if off_in_sec == 0 {
                    sec_buf.fill(0);
                } else if dev.read_sector(lba, &mut sec_buf).is_err() {
                    write_err = Some(Fat32Error::Io);
                    break;
                }
                sec_buf[off_in_sec..off_in_sec + take].copy_from_slice(&data[pos..pos + take]);
                if dev.write_sector(lba, &sec_buf).is_err() {
                    write_err = Some(Fat32Error::Io);
                    break;
                }
            }

            file.file_size += take as u32;
            pos += take;
        }

        // 无论是否中途出错，均同步目录项与实际已落盘大小，保持文件系统一致性
        self.update_file_dir_entry(dev, file)?;
        match write_err {
            Some(err) => Err(err),
            None => Ok(()),
        }
    }

    /// 读取 `dir_cluster` 下文件 `name83` 的全部内容至 `dst`，返回实际文件字节数。
    ///
    /// 若 `dst.len() < file_size`，返回 `Err(Fat32Error::FileTooLarge)`。
    pub fn read_file<D: BlockDevice512, N: FatName83>(
        &self,
        dev: &mut D,
        dir_cluster: u32,
        name83: N,
        dst: &mut [u8],
    ) -> Result<usize, Fat32Error> {
        let target = name83.to_83()?;
        let scan = self.scan_dir(dev, dir_cluster, Some(&target))?;
        let loc = scan.found.ok_or(Fat32Error::NotFound)?;
        if (loc.attr & ATTR_DIRECTORY) != 0 {
            return Err(Fat32Error::NotFound);
        }

        let file_size = loc.file_size as usize;
        if file_size == 0 {
            return Ok(0);
        }
        if file_size > dst.len() {
            return Err(Fat32Error::FileTooLarge);
        }

        let mut cur = loc.first_cluster;
        let mut copied = 0usize;
        let mut steps = 0u32;
        let mut sec_buf = [0u8; SECTOR_SIZE];

        while copied < file_size {
            if steps >= self.total_clusters {
                return Err(Fat32Error::Io);
            }
            steps += 1;
            let base_lba = self.cluster_to_lba(cur).ok_or(Fat32Error::Io)?;
            for s in 0..self.sectors_per_cluster as u32 {
                if copied >= file_size {
                    break;
                }
                dev.read_sector(base_lba + s, &mut sec_buf)
                    .map_err(|_| Fat32Error::Io)?;
                let n = (file_size - copied).min(SECTOR_SIZE);
                dst[copied..copied + n].copy_from_slice(&sec_buf[..n]);
                copied += n;
            }
            if copied >= file_size {
                break;
            }
            let next = self.read_fat_entry(dev, cur)?;
            if !self.is_valid_next_cluster(next) {
                return Err(Fat32Error::Io);
            }
            cur = next;
        }

        Ok(file_size)
    }

    /// 异步追加一个 512 字节对齐扇区至已打开的日志句柄：
    /// - 首次分配首簇或跨簇时自动更新双份 FAT；
    /// - 首次写入或 `flush_dir == true` 时同步刷新目录项中的 `first_cluster` 与 `file_size`（减少目录扇区擦写磨损）。
    pub async fn append_sector_async<D: AsyncBlockDevice512>(
        &mut self,
        dev: &mut D,
        file: &mut Fat32FileHandle,
        sector: &[u8; 512],
        flush_dir: bool,
    ) -> Result<(), Fat32Error> {
        if !file.file_size.is_multiple_of(SECTOR_SIZE as u32) {
            return Err(Fat32Error::Io);
        }
        if file.file_size.checked_add(SECTOR_SIZE as u32).is_none() {
            return Err(Fat32Error::FileTooLarge);
        }

        let bytes_per_clus = self.bytes_per_cluster();
        let offset_in_clus = file.file_size % bytes_per_clus;
        let mut allocated_first = false;

        if file.first_cluster == 0 || offset_in_clus == 0 {
            let new_clus = self.alloc_cluster_async(dev).await?;
            if file.first_cluster == 0 {
                file.first_cluster = new_clus;
                file.current_cluster = new_clus;
                allocated_first = true;
            } else {
                if let Err(e) = self
                    .write_fat_entry_async(dev, file.current_cluster, new_clus)
                    .await
                {
                    let _ = self.free_cluster_chain_async(dev, new_clus).await;
                    return Err(e);
                }
                file.current_cluster = new_clus;
            }
        }

        let base_lba = self
            .cluster_to_lba(file.current_cluster)
            .ok_or(Fat32Error::Io)?;
        let sec_in_clus = (file.file_size % bytes_per_clus) / (SECTOR_SIZE as u32);
        dev.write_sector(base_lba + sec_in_clus, sector)
            .await
            .map_err(|_| Fat32Error::Io)?;
        file.file_size += SECTOR_SIZE as u32;

        if allocated_first || flush_dir {
            self.sync_file_async(dev, file).await?;
        }
        Ok(())
    }

    /// 异步读取 `dir_cluster` 下文件 `name83` 全部内容至 `dst`（用于启动加载 `/APM/SCRIPTS/MAIN.WSM` 或回读自检）
    pub async fn read_file_async<D: AsyncBlockDevice512, N: FatName83>(
        &self,
        dev: &mut D,
        dir_cluster: u32,
        name83: N,
        dst: &mut [u8],
    ) -> Result<usize, Fat32Error> {
        let target = name83.to_83()?;
        let scan = self.scan_dir_async(dev, dir_cluster, Some(&target)).await?;
        let loc = scan.found.ok_or(Fat32Error::NotFound)?;
        if (loc.attr & ATTR_DIRECTORY) != 0 {
            return Err(Fat32Error::NotFound);
        }

        let file_size = loc.file_size as usize;
        if file_size == 0 {
            return Ok(0);
        }
        if file_size > dst.len() {
            return Err(Fat32Error::FileTooLarge);
        }

        let mut cur = loc.first_cluster;
        let mut copied = 0usize;
        let mut steps = 0u32;
        let mut sec_buf = [0u8; SECTOR_SIZE];

        while copied < file_size {
            if steps >= self.total_clusters {
                return Err(Fat32Error::Io);
            }
            steps += 1;
            let base_lba = self.cluster_to_lba(cur).ok_or(Fat32Error::Io)?;
            for s in 0..self.sectors_per_cluster as u32 {
                if copied >= file_size {
                    break;
                }
                dev.read_sector(base_lba + s, &mut sec_buf)
                    .await
                    .map_err(|_| Fat32Error::Io)?;
                let n = (file_size - copied).min(SECTOR_SIZE);
                dst[copied..copied + n].copy_from_slice(&sec_buf[..n]);
                copied += n;
            }
            if copied >= file_size {
                break;
            }
            let next = self.read_fat_entry_async(dev, cur, &mut sec_buf).await?;
            if !self.is_valid_next_cluster(next) {
                return Err(Fat32Error::Io);
            }
            cur = next;
        }

        Ok(file_size)
    }
}
