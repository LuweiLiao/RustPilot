//! 单一职责：创建或覆写文件，返回可追加的文件句柄。

use super::{
    AsyncBlockDevice512, BlockDevice512, Fat32Error, Fat32FileHandle, Fat32Volume, FatName83,
    ATTR_ARCHIVE, ATTR_DIRECTORY, SECTOR_SIZE,
};

impl Fat32Volume {
    /// 在 `dir_cluster` 下创建或覆写文件 `name83`，写入初始字节切片 `data` 并返回可追加句柄。
    pub fn create_or_overwrite_file<D: BlockDevice512, N: FatName83>(
        &mut self,
        dev: &mut D,
        dir_cluster: u32,
        name83: N,
        data: &[u8],
    ) -> Result<Fat32FileHandle, Fat32Error> {
        let target = name83.to_83()?;
        let data_len_u32 = u32::try_from(data.len()).map_err(|_| Fat32Error::FileTooLarge)?;
        let scan = self.scan_dir(dev, dir_cluster, Some(&target))?;

        let (slot_lba, slot_off) = if let Some(loc) = scan.found {
            if (loc.attr & ATTR_DIRECTORY) != 0 {
                return Err(Fat32Error::AlreadyExists);
            }
            // 先释放旧文件簇链并将目录项重置为 0 字节，避免空间不足时出现悬空簇指针
            if loc.first_cluster >= 2 {
                self.free_cluster_chain(dev, loc.first_cluster)?;
            }
            self.write_dir_entry_at(dev, loc.lba, loc.offset, &target, ATTR_ARCHIVE, 0, 0)?;
            (loc.lba, loc.offset)
        } else {
            self.ensure_free_dir_slot(dev, scan)?
        };

        let mut first_cluster = 0u32;
        let mut prev_cluster = 0u32;
        let bytes_per_clus = self.bytes_per_cluster() as usize;

        if !data.is_empty() {
            let mut written = 0usize;
            let mut sec_buf = [0u8; SECTOR_SIZE];

            while written < data.len() {
                let clus = match self.alloc_cluster(dev) {
                    Ok(c) => c,
                    Err(err) => {
                        if first_cluster >= 2 {
                            let _ = self.free_cluster_chain(dev, first_cluster);
                        }
                        return Err(err);
                    }
                };
                if first_cluster == 0 {
                    first_cluster = clus;
                } else if let Err(err) = self.write_fat_entry(dev, prev_cluster, clus) {
                    let _ = self.free_cluster_chain(dev, first_cluster);
                    let _ = self.free_cluster_chain(dev, clus);
                    return Err(err);
                }
                prev_cluster = clus;

                let base_lba = self.cluster_to_lba(clus).ok_or(Fat32Error::Io)?;
                let chunk_end = (written + bytes_per_clus).min(data.len());
                let chunk = &data[written..chunk_end];

                for s in 0..self.sectors_per_cluster as usize {
                    let s_start = s * SECTOR_SIZE;
                    if s_start < chunk.len() {
                        let s_end = (s_start + SECTOR_SIZE).min(chunk.len());
                        let copy_len = s_end - s_start;
                        sec_buf.fill(0);
                        sec_buf[..copy_len].copy_from_slice(&chunk[s_start..s_end]);
                    } else {
                        sec_buf.fill(0);
                    }
                    dev.write_sector(base_lba + s as u32, &sec_buf)
                        .map_err(|_| Fat32Error::Io)?;
                }
                written = chunk_end;
            }
        }

        self.write_dir_entry_at(
            dev,
            slot_lba,
            slot_off,
            &target,
            ATTR_ARCHIVE,
            first_cluster,
            data_len_u32,
        )?;

        Ok(Fat32FileHandle {
            dir_entry_lba: slot_lba,
            dir_entry_offset: slot_off,
            first_cluster,
            current_cluster: prev_cluster,
            file_size: data_len_u32,
        })
    }

    /// 异步创建空文件（用于新建 `/APM/LOGS/NNNNNNNN.BIN` 黑匣子会话，不破坏卡上其他文件）
    pub async fn create_empty_file_async<D: AsyncBlockDevice512, N: FatName83>(
        &mut self,
        dev: &mut D,
        dir_cluster: u32,
        name83: N,
    ) -> Result<Fat32FileHandle, Fat32Error> {
        let target = name83.to_83()?;
        let scan = self.scan_dir_async(dev, dir_cluster, Some(&target)).await?;
        let (slot_lba, slot_off) = if let Some(loc) = scan.found {
            if (loc.attr & ATTR_DIRECTORY) != 0 {
                return Err(Fat32Error::AlreadyExists);
            }
            if loc.first_cluster >= 2 {
                self.free_cluster_chain_async(dev, loc.first_cluster)
                    .await?;
            }
            (loc.lba, loc.offset)
        } else {
            self.ensure_free_dir_slot_async(dev, scan).await?
        };

        self.write_dir_entry_at_async(dev, slot_lba, slot_off, &target, ATTR_ARCHIVE, 0, 0)
            .await?;

        Ok(Fat32FileHandle {
            dir_entry_lba: slot_lba,
            dir_entry_offset: slot_off,
            first_cluster: 0,
            current_cluster: 0,
            file_size: 0,
        })
    }
}
