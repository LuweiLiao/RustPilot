//! 单一职责：8.3 目录项的编码、扫描查找、空槽分配、写入与文件大小回写。

use super::{
    AsyncBlockDevice512, BlockDevice512, Fat32Error, Fat32FileHandle, Fat32Volume, ATTR_LONG_NAME,
    ATTR_LONG_NAME_MASK, ATTR_VOLUME_ID, DEFAULT_FAT_DATE, DEFAULT_FAT_TIME,
    DIR_ENTRIES_PER_SECTOR, DIR_ENTRY_SIZE, FAT32_MASK, SECTOR_SIZE,
};

#[derive(Copy, Clone, Debug)]
pub(super) struct DirEntryLoc {
    pub(super) lba: u32,
    pub(super) offset: u16,
    pub(super) attr: u8,
    pub(super) first_cluster: u32,
    pub(super) file_size: u32,
}

#[derive(Copy, Clone, Debug)]
pub(super) struct DirScanResult {
    pub(super) found: Option<DirEntryLoc>,
    pub(super) free_slot: Option<(u32, u16)>,
    pub(super) last_cluster: u32,
}

impl Fat32Volume {
    pub(super) fn scan_dir<D: BlockDevice512>(
        &self,
        dev: &mut D,
        dir_cluster: u32,
        target: Option<&[u8; 11]>,
    ) -> Result<DirScanResult, Fat32Error> {
        let mut cur = dir_cluster;
        let mut last_cluster = dir_cluster;
        let mut free_slot: Option<(u32, u16)> = None;
        let mut steps = 0u32;
        let mut sec = [0u8; SECTOR_SIZE];

        loop {
            if steps >= self.total_clusters {
                break;
            }
            steps += 1;
            last_cluster = cur;
            let base_lba = self.cluster_to_lba(cur).ok_or(Fat32Error::Io)?;

            for s in 0..self.sectors_per_cluster as u32 {
                let lba = base_lba + s;
                dev.read_sector(lba, &mut sec).map_err(|_| Fat32Error::Io)?;
                for i in 0..DIR_ENTRIES_PER_SECTOR {
                    let off = i * DIR_ENTRY_SIZE;
                    let first = sec[off];
                    if first == 0x00 {
                        if free_slot.is_none() {
                            free_slot = Some((lba, off as u16));
                        }
                        return Ok(DirScanResult {
                            found: None,
                            free_slot,
                            last_cluster,
                        });
                    }
                    if first == 0xE5 {
                        if free_slot.is_none() {
                            free_slot = Some((lba, off as u16));
                        }
                        continue;
                    }
                    let attr = sec[off + 11];
                    if (attr & ATTR_LONG_NAME_MASK) == ATTR_LONG_NAME
                        || (attr & ATTR_VOLUME_ID) != 0
                    {
                        continue;
                    }
                    if let Some(name) = target {
                        if &sec[off..off + 11] == name {
                            let hi = u16::from_le_bytes([sec[off + 20], sec[off + 21]]) as u32;
                            let lo = u16::from_le_bytes([sec[off + 26], sec[off + 27]]) as u32;
                            let file_size = u32::from_le_bytes([
                                sec[off + 28],
                                sec[off + 29],
                                sec[off + 30],
                                sec[off + 31],
                            ]);
                            return Ok(DirScanResult {
                                found: Some(DirEntryLoc {
                                    lba,
                                    offset: off as u16,
                                    attr,
                                    first_cluster: ((hi << 16) | lo) & FAT32_MASK,
                                    file_size,
                                }),
                                free_slot,
                                last_cluster,
                            });
                        }
                    }
                }
            }

            let next = self.read_fat_entry(dev, cur)?;
            if !self.is_valid_next_cluster(next) {
                break;
            }
            cur = next;
        }

        Ok(DirScanResult {
            found: None,
            free_slot,
            last_cluster,
        })
    }

    pub(super) fn ensure_free_dir_slot<D: BlockDevice512>(
        &mut self,
        dev: &mut D,
        scan: DirScanResult,
    ) -> Result<(u32, u16), Fat32Error> {
        if let Some(slot) = scan.free_slot {
            return Ok(slot);
        }
        let new_clus = self.alloc_cluster(dev)?;
        self.zero_cluster(dev, new_clus)?;
        self.write_fat_entry(dev, scan.last_cluster, new_clus)?;
        let lba = self.cluster_to_lba(new_clus).ok_or(Fat32Error::Io)?;
        Ok((lba, 0))
    }

    #[allow(clippy::too_many_arguments)]
    pub(super) fn write_dir_entry_at<D: BlockDevice512>(
        &self,
        dev: &mut D,
        lba: u32,
        offset: u16,
        name83: &[u8; 11],
        attr: u8,
        first_cluster: u32,
        file_size: u32,
    ) -> Result<(), Fat32Error> {
        let mut sec = [0u8; SECTOR_SIZE];
        dev.read_sector(lba, &mut sec).map_err(|_| Fat32Error::Io)?;
        let off = offset as usize;
        encode_dir_entry(
            &mut sec[off..off + DIR_ENTRY_SIZE],
            name83,
            attr,
            first_cluster,
            file_size,
        );
        dev.write_sector(lba, &sec).map_err(|_| Fat32Error::Io)
    }

    pub(super) fn update_file_dir_entry<D: BlockDevice512>(
        &self,
        dev: &mut D,
        file: &Fat32FileHandle,
    ) -> Result<(), Fat32Error> {
        let mut sec = [0u8; SECTOR_SIZE];
        dev.read_sector(file.dir_entry_lba, &mut sec)
            .map_err(|_| Fat32Error::Io)?;
        let off = file.dir_entry_offset as usize;
        let clus = file.first_cluster & FAT32_MASK;
        sec[off + 20..off + 22].copy_from_slice(&((clus >> 16) as u16).to_le_bytes());
        sec[off + 26..off + 28].copy_from_slice(&((clus & 0xFFFF) as u16).to_le_bytes());
        sec[off + 28..off + 32].copy_from_slice(&file.file_size.to_le_bytes());
        dev.write_sector(file.dir_entry_lba, &sec)
            .map_err(|_| Fat32Error::Io)
    }

    pub(super) async fn scan_dir_async<D: AsyncBlockDevice512>(
        &self,
        dev: &mut D,
        dir_cluster: u32,
        target: Option<&[u8; 11]>,
    ) -> Result<DirScanResult, Fat32Error> {
        let mut cur = dir_cluster;
        let mut last_cluster = dir_cluster;
        let mut free_slot: Option<(u32, u16)> = None;
        let mut steps = 0u32;
        let mut sec = [0u8; SECTOR_SIZE];

        loop {
            if steps >= self.total_clusters {
                break;
            }
            steps += 1;
            last_cluster = cur;
            let base_lba = self.cluster_to_lba(cur).ok_or(Fat32Error::Io)?;

            for s in 0..self.sectors_per_cluster as u32 {
                let lba = base_lba + s;
                dev.read_sector(lba, &mut sec)
                    .await
                    .map_err(|_| Fat32Error::Io)?;
                for i in 0..DIR_ENTRIES_PER_SECTOR {
                    let off = i * DIR_ENTRY_SIZE;
                    let first = sec[off];
                    if first == 0x00 {
                        if free_slot.is_none() {
                            free_slot = Some((lba, off as u16));
                        }
                        return Ok(DirScanResult {
                            found: None,
                            free_slot,
                            last_cluster,
                        });
                    }
                    if first == 0xE5 {
                        if free_slot.is_none() {
                            free_slot = Some((lba, off as u16));
                        }
                        continue;
                    }
                    let attr = sec[off + 11];
                    if (attr & ATTR_LONG_NAME_MASK) == ATTR_LONG_NAME
                        || (attr & ATTR_VOLUME_ID) != 0
                    {
                        continue;
                    }
                    if let Some(name) = target {
                        if &sec[off..off + 11] == name {
                            let hi = u16::from_le_bytes([sec[off + 20], sec[off + 21]]) as u32;
                            let lo = u16::from_le_bytes([sec[off + 26], sec[off + 27]]) as u32;
                            let file_size = u32::from_le_bytes([
                                sec[off + 28],
                                sec[off + 29],
                                sec[off + 30],
                                sec[off + 31],
                            ]);
                            return Ok(DirScanResult {
                                found: Some(DirEntryLoc {
                                    lba,
                                    offset: off as u16,
                                    attr,
                                    first_cluster: ((hi << 16) | lo) & FAT32_MASK,
                                    file_size,
                                }),
                                free_slot,
                                last_cluster,
                            });
                        }
                    }
                }
            }

            let next = self.read_fat_entry_async(dev, cur, &mut sec).await?;
            if !self.is_valid_next_cluster(next) {
                break;
            }
            cur = next;
        }

        Ok(DirScanResult {
            found: None,
            free_slot,
            last_cluster,
        })
    }

    pub(super) async fn ensure_free_dir_slot_async<D: AsyncBlockDevice512>(
        &mut self,
        dev: &mut D,
        scan: DirScanResult,
    ) -> Result<(u32, u16), Fat32Error> {
        if let Some(slot) = scan.free_slot {
            return Ok(slot);
        }
        let new_clus = self.alloc_cluster_async(dev).await?;
        self.zero_cluster_async(dev, new_clus).await?;
        self.write_fat_entry_async(dev, scan.last_cluster, new_clus)
            .await?;
        let lba = self.cluster_to_lba(new_clus).ok_or(Fat32Error::Io)?;
        Ok((lba, 0))
    }

    #[allow(clippy::too_many_arguments)]
    pub(super) async fn write_dir_entry_at_async<D: AsyncBlockDevice512>(
        &self,
        dev: &mut D,
        lba: u32,
        offset: u16,
        name83: &[u8; 11],
        attr: u8,
        first_cluster: u32,
        file_size: u32,
    ) -> Result<(), Fat32Error> {
        let mut sec = [0u8; SECTOR_SIZE];
        dev.read_sector(lba, &mut sec)
            .await
            .map_err(|_| Fat32Error::Io)?;
        let off = offset as usize;
        encode_dir_entry(
            &mut sec[off..off + DIR_ENTRY_SIZE],
            name83,
            attr,
            first_cluster,
            file_size,
        );
        dev.write_sector(lba, &sec)
            .await
            .map_err(|_| Fat32Error::Io)
    }

    /// 异步将当前文件句柄的 `first_cluster` 与 `file_size` 刷盘至父目录项
    pub async fn sync_file_async<D: AsyncBlockDevice512>(
        &self,
        dev: &mut D,
        file: &Fat32FileHandle,
    ) -> Result<(), Fat32Error> {
        let mut sec = [0u8; SECTOR_SIZE];
        dev.read_sector(file.dir_entry_lba, &mut sec)
            .await
            .map_err(|_| Fat32Error::Io)?;
        let off = file.dir_entry_offset as usize;
        let clus = file.first_cluster & FAT32_MASK;
        sec[off + 20..off + 22].copy_from_slice(&((clus >> 16) as u16).to_le_bytes());
        sec[off + 26..off + 28].copy_from_slice(&((clus & 0xFFFF) as u16).to_le_bytes());
        sec[off + 28..off + 32].copy_from_slice(&file.file_size.to_le_bytes());
        dev.write_sector(file.dir_entry_lba, &sec)
            .await
            .map_err(|_| Fat32Error::Io)
    }
}

pub(super) fn encode_dir_entry(
    slot: &mut [u8],
    name83: &[u8; 11],
    attr: u8,
    first_cluster: u32,
    file_size: u32,
) {
    slot.fill(0);
    slot[0..11].copy_from_slice(name83);
    slot[11] = attr;
    slot[14..16].copy_from_slice(&DEFAULT_FAT_TIME.to_le_bytes());
    slot[16..18].copy_from_slice(&DEFAULT_FAT_DATE.to_le_bytes());
    slot[18..20].copy_from_slice(&DEFAULT_FAT_DATE.to_le_bytes());
    let clus = first_cluster & FAT32_MASK;
    slot[20..22].copy_from_slice(&((clus >> 16) as u16).to_le_bytes());
    slot[22..24].copy_from_slice(&DEFAULT_FAT_TIME.to_le_bytes());
    slot[24..26].copy_from_slice(&DEFAULT_FAT_DATE.to_le_bytes());
    slot[26..28].copy_from_slice(&((clus & 0xFFFF) as u16).to_le_bytes());
    slot[28..32].copy_from_slice(&file_size.to_le_bytes());
}
