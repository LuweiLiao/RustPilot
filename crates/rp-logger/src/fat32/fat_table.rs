//! 单一职责：FAT 表项读写、簇链分配 / 链接 / 释放与数据簇清零（含 内存中空闲簇提示的维护）。

use super::{
    AsyncBlockDevice512, BlockDevice512, Fat32Error, Fat32Volume, FAT32_EOC, FAT32_EOC_MIN,
    FAT32_MASK, FAT_ENTRIES_PER_SECTOR, SECTOR_SIZE,
};

impl Fat32Volume {
    #[inline]
    pub(super) fn is_valid_next_cluster(&self, next: u32) -> bool {
        let upper = FAT32_EOC_MIN.min(2u32.saturating_add(self.total_clusters));
        (2..upper).contains(&next)
    }

    pub(super) fn read_fat_entry<D: BlockDevice512>(
        &self,
        dev: &mut D,
        cluster: u32,
    ) -> Result<u32, Fat32Error> {
        let fat_sector = self.fat_start_lba + (cluster / FAT_ENTRIES_PER_SECTOR);
        let offset = ((cluster % FAT_ENTRIES_PER_SECTOR) as usize) * 4;
        let mut sec = [0u8; SECTOR_SIZE];
        dev.read_sector(fat_sector, &mut sec)
            .map_err(|_| Fat32Error::Io)?;
        let raw = u32::from_le_bytes([
            sec[offset],
            sec[offset + 1],
            sec[offset + 2],
            sec[offset + 3],
        ]);
        Ok(raw & FAT32_MASK)
    }

    pub(super) fn write_fat_entry<D: BlockDevice512>(
        &self,
        dev: &mut D,
        cluster: u32,
        value: u32,
    ) -> Result<(), Fat32Error> {
        let sector_rel = cluster / FAT_ENTRIES_PER_SECTOR;
        let offset = ((cluster % FAT_ENTRIES_PER_SECTOR) as usize) * 4;
        let mut sec = [0u8; SECTOR_SIZE];

        for fat_idx in 0..self.num_fats as u32 {
            let lba = self.fat_start_lba + fat_idx * self.fat_size_sectors + sector_rel;
            dev.read_sector(lba, &mut sec).map_err(|_| Fat32Error::Io)?;
            let existing = u32::from_le_bytes([
                sec[offset],
                sec[offset + 1],
                sec[offset + 2],
                sec[offset + 3],
            ]);
            // 保留 FAT32 规范定义的高 4 位保留位
            let merged = (existing & !FAT32_MASK) | (value & FAT32_MASK);
            sec[offset..offset + 4].copy_from_slice(&merged.to_le_bytes());
            dev.write_sector(lba, &sec).map_err(|_| Fat32Error::Io)?;
        }
        Ok(())
    }

    pub(super) fn alloc_cluster<D: BlockDevice512>(
        &mut self,
        dev: &mut D,
    ) -> Result<u32, Fat32Error> {
        let max_cluster = 2u32.saturating_add(self.total_clusters);
        if max_cluster <= 2 {
            return Err(Fat32Error::NoSpace);
        }
        let start = self.next_free_hint.clamp(2, max_cluster - 1);
        let ranges = [(start, max_cluster), (2, start)];
        let mut fat_sec = [0u8; SECTOR_SIZE];
        let mut cached_sector: Option<u32> = None;

        for (lo, hi) in ranges {
            let mut c = lo;
            while c < hi {
                let sector_rel = c / FAT_ENTRIES_PER_SECTOR;
                if cached_sector != Some(sector_rel) {
                    dev.read_sector(self.fat_start_lba + sector_rel, &mut fat_sec)
                        .map_err(|_| Fat32Error::Io)?;
                    cached_sector = Some(sector_rel);
                }
                let off = ((c % FAT_ENTRIES_PER_SECTOR) as usize) * 4;
                let raw = u32::from_le_bytes([
                    fat_sec[off],
                    fat_sec[off + 1],
                    fat_sec[off + 2],
                    fat_sec[off + 3],
                ]);
                if (raw & FAT32_MASK) == 0 {
                    self.write_fat_entry(dev, c, FAT32_EOC)?;
                    self.next_free_hint = if c + 1 < max_cluster { c + 1 } else { 2 };
                    return Ok(c);
                }
                c += 1;
            }
        }

        Err(Fat32Error::NoSpace)
    }

    pub(super) fn free_cluster_chain<D: BlockDevice512>(
        &mut self,
        dev: &mut D,
        start_cluster: u32,
    ) -> Result<(), Fat32Error> {
        let max_cluster = 2u32.saturating_add(self.total_clusters);
        let mut cur = start_cluster;
        let mut steps = 0u32;

        while cur >= 2 && cur < max_cluster && steps < self.total_clusters {
            steps += 1;
            let next = self.read_fat_entry(dev, cur)?;
            self.write_fat_entry(dev, cur, 0)?;
            if cur < self.next_free_hint {
                self.next_free_hint = cur;
            }
            if !self.is_valid_next_cluster(next) {
                break;
            }
            cur = next;
        }
        Ok(())
    }

    pub(super) fn zero_cluster<D: BlockDevice512>(
        &self,
        dev: &mut D,
        cluster: u32,
    ) -> Result<(), Fat32Error> {
        let base_lba = self.cluster_to_lba(cluster).ok_or(Fat32Error::Io)?;
        let zero = [0u8; SECTOR_SIZE];
        for s in 0..self.sectors_per_cluster as u32 {
            dev.write_sector(base_lba + s, &zero)
                .map_err(|_| Fat32Error::Io)?;
        }
        Ok(())
    }

    pub(super) async fn read_fat_entry_async<D: AsyncBlockDevice512>(
        &self,
        dev: &mut D,
        cluster: u32,
        sec: &mut [u8; SECTOR_SIZE],
    ) -> Result<u32, Fat32Error> {
        let fat_sector = self.fat_start_lba + (cluster / FAT_ENTRIES_PER_SECTOR);
        let offset = ((cluster % FAT_ENTRIES_PER_SECTOR) as usize) * 4;
        dev.read_sector(fat_sector, sec)
            .await
            .map_err(|_| Fat32Error::Io)?;
        let raw = u32::from_le_bytes([
            sec[offset],
            sec[offset + 1],
            sec[offset + 2],
            sec[offset + 3],
        ]);
        Ok(raw & FAT32_MASK)
    }

    pub(super) async fn write_fat_entry_async<D: AsyncBlockDevice512>(
        &self,
        dev: &mut D,
        cluster: u32,
        value: u32,
    ) -> Result<(), Fat32Error> {
        let sector_rel = cluster / FAT_ENTRIES_PER_SECTOR;
        let offset = ((cluster % FAT_ENTRIES_PER_SECTOR) as usize) * 4;
        let mut sec = [0u8; SECTOR_SIZE];

        for fat_idx in 0..self.num_fats as u32 {
            let lba = self.fat_start_lba + fat_idx * self.fat_size_sectors + sector_rel;
            dev.read_sector(lba, &mut sec)
                .await
                .map_err(|_| Fat32Error::Io)?;
            let existing = u32::from_le_bytes([
                sec[offset],
                sec[offset + 1],
                sec[offset + 2],
                sec[offset + 3],
            ]);
            let merged = (existing & !FAT32_MASK) | (value & FAT32_MASK);
            sec[offset..offset + 4].copy_from_slice(&merged.to_le_bytes());
            dev.write_sector(lba, &sec)
                .await
                .map_err(|_| Fat32Error::Io)?;
        }
        Ok(())
    }

    pub(super) async fn alloc_cluster_async<D: AsyncBlockDevice512>(
        &mut self,
        dev: &mut D,
    ) -> Result<u32, Fat32Error> {
        let max_cluster = 2u32.saturating_add(self.total_clusters);
        if max_cluster <= 2 {
            return Err(Fat32Error::NoSpace);
        }
        let start = self.next_free_hint.clamp(2, max_cluster - 1);
        let ranges = [(start, max_cluster), (2, start)];
        let mut found: Option<u32> = None;

        {
            let mut fat_sec = [0u8; SECTOR_SIZE];
            let mut cached_sector: Option<u32> = None;

            'outer: for (lo, hi) in ranges {
                let mut c = lo;
                while c < hi {
                    let sector_rel = c / FAT_ENTRIES_PER_SECTOR;
                    if cached_sector != Some(sector_rel) {
                        dev.read_sector(self.fat_start_lba + sector_rel, &mut fat_sec)
                            .await
                            .map_err(|_| Fat32Error::Io)?;
                        cached_sector = Some(sector_rel);
                    }
                    let off = ((c % FAT_ENTRIES_PER_SECTOR) as usize) * 4;
                    let raw = u32::from_le_bytes([
                        fat_sec[off],
                        fat_sec[off + 1],
                        fat_sec[off + 2],
                        fat_sec[off + 3],
                    ]);
                    if (raw & FAT32_MASK) == 0 {
                        found = Some(c);
                        break 'outer;
                    }
                    c += 1;
                }
            }
        }

        if let Some(c) = found {
            self.write_fat_entry_async(dev, c, FAT32_EOC).await?;
            self.next_free_hint = if c + 1 < max_cluster { c + 1 } else { 2 };
            Ok(c)
        } else {
            Err(Fat32Error::NoSpace)
        }
    }

    pub(super) async fn free_cluster_chain_async<D: AsyncBlockDevice512>(
        &mut self,
        dev: &mut D,
        start_cluster: u32,
    ) -> Result<(), Fat32Error> {
        let max_cluster = 2u32.saturating_add(self.total_clusters);
        let mut cur = start_cluster;
        let mut steps = 0u32;

        while cur >= 2 && cur < max_cluster && steps < self.total_clusters {
            steps += 1;
            let next = {
                let mut sec = [0u8; SECTOR_SIZE];
                self.read_fat_entry_async(dev, cur, &mut sec).await?
            };
            self.write_fat_entry_async(dev, cur, 0).await?;
            if cur < self.next_free_hint {
                self.next_free_hint = cur;
            }
            if !self.is_valid_next_cluster(next) {
                break;
            }
            cur = next;
        }
        Ok(())
    }

    pub(super) async fn zero_cluster_async<D: AsyncBlockDevice512>(
        &self,
        dev: &mut D,
        cluster: u32,
    ) -> Result<(), Fat32Error> {
        let base_lba = self.cluster_to_lba(cluster).ok_or(Fat32Error::Io)?;
        let zero = [0u8; SECTOR_SIZE];
        for s in 0..self.sectors_per_cluster as u32 {
            dev.write_sector(base_lba + s, &zero)
                .await
                .map_err(|_| Fat32Error::Io)?;
        }
        Ok(())
    }
}
