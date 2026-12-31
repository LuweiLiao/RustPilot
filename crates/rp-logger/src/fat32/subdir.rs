//! 单一职责：查找或创建子目录（含标准 `.` 与 `..` 目录项）。

use super::dir::encode_dir_entry;
use super::{
    AsyncBlockDevice512, BlockDevice512, Fat32Error, Fat32Volume, FatName83, ATTR_DIRECTORY,
    SECTOR_SIZE,
};

impl Fat32Volume {
    /// 在 `parent_cluster` 下查找或创建子目录 `name83`，返回子目录首簇号。
    ///
    /// 新建子目录时会自动分配数据簇、清零并写入标准 `.` 与 `..` 目录项。
    pub fn ensure_dir<D: BlockDevice512, N: FatName83>(
        &mut self,
        dev: &mut D,
        parent_cluster: u32,
        name83: N,
    ) -> Result<u32, Fat32Error> {
        let target = name83.to_83()?;
        let scan = self.scan_dir(dev, parent_cluster, Some(&target))?;
        if let Some(loc) = scan.found {
            if (loc.attr & ATTR_DIRECTORY) != 0 {
                return Ok(loc.first_cluster);
            }
            return Err(Fat32Error::AlreadyExists);
        }

        // 先在父目录确认（或扩容）可用槽位，再分配子目录簇，确保异常时不留悬空引用
        let (slot_lba, slot_off) = self.ensure_free_dir_slot(dev, scan)?;
        let new_dir_clus = self.alloc_cluster(dev)?;
        self.zero_cluster(dev, new_dir_clus)?;

        // 写入标准 `.` 与 `..` 目录项（依微软 FAT32 规范：根目录对应的 `..` 簇号必须为 0）
        let dir_lba = self.cluster_to_lba(new_dir_clus).ok_or(Fat32Error::Io)?;
        let mut dot_sec = [0u8; SECTOR_SIZE];
        encode_dir_entry(
            &mut dot_sec[0..32],
            b".          ",
            ATTR_DIRECTORY,
            new_dir_clus,
            0,
        );
        let dotdot_clus = if parent_cluster == self.root_cluster {
            0
        } else {
            parent_cluster
        };
        encode_dir_entry(
            &mut dot_sec[32..64],
            b"..         ",
            ATTR_DIRECTORY,
            dotdot_clus,
            0,
        );
        dev.write_sector(dir_lba, &dot_sec)
            .map_err(|_| Fat32Error::Io)?;

        // 在父目录写入子目录项
        self.write_dir_entry_at(
            dev,
            slot_lba,
            slot_off,
            &target,
            ATTR_DIRECTORY,
            new_dir_clus,
            0,
        )?;
        Ok(new_dir_clus)
    }

    /// 异步查找或创建子目录 `name83`（复用标准 `.` 与 `..` 目录项编码）
    pub async fn ensure_dir_async<D: AsyncBlockDevice512, N: FatName83>(
        &mut self,
        dev: &mut D,
        parent_cluster: u32,
        name83: N,
    ) -> Result<u32, Fat32Error> {
        let target = name83.to_83()?;
        let scan = self
            .scan_dir_async(dev, parent_cluster, Some(&target))
            .await?;
        if let Some(loc) = scan.found {
            if (loc.attr & ATTR_DIRECTORY) != 0 {
                return Ok(loc.first_cluster);
            }
            return Err(Fat32Error::AlreadyExists);
        }

        let (slot_lba, slot_off) = self.ensure_free_dir_slot_async(dev, scan).await?;
        let new_dir_clus = self.alloc_cluster_async(dev).await?;
        self.zero_cluster_async(dev, new_dir_clus).await?;

        let dir_lba = self.cluster_to_lba(new_dir_clus).ok_or(Fat32Error::Io)?;
        {
            let mut dot_sec = [0u8; SECTOR_SIZE];
            encode_dir_entry(
                &mut dot_sec[0..32],
                b".          ",
                ATTR_DIRECTORY,
                new_dir_clus,
                0,
            );
            let dotdot_clus = if parent_cluster == self.root_cluster {
                0
            } else {
                parent_cluster
            };
            encode_dir_entry(
                &mut dot_sec[32..64],
                b"..         ",
                ATTR_DIRECTORY,
                dotdot_clus,
                0,
            );
            dev.write_sector(dir_lba, &dot_sec)
                .await
                .map_err(|_| Fat32Error::Io)?;
        }

        self.write_dir_entry_at_async(
            dev,
            slot_lba,
            slot_off,
            &target,
            ATTR_DIRECTORY,
            new_dir_clus,
            0,
        )
        .await?;
        Ok(new_dir_clus)
    }
}
