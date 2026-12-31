//! 单一职责：MBR / BPB / FSInfo 的解析与校验，以及基于它们挂载卷。

use super::{
    AsyncBlockDevice512, BlockDevice512, Fat32Error, Fat32Volume, FAT32_MASK,
    FAT_ENTRIES_PER_SECTOR, SECTOR_SIZE,
};

impl Fat32Volume {
    /// 挂载 FAT32 卷：自动兼容超级软盘（LBA 0 即 BPB）与 MBR 分区表（扫描 `0x0B`/`0x0C` 分区）
    pub fn mount<D: BlockDevice512>(dev: &mut D) -> Result<Self, Fat32Error> {
        let mut sector0 = [0u8; SECTOR_SIZE];
        dev.read_sector(0, &mut sector0)
            .map_err(|_| Fat32Error::Io)?;
        if sector0[510] != 0x55 || sector0[511] != 0xAA {
            return Err(Fat32Error::InvalidBootSector);
        }

        // 1. 尝试直接解析 LBA 0 为 FAT32 BPB（无分区超级软盘格式）
        let direct_err = match parse_bpb(&sector0, 0) {
            Ok((mut vol, fsinfo_rel)) => {
                if let Some(hint) = read_fsinfo_hint_sync(dev, &vol, fsinfo_rel) {
                    vol.next_free_hint = hint;
                }
                return Ok(vol);
            }
            Err(e) => e,
        };

        // 2. 扫描 MBR 的 4 个主分区表项（偏移 446..510），查找 FAT32 (0x0B / 0x0C) 分区
        let mut saw_partition = false;
        for idx in 0..4usize {
            let base = 446 + idx * 16;
            let part_type = sector0[base + 4];
            let start_lba = u32::from_le_bytes([
                sector0[base + 8],
                sector0[base + 9],
                sector0[base + 10],
                sector0[base + 11],
            ]);
            let part_sectors = u32::from_le_bytes([
                sector0[base + 12],
                sector0[base + 13],
                sector0[base + 14],
                sector0[base + 15],
            ]);
            if part_type != 0 && start_lba != 0 && part_sectors != 0 {
                saw_partition = true;
            }
            if (part_type == 0x0B || part_type == 0x0C) && start_lba != 0 && part_sectors != 0 {
                let mut vbr = [0u8; SECTOR_SIZE];
                dev.read_sector(start_lba, &mut vbr)
                    .map_err(|_| Fat32Error::Io)?;
                let (mut vol, fsinfo_rel) = parse_bpb(&vbr, start_lba)?;
                if let Some(hint) = read_fsinfo_hint_sync(dev, &vol, fsinfo_rel) {
                    vol.next_free_hint = hint;
                }
                return Ok(vol);
            }
        }

        if saw_partition || direct_err == Fat32Error::NotFat32 {
            Err(Fat32Error::NotFat32)
        } else {
            Err(Fat32Error::InvalidBootSector)
        }
    }

    /// 异步挂载 FAT32 卷：兼容无分区超级软盘与标准 MBR (`0x0B`/`0x0C`) 分区，
    /// 自动读取 `FSInfo.nxt_free` 加速大容量卡 O(1) 簇分配，绝不主动修改现有分区或数据。
    pub async fn mount_async<D: AsyncBlockDevice512>(dev: &mut D) -> Result<Self, Fat32Error> {
        let mut sec = [0u8; SECTOR_SIZE];
        dev.read_sector(0, &mut sec)
            .await
            .map_err(|_| Fat32Error::Io)?;
        if sec[510] != 0x55 || sec[511] != 0xAA {
            return Err(Fat32Error::InvalidBootSector);
        }

        let direct_err = match parse_bpb(&sec, 0) {
            Ok((mut vol, fsinfo_rel)) => {
                if let Some(hint) = read_fsinfo_hint_async(dev, &vol, fsinfo_rel, &mut sec).await {
                    vol.next_free_hint = hint;
                }
                return Ok(vol);
            }
            Err(e) => e,
        };

        let mut saw_partition = false;
        let mut fat_part_lba: Option<u32> = None;
        for idx in 0..4usize {
            let base = 446 + idx * 16;
            let part_type = sec[base + 4];
            let start_lba =
                u32::from_le_bytes([sec[base + 8], sec[base + 9], sec[base + 10], sec[base + 11]]);
            let part_sectors = u32::from_le_bytes([
                sec[base + 12],
                sec[base + 13],
                sec[base + 14],
                sec[base + 15],
            ]);
            if part_type != 0 && start_lba != 0 && part_sectors != 0 {
                saw_partition = true;
            }
            if (part_type == 0x0B || part_type == 0x0C) && start_lba != 0 && part_sectors != 0 {
                fat_part_lba = Some(start_lba);
                break;
            }
        }

        if let Some(start_lba) = fat_part_lba {
            dev.read_sector(start_lba, &mut sec)
                .await
                .map_err(|_| Fat32Error::Io)?;
            let (mut vol, fsinfo_rel) = parse_bpb(&sec, start_lba)?;
            if let Some(hint) = read_fsinfo_hint_async(dev, &vol, fsinfo_rel, &mut sec).await {
                vol.next_free_hint = hint;
            }
            return Ok(vol);
        }

        if saw_partition || direct_err == Fat32Error::NotFat32 {
            Err(Fat32Error::NotFat32)
        } else {
            Err(Fat32Error::InvalidBootSector)
        }
    }
}

fn parse_fsinfo_next_free(sector: &[u8; SECTOR_SIZE], total_clusters: u32) -> Option<u32> {
    let lead = u32::from_le_bytes([sector[0], sector[1], sector[2], sector[3]]);
    let struc = u32::from_le_bytes([sector[484], sector[485], sector[486], sector[487]]);
    let trail = u32::from_le_bytes([sector[508], sector[509], sector[510], sector[511]]);
    if lead != 0x4161_5252 || struc != 0x6141_7272 || trail != 0xAA55_0000 {
        return None;
    }
    let hint = u32::from_le_bytes([sector[492], sector[493], sector[494], sector[495]]);
    let max_cluster = 2u32.saturating_add(total_clusters);
    if hint >= 2 && hint < max_cluster {
        Some(hint)
    } else {
        None
    }
}

fn read_fsinfo_hint_sync<D: BlockDevice512>(
    dev: &mut D,
    vol: &Fat32Volume,
    fsinfo_rel: u16,
) -> Option<u32> {
    if fsinfo_rel == 0 || fsinfo_rel >= vol.reserved_sectors {
        return None;
    }
    let mut sec = [0u8; SECTOR_SIZE];
    let lba = vol.partition_lba.checked_add(fsinfo_rel as u32)?;
    dev.read_sector(lba, &mut sec).ok()?;
    parse_fsinfo_next_free(&sec, vol.total_clusters)
}

async fn read_fsinfo_hint_async<D: AsyncBlockDevice512>(
    dev: &mut D,
    vol: &Fat32Volume,
    fsinfo_rel: u16,
    sec: &mut [u8; SECTOR_SIZE],
) -> Option<u32> {
    if fsinfo_rel == 0 || fsinfo_rel >= vol.reserved_sectors {
        return None;
    }
    let lba = vol.partition_lba.checked_add(fsinfo_rel as u32)?;
    dev.read_sector(lba, sec).await.ok()?;
    parse_fsinfo_next_free(sec, vol.total_clusters)
}

fn parse_bpb(
    sector: &[u8; SECTOR_SIZE],
    partition_lba: u32,
) -> Result<(Fat32Volume, u16), Fat32Error> {
    if sector[510] != 0x55 || sector[511] != 0xAA {
        return Err(Fat32Error::InvalidBootSector);
    }
    if sector[0] != 0xEB && sector[0] != 0xE9 {
        return Err(Fat32Error::InvalidBootSector);
    }

    let bytes_per_sector = u16::from_le_bytes([sector[11], sector[12]]);
    let sectors_per_cluster = sector[13];
    let reserved_sectors = u16::from_le_bytes([sector[14], sector[15]]);
    let num_fats = sector[16];
    let root_entry_count = u16::from_le_bytes([sector[17], sector[18]]);
    let total_sectors_16 = u16::from_le_bytes([sector[19], sector[20]]);
    let fat_size_16 = u16::from_le_bytes([sector[22], sector[23]]);
    let total_sectors_32 = u32::from_le_bytes([sector[32], sector[33], sector[34], sector[35]]);
    let fat_size_32 = u32::from_le_bytes([sector[36], sector[37], sector[38], sector[39]]);
    let root_cluster =
        u32::from_le_bytes([sector[44], sector[45], sector[46], sector[47]]) & FAT32_MASK;
    let fsinfo_sector = u16::from_le_bytes([sector[48], sector[49]]);

    if bytes_per_sector != SECTOR_SIZE as u16
        || sectors_per_cluster == 0
        || !sectors_per_cluster.is_power_of_two()
        || reserved_sectors == 0
        || num_fats == 0
    {
        return Err(Fat32Error::InvalidBootSector);
    }

    if root_entry_count != 0 || fat_size_16 != 0 || fat_size_32 == 0 || root_cluster < 2 {
        return Err(Fat32Error::NotFat32);
    }

    let total_sectors = if total_sectors_16 != 0 {
        total_sectors_16 as u32
    } else {
        total_sectors_32
    };

    let fats_total = (num_fats as u32)
        .checked_mul(fat_size_32)
        .ok_or(Fat32Error::InvalidBootSector)?;
    let data_offset = (reserved_sectors as u32)
        .checked_add(fats_total)
        .ok_or(Fat32Error::InvalidBootSector)?;
    if total_sectors <= data_offset {
        return Err(Fat32Error::InvalidBootSector);
    }

    let data_sectors = total_sectors - data_offset;
    let raw_clusters = data_sectors / (sectors_per_cluster as u32);
    let max_fat_entries = fat_size_32.saturating_mul(FAT_ENTRIES_PER_SECTOR);
    let total_clusters = raw_clusters.min(max_fat_entries.saturating_sub(2));
    if total_clusters == 0 || root_cluster >= 2u32.saturating_add(total_clusters) {
        return Err(Fat32Error::NotFat32);
    }

    let fat_start_lba = partition_lba
        .checked_add(reserved_sectors as u32)
        .ok_or(Fat32Error::InvalidBootSector)?;
    let data_start_lba = partition_lba
        .checked_add(data_offset)
        .ok_or(Fat32Error::InvalidBootSector)?;

    Ok((
        Fat32Volume {
            partition_lba,
            sectors_per_cluster,
            reserved_sectors,
            num_fats,
            fat_size_sectors: fat_size_32,
            total_sectors,
            root_cluster,
            fat_start_lba,
            data_start_lba,
            total_clusters,
            next_free_hint: 2,
        },
        fsinfo_sector,
    ))
}
