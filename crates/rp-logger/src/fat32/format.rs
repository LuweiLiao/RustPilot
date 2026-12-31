//! 单一职责：在块设备上格式化精简 FAT32 卷。

use super::{BlockDevice512, Fat32Error, FAT32_EOC, FAT_ENTRIES_PER_SECTOR, SECTOR_SIZE};

/// 在块设备 LBA 0 起构建标准兼容的精简 FAT32 卷（含 BPB、备份引导扇区、FSInfo、双 FAT 镜像与根簇）。
///
/// 适用于单元测试内存盘以及空白 microSD 卡快速初始化。
pub fn format_minimal_fat32<D: BlockDevice512>(
    dev: &mut D,
    total_sectors: u32,
) -> Result<(), Fat32Error> {
    format_minimal_fat32_at(dev, 0, total_sectors)
}

/// 在块设备指定 `partition_lba` 起格式化标准 FAT32 分区（供 MBR 分区或超级软盘复用）
pub fn format_minimal_fat32_at<D: BlockDevice512>(
    dev: &mut D,
    partition_lba: u32,
    total_sectors: u32,
) -> Result<(), Fat32Error> {
    const RESERVED_SECTORS: u16 = 32;
    const NUM_FATS: u8 = 2;
    const ROOT_CLUSTER: u32 = 2;

    if total_sectors < 64 {
        return Err(Fat32Error::NoSpace);
    }

    let sectors_per_cluster: u8 = if total_sectors < 128 {
        1
    } else if total_sectors < 65_536 {
        2
    } else if total_sectors < 16_777_216 {
        8
    } else {
        64
    };

    let avail = total_sectors
        .checked_sub(RESERVED_SECTORS as u32)
        .ok_or(Fat32Error::NoSpace)?;
    let denom = FAT_ENTRIES_PER_SECTOR * (sectors_per_cluster as u32) + (NUM_FATS as u32);
    let fat_size = avail
        .saturating_add(2 * (sectors_per_cluster as u32))
        .saturating_add(denom - 1)
        / denom;
    let fat_size = fat_size.max(1);

    let data_offset = (RESERVED_SECTORS as u32)
        .checked_add((NUM_FATS as u32) * fat_size)
        .ok_or(Fat32Error::NoSpace)?;
    if total_sectors <= data_offset {
        return Err(Fat32Error::NoSpace);
    }
    let total_clusters = (total_sectors - data_offset) / (sectors_per_cluster as u32);
    if total_clusters < 4 {
        return Err(Fat32Error::NoSpace);
    }

    // 1. 构造 FAT32 BPB / VBR 扇区（LBA +0 与备份 LBA +6）
    let mut bpb = [0u8; SECTOR_SIZE];
    bpb[0] = 0xEB;
    bpb[1] = 0x58;
    bpb[2] = 0x90;
    bpb[3..11].copy_from_slice(b"MSWIN4.1");
    bpb[11..13].copy_from_slice(&(SECTOR_SIZE as u16).to_le_bytes());
    bpb[13] = sectors_per_cluster;
    bpb[14..16].copy_from_slice(&RESERVED_SECTORS.to_le_bytes());
    bpb[16] = NUM_FATS;
    bpb[21] = 0xF8; // fixed disk media descriptor
    bpb[24..26].copy_from_slice(&63u16.to_le_bytes());
    bpb[26..28].copy_from_slice(&255u16.to_le_bytes());
    bpb[28..32].copy_from_slice(&partition_lba.to_le_bytes());
    bpb[32..36].copy_from_slice(&total_sectors.to_le_bytes());
    bpb[36..40].copy_from_slice(&fat_size.to_le_bytes());
    bpb[44..48].copy_from_slice(&ROOT_CLUSTER.to_le_bytes());
    bpb[48..50].copy_from_slice(&1u16.to_le_bytes()); // FSInfo sector
    bpb[50..52].copy_from_slice(&6u16.to_le_bytes()); // Backup boot sector
    bpb[64] = 0x80;
    bpb[66] = 0x29;
    bpb[67..71].copy_from_slice(&0x5250_4633u32.to_le_bytes());
    bpb[71..82].copy_from_slice(b"RUSTPILOT  ");
    bpb[82..90].copy_from_slice(b"FAT32   ");
    bpb[510] = 0x55;
    bpb[511] = 0xAA;

    // 2. 构造 FSInfo 扇区（LBA +1 与备份 LBA +7）
    let mut fsinfo = [0u8; SECTOR_SIZE];
    fsinfo[0..4].copy_from_slice(&0x4161_5252u32.to_le_bytes());
    fsinfo[484..488].copy_from_slice(&0x6141_7272u32.to_le_bytes());
    fsinfo[488..492].copy_from_slice(&total_clusters.saturating_sub(1).to_le_bytes());
    fsinfo[492..496].copy_from_slice(&3u32.to_le_bytes());
    fsinfo[508..512].copy_from_slice(&[0x00, 0x00, 0x55, 0xAA]);

    let zero = [0u8; SECTOR_SIZE];
    for r in 0..RESERVED_SECTORS as u32 {
        let sec = match r {
            0 | 6 => &bpb,
            1 | 7 => &fsinfo,
            _ => &zero,
        };
        dev.write_sector(partition_lba + r, sec)
            .map_err(|_| Fat32Error::Io)?;
    }

    // 3. 初始化双份 FAT 表（FAT[0]=media, FAT[1]=EOC, FAT[2]=根目录 EOC）
    let mut fat0 = [0u8; SECTOR_SIZE];
    fat0[0..4].copy_from_slice(&0x0FFF_FFF8u32.to_le_bytes());
    fat0[4..8].copy_from_slice(&FAT32_EOC.to_le_bytes());
    fat0[8..12].copy_from_slice(&FAT32_EOC.to_le_bytes());

    let fat_start = partition_lba + RESERVED_SECTORS as u32;
    for fat_idx in 0..NUM_FATS as u32 {
        let base = fat_start + fat_idx * fat_size;
        for s in 0..fat_size {
            let sec = if s == 0 { &fat0 } else { &zero };
            dev.write_sector(base + s, sec)
                .map_err(|_| Fat32Error::Io)?;
        }
    }

    // 4. 清零根目录首簇（簇 2）
    let data_start = partition_lba + data_offset;
    for s in 0..sectors_per_cluster as u32 {
        dev.write_sector(data_start + s, &zero)
            .map_err(|_| Fat32Error::Io)?;
    }

    Ok(())
}
