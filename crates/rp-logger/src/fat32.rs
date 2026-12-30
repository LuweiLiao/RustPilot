//! 纯 `no_std`、`#![forbid(unsafe_code)]`、零堆分配 FAT32 文件系统驱动。
//!
//! 专为飞控 SDMMC / microSD 卡黑匣子日志与机载 Wasm 脚本存储设计：
//! - 支持标准 MBR 分区表（分区类型 `0x0B` / `0x0C`）以及无分区超级软盘（BPB 位于 LBA 0）
//! - 支持 8.3 短文件名目录遍历与创建（自动生成 `.` 与 `..` 目录项）
//! - 支持 ArduPilot 目录结构 `/APM/LOGS/00000001.BIN` 顺序编号与按 512 字节扇区流式追加（自动跨簇分配并刷新目录项 `file_size`）
//! - 支持多簇文件覆写与读取（例如 `/APM/SCRIPTS/MAIN.WSM`）
//! - 内置 [`format_minimal_fat32`]，可在内存虚拟盘或空白 SD 卡上生成标准兼容 FAT32 卷

const SECTOR_SIZE: usize = 512;
const DIR_ENTRY_SIZE: usize = 32;
const DIR_ENTRIES_PER_SECTOR: usize = SECTOR_SIZE / DIR_ENTRY_SIZE;
const FAT_ENTRIES_PER_SECTOR: u32 = (SECTOR_SIZE / 4) as u32;

const FAT32_MASK: u32 = 0x0FFF_FFFF;
const FAT32_EOC_MIN: u32 = 0x0FFF_FFF8;
const FAT32_EOC: u32 = 0x0FFF_FFFF;

const ATTR_VOLUME_ID: u8 = 0x08;
const ATTR_DIRECTORY: u8 = 0x10;
const ATTR_ARCHIVE: u8 = 0x20;
const ATTR_LONG_NAME: u8 = 0x0F;
const ATTR_LONG_NAME_MASK: u8 = 0x3F;

/// 默认 FAT32 日期戳（2026-01-01），确保 Windows/macOS/Linux 直接挂载时不报零日期异常
const DEFAULT_FAT_DATE: u16 = ((2026 - 1980) << 9) | (1 << 5) | 1;
const DEFAULT_FAT_TIME: u16 = 0;

/// 512 字节块设备抽象（供 STM32 SDMMC1 / SPI SD / 内存测试盘统一实现）
pub trait BlockDevice512 {
    type Error;

    fn read_sector(&mut self, lba: u32, buf: &mut [u8; 512]) -> Result<(), Self::Error>;
    fn write_sector(&mut self, lba: u32, buf: &[u8; 512]) -> Result<(), Self::Error>;
}

/// 异步 512 字节块设备抽象（供 STM32H7 `SDMMC1` IDMA 异步落盘任务零阻塞调用）
#[allow(async_fn_in_trait)]
pub trait AsyncBlockDevice512 {
    type Error;

    async fn read_sector(&mut self, lba: u32, buf: &mut [u8; 512]) -> Result<(), Self::Error>;
    async fn write_sector(&mut self, lba: u32, buf: &[u8; 512]) -> Result<(), Self::Error>;
}

/// FAT32 文件系统错误类型
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum Fat32Error {
    Io,
    InvalidBootSector,
    NotFat32,
    NotFound,
    NoSpace,
    InvalidName,
    AlreadyExists,
    FileTooLarge,
}

/// 可转换为 FAT32 8.3 短文件名（11 字节大写空格填充）的参数契约
pub trait FatName83 {
    fn to_83(&self) -> Result<[u8; 11], Fat32Error>;
}

impl FatName83 for [u8; 11] {
    fn to_83(&self) -> Result<[u8; 11], Fat32Error> {
        validate_raw_83(self)?;
        Ok(*self)
    }
}

impl FatName83 for &[u8; 11] {
    fn to_83(&self) -> Result<[u8; 11], Fat32Error> {
        validate_raw_83(self)?;
        Ok(**self)
    }
}

impl FatName83 for str {
    fn to_83(&self) -> Result<[u8; 11], Fat32Error> {
        format_83_name(self)
    }
}

impl FatName83 for &str {
    fn to_83(&self) -> Result<[u8; 11], Fat32Error> {
        format_83_name(self)
    }
}

fn is_valid_83_char(b: u8) -> bool {
    b.is_ascii_alphanumeric()
        || matches!(
            b,
            b'!' | b'#'
                | b'$'
                | b'%'
                | b'&'
                | b'\''
                | b'('
                | b')'
                | b'-'
                | b'@'
                | b'^'
                | b'_'
                | b'`'
                | b'{'
                | b'}'
                | b'~'
        )
}

fn validate_raw_83(raw: &[u8; 11]) -> Result<(), Fat32Error> {
    if raw[0] == b' ' || raw[0] == 0x00 || raw[0] == 0xE5 {
        return Err(Fat32Error::InvalidName);
    }
    for &b in raw {
        if b != b' ' && !is_valid_83_char(b) {
            return Err(Fat32Error::InvalidName);
        }
    }
    Ok(())
}

/// 将标准短文件名（如 `"APM"`、`"LOGS"`、`"SCRIPTS"`、`"00000001.BIN"`、`"MAIN.WSM"`）
/// 格式化为 11 字节 FAT32 8.3 大写空格填充名。
pub fn format_83_name(name: &str) -> Result<[u8; 11], Fat32Error> {
    let bytes = name.as_bytes();
    if bytes.is_empty() || bytes == b"." || bytes == b".." {
        return Err(Fat32Error::InvalidName);
    }

    let mut dot_pos: Option<usize> = None;
    for (i, &b) in bytes.iter().enumerate() {
        if b == b'.' {
            if dot_pos.is_some() {
                return Err(Fat32Error::InvalidName);
            }
            dot_pos = Some(i);
        }
    }

    let (base, ext) = match dot_pos {
        Some(idx) => {
            let b = &bytes[..idx];
            let e = &bytes[idx + 1..];
            if b.is_empty() || e.is_empty() || b.len() > 8 || e.len() > 3 {
                return Err(Fat32Error::InvalidName);
            }
            (b, e)
        }
        None => {
            if bytes.len() > 8 {
                return Err(Fat32Error::InvalidName);
            }
            (bytes, &[][..])
        }
    };

    let mut out = [b' '; 11];
    for (i, &b) in base.iter().enumerate() {
        if !is_valid_83_char(b) {
            return Err(Fat32Error::InvalidName);
        }
        out[i] = b.to_ascii_uppercase();
    }
    for (i, &b) in ext.iter().enumerate() {
        if !is_valid_83_char(b) {
            return Err(Fat32Error::InvalidName);
        }
        out[8 + i] = b.to_ascii_uppercase();
    }

    Ok(out)
}

/// 将 1..=99_999_999 序号编码为 ArduPilot 8.3 日志名 `NNNNNNNN.BIN`（`[u8; 11]`）
pub fn format_log_filename_83(mut num: u32) -> [u8; 11] {
    let mut out = *b"00000000BIN";
    for i in (0..8).rev() {
        out[i] = b'0' + (num % 10) as u8;
        num /= 10;
    }
    out
}

/// 若 11 字节 8.3 名称符合 `NNNNNNNN.BIN`（8 位十进制数字 + `BIN`），解析其序号
pub fn parse_log_filename_83(name83: &[u8; 11]) -> Option<u32> {
    if &name83[8..11] != b"BIN" {
        return None;
    }
    let mut val = 0u32;
    for &b in &name83[0..8] {
        if !b.is_ascii_digit() {
            return None;
        }
        val = val.checked_mul(10)?.checked_add((b - b'0') as u32)?;
    }
    Some(val)
}

/// 已打开的可追加 FAT32 文件句柄（零堆分配）
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub struct Fat32FileHandle {
    dir_entry_lba: u32,
    dir_entry_offset: u16,
    first_cluster: u32,
    current_cluster: u32,
    file_size: u32,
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

#[derive(Copy, Clone, Debug)]
struct DirEntryLoc {
    lba: u32,
    offset: u16,
    attr: u8,
    first_cluster: u32,
    file_size: u32,
}

#[derive(Copy, Clone, Debug)]
struct DirScanResult {
    found: Option<DirEntryLoc>,
    free_slot: Option<(u32, u16)>,
    last_cluster: u32,
}

/// 已挂载的纯 `no_std` FAT32 卷句柄
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub struct Fat32Volume {
    partition_lba: u32,
    sectors_per_cluster: u8,
    reserved_sectors: u16,
    num_fats: u8,
    fat_size_sectors: u32,
    total_sectors: u32,
    root_cluster: u32,
    fat_start_lba: u32,
    data_start_lba: u32,
    total_clusters: u32,
    next_free_hint: u32,
}

impl Fat32Volume {
    /// 挂载 FAT32 卷：自动兼容超级软盘（LBA 0 即 BPB）与 MBR 分区表（扫描 `0x0B`/`0x0C` 分区）
    pub fn mount<D: BlockDevice512>(dev: &mut D) -> Result<Self, Fat32Error> {
        let mut sector0 = [0u8; SECTOR_SIZE];
        dev.read_sector(0, &mut sector0).map_err(|_| Fat32Error::Io)?;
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

    pub const fn root_cluster(&self) -> u32 {
        self.root_cluster
    }

    pub const fn partition_lba(&self) -> u32 {
        self.partition_lba
    }

    pub const fn sectors_per_cluster(&self) -> u8 {
        self.sectors_per_cluster
    }

    pub const fn bytes_per_cluster(&self) -> u32 {
        (self.sectors_per_cluster as u32) * (SECTOR_SIZE as u32)
    }

    pub const fn total_clusters(&self) -> u32 {
        self.total_clusters
    }

    pub const fn fat_start_lba(&self) -> u32 {
        self.fat_start_lba
    }

    pub const fn data_start_lba(&self) -> u32 {
        self.data_start_lba
    }

    pub const fn reserved_sectors(&self) -> u16 {
        self.reserved_sectors
    }

    pub const fn total_sectors(&self) -> u32 {
        self.total_sectors
    }

    /// 将簇号（`>= 2`）映射为对应数据区首扇区 LBA
    pub fn cluster_to_lba(&self, cluster: u32) -> Option<u32> {
        let max_cluster = 2u32.checked_add(self.total_clusters)?;
        if cluster < 2 || cluster >= max_cluster {
            return None;
        }
        let rel = (cluster - 2).checked_mul(self.sectors_per_cluster as u32)?;
        self.data_start_lba.checked_add(rel)
    }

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
        encode_dir_entry(&mut dot_sec[0..32], b".          ", ATTR_DIRECTORY, new_dir_clus, 0);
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
        self.write_dir_entry_at(dev, slot_lba, slot_off, &target, ATTR_DIRECTORY, new_dir_clus, 0)?;
        Ok(new_dir_clus)
    }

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

    #[inline]
    fn is_valid_next_cluster(&self, next: u32) -> bool {
        let upper = FAT32_EOC_MIN.min(2u32.saturating_add(self.total_clusters));
        (2..upper).contains(&next)
    }

    fn read_fat_entry<D: BlockDevice512>(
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

    fn write_fat_entry<D: BlockDevice512>(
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

    fn alloc_cluster<D: BlockDevice512>(&mut self, dev: &mut D) -> Result<u32, Fat32Error> {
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

    fn free_cluster_chain<D: BlockDevice512>(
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

    fn zero_cluster<D: BlockDevice512>(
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

    fn scan_dir<D: BlockDevice512>(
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

    fn ensure_free_dir_slot<D: BlockDevice512>(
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
    fn write_dir_entry_at<D: BlockDevice512>(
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

    fn update_file_dir_entry<D: BlockDevice512>(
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

    // ========================================================================
    // 异步 FAT32 接口（供 STM32H7 SDMMC1 IDMA 后台任务零阻塞调用）
    // ========================================================================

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
            let start_lba = u32::from_le_bytes([
                sec[base + 8],
                sec[base + 9],
                sec[base + 10],
                sec[base + 11],
            ]);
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

    /// 异步查找或创建子目录 `name83`（复用标准 `.` 与 `..` 目录项编码）
    pub async fn ensure_dir_async<D: AsyncBlockDevice512, N: FatName83>(
        &mut self,
        dev: &mut D,
        parent_cluster: u32,
        name83: N,
    ) -> Result<u32, Fat32Error> {
        let target = name83.to_83()?;
        let scan = self.scan_dir_async(dev, parent_cluster, Some(&target)).await?;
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
                self.free_cluster_chain_async(dev, loc.first_cluster).await?;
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

    async fn read_fat_entry_async<D: AsyncBlockDevice512>(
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

    async fn write_fat_entry_async<D: AsyncBlockDevice512>(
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

    async fn alloc_cluster_async<D: AsyncBlockDevice512>(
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

    async fn free_cluster_chain_async<D: AsyncBlockDevice512>(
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

    async fn zero_cluster_async<D: AsyncBlockDevice512>(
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

    async fn scan_dir_async<D: AsyncBlockDevice512>(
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

    async fn ensure_free_dir_slot_async<D: AsyncBlockDevice512>(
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
    async fn write_dir_entry_at_async<D: AsyncBlockDevice512>(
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
}

fn encode_dir_entry(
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

#[cfg(test)]
mod tests {
    use super::*;

    struct MemDisk<const SECTORS: usize> {
        sectors: [[u8; 512]; SECTORS],
    }

    impl<const SECTORS: usize> MemDisk<SECTORS> {
        fn new() -> Self {
            Self {
                sectors: [[0u8; 512]; SECTORS],
            }
        }
    }

    impl<const SECTORS: usize> BlockDevice512 for MemDisk<SECTORS> {
        type Error = ();

        fn read_sector(&mut self, lba: u32, buf: &mut [u8; 512]) -> Result<(), Self::Error> {
            let idx = lba as usize;
            if idx >= SECTORS {
                return Err(());
            }
            buf.copy_from_slice(&self.sectors[idx]);
            Ok(())
        }

        fn write_sector(&mut self, lba: u32, buf: &[u8; 512]) -> Result<(), Self::Error> {
            let idx = lba as usize;
            if idx >= SECTORS {
                return Err(());
            }
            self.sectors[idx].copy_from_slice(buf);
            Ok(())
        }
    }

    #[test]
    fn format_83_name_handles_ardupilot_names_and_rejects_invalid() {
        assert_eq!(format_83_name("APM").unwrap(), *b"APM        ");
        assert_eq!(format_83_name("logs").unwrap(), *b"LOGS       ");
        assert_eq!(format_83_name("SCRIPTS").unwrap(), *b"SCRIPTS    ");
        assert_eq!(format_83_name("00000001.BIN").unwrap(), *b"00000001BIN");
        assert_eq!(format_83_name("main.wsm").unwrap(), *b"MAIN    WSM");

        assert_eq!(format_83_name(""), Err(Fat32Error::InvalidName));
        assert_eq!(format_83_name("TOOLONGNAME"), Err(Fat32Error::InvalidName));
        assert_eq!(format_83_name("MAIN.WASM"), Err(Fat32Error::InvalidName));
        assert_eq!(format_83_name("A.B.C"), Err(Fat32Error::InvalidName));
        assert_eq!(format_83_name("BAD/NAME"), Err(Fat32Error::InvalidName));
    }

    #[test]
    fn fat32_full_in_memory_dirs_multicluster_scripts_and_sequential_logs() {
        let mut disk: MemDisk<256> = MemDisk::new();
        format_minimal_fat32(&mut disk, 256).unwrap();

        let mut vol = Fat32Volume::mount(&mut disk).unwrap();
        assert_eq!(vol.root_cluster(), 2);
        assert_eq!(vol.sectors_per_cluster(), 2); // 1 KiB/cluster -> 充分覆盖簇内与跨簇写入

        // 1. 创建 /APM, /APM/LOGS, /APM/SCRIPTS，并验证幂等重入
        let apm_clus = vol.ensure_dir(&mut disk, vol.root_cluster(), "APM").unwrap();
        let apm_clus_again = vol.ensure_dir(&mut disk, vol.root_cluster(), "apm").unwrap();
        assert_eq!(apm_clus, apm_clus_again);

        let logs_clus = vol.ensure_dir(&mut disk, apm_clus, "LOGS").unwrap();
        let scripts_clus = vol.ensure_dir(&mut disk, apm_clus, "SCRIPTS").unwrap();
        assert_ne!(logs_clus, scripts_clus);

        // 验证子目录包含标准 `.` 与 `..` 目录项
        let mut sec = [0u8; 512];
        disk.read_sector(vol.cluster_to_lba(apm_clus).unwrap(), &mut sec)
            .unwrap();
        assert_eq!(&sec[0..11], b".          ");
        assert_eq!(&sec[32..43], b"..         ");
        assert_eq!(u16::from_le_bytes([sec[52], sec[53]]), 0); // 根目录父指针为 0
        assert_eq!(u16::from_le_bytes([sec[58], sec[59]]), 0);

        // 2. 写入跨 3 个簇（2500 字节 > 2 * 1024）的 /APM/SCRIPTS/MAIN.WSM 并逐字节回读校验
        let mut wasm_payload = [0u8; 2500];
        wasm_payload[0..8].copy_from_slice(&[0x00, 0x61, 0x73, 0x6D, 0x01, 0x00, 0x00, 0x00]);
        for (i, b) in wasm_payload.iter_mut().enumerate().skip(8) {
            *b = ((i * 29 + 7) & 0xFF) as u8;
        }
        let script_handle = vol
            .create_or_overwrite_file(&mut disk, scripts_clus, "MAIN.WSM", &wasm_payload)
            .unwrap();
        assert_eq!(script_handle.file_size(), 2500);

        let mut read_back = [0u8; 4096];
        let n = vol
            .read_file(&mut disk, scripts_clus, "MAIN.WSM", &mut read_back)
            .unwrap();
        assert_eq!(n, wasm_payload.len());
        assert_eq!(&read_back[..n], &wasm_payload[..]);

        // 覆写脚本为不同长度并校验旧簇被干净替换
        let wasm_v2 = [0x5Au8; 1200];
        vol.create_or_overwrite_file(&mut disk, scripts_clus, "MAIN.WSM", &wasm_v2)
            .unwrap();
        let n2 = vol
            .read_file(&mut disk, scripts_clus, "MAIN.WSM", &mut read_back)
            .unwrap();
        assert_eq!(n2, wasm_v2.len());
        assert_eq!(&read_back[..n2], &wasm_v2[..]);

        // 3. 在 /APM/LOGS 下获取首个日志名 00000001.BIN 并跨多簇追加 5 个 512B 扇区
        let (log_num, log_name) = vol.next_log_filename(&mut disk, logs_clus).unwrap();
        assert_eq!(log_num, 1);
        assert_eq!(log_name, *b"00000001BIN");

        let mut log_handle = vol
            .create_or_overwrite_file(&mut disk, logs_clus, log_name, &[])
            .unwrap();
        assert_eq!(log_handle.file_size(), 0);
        assert_eq!(log_handle.first_cluster(), 0);

        let mut expected_log = [0u8; 5 * 512];
        for s_idx in 0..5usize {
            let mut blk = [0u8; 512];
            for (j, b) in blk.iter_mut().enumerate() {
                *b = ((s_idx * 53 + j * 3 + 1) & 0xFF) as u8;
            }
            if s_idx == 0 {
                blk[0..3].copy_from_slice(&[0xA3, 0x95, 0x80]);
            }
            expected_log[s_idx * 512..(s_idx + 1) * 512].copy_from_slice(&blk);
            vol.append_sector(&mut disk, &mut log_handle, &blk).unwrap();
            assert_eq!(log_handle.file_size() as usize, (s_idx + 1) * 512);
        }

        // 重新挂载卷，验证所有元数据、FAT 链与目录项 `file_size` 均已真实落盘
        let remounted = Fat32Volume::mount(&mut disk).unwrap();
        let mut log_back = [0u8; 4096];
        let log_read = remounted
            .read_file(&mut disk, logs_clus, "00000001.BIN", &mut log_back)
            .unwrap();
        assert_eq!(log_read, expected_log.len());
        assert_eq!(&log_back[..log_read], &expected_log[..]);

        // 4. 验证 next_log_filename 递增至 00000002.BIN
        let (next_num, next_name) = remounted.next_log_filename(&mut disk, logs_clus).unwrap();
        assert_eq!(next_num, 2);
        assert_eq!(next_name, *b"00000002BIN");
    }

    #[test]
    fn fat32_mounts_mbr_partitioned_sd_card_lba_0x0c() {
        let mut disk: MemDisk<192> = MemDisk::new();
        let part_start = 32u32;
        let part_sectors = 160u32;

        // 构造标准 MBR 分区表（分区 0：类型 0x0C FAT32 LBA，起始 LBA 32，大小 160 扇区）
        let mut mbr = [0u8; 512];
        mbr[446] = 0x00;
        mbr[446 + 4] = 0x0C;
        mbr[446 + 8..446 + 12].copy_from_slice(&part_start.to_le_bytes());
        mbr[446 + 12..446 + 16].copy_from_slice(&part_sectors.to_le_bytes());
        mbr[510] = 0x55;
        mbr[511] = 0xAA;
        disk.write_sector(0, &mbr).unwrap();

        format_minimal_fat32_at(&mut disk, part_start, part_sectors).unwrap();

        let mut vol = Fat32Volume::mount(&mut disk).unwrap();
        assert_eq!(vol.partition_lba(), part_start);

        let apm = vol.ensure_dir(&mut disk, vol.root_cluster(), "APM").unwrap();
        let scripts = vol.ensure_dir(&mut disk, apm, "SCRIPTS").unwrap();
        vol.create_or_overwrite_file(&mut disk, scripts, "MAIN.WSM", b"MBR_OK")
            .unwrap();

        let mut buf = [0u8; 32];
        let n = vol
            .read_file(&mut disk, scripts, "MAIN.WSM", &mut buf)
            .unwrap();
        assert_eq!(&buf[..n], b"MBR_OK");
    }

    #[test]
    fn fat32_directory_cluster_growth_dual_fat_mirroring_and_error_cases() {
        let mut disk: MemDisk<256> = MemDisk::new();

        // 未格式化全零盘 -> InvalidBootSector
        assert_eq!(Fat32Volume::mount(&mut disk), Err(Fat32Error::InvalidBootSector));

        // 仅含非 FAT32 分区的 MBR -> NotFat32
        let mut bad_mbr = [0u8; 512];
        bad_mbr[446 + 4] = 0x83; // Linux ext4
        bad_mbr[446 + 8..446 + 12].copy_from_slice(&32u32.to_le_bytes());
        bad_mbr[446 + 12..446 + 16].copy_from_slice(&128u32.to_le_bytes());
        bad_mbr[510] = 0x55;
        bad_mbr[511] = 0xAA;
        disk.write_sector(0, &bad_mbr).unwrap();
        assert_eq!(Fat32Volume::mount(&mut disk), Err(Fat32Error::NotFat32));

        // 格式化后验证跨簇目录扩容（单簇 2 扇区 = 32 项，扣去 . 和 .. 后写入 35 个日志文件强制目录扩容）
        format_minimal_fat32(&mut disk, 256).unwrap();
        let mut vol = Fat32Volume::mount(&mut disk).unwrap();
        let apm = vol.ensure_dir(&mut disk, vol.root_cluster(), "APM").unwrap();
        let logs = vol.ensure_dir(&mut disk, apm, "LOGS").unwrap();

        // 放入一个非日志普通文件与子目录，验证 next_log_filename 忽略它们
        vol.create_or_overwrite_file(&mut disk, logs, "README.TXT", b"hi")
            .unwrap();
        let _ = vol.ensure_dir(&mut disk, logs, "OLD").unwrap();

        for expected in 1..=35u32 {
            let (num, name) = vol.next_log_filename(&mut disk, logs).unwrap();
            assert_eq!(num, expected);
            let payload = if expected == 35 { &b"LAST_LOG"[..] } else { &[] };
            vol.create_or_overwrite_file(&mut disk, logs, name, payload)
                .unwrap();
        }
        let (next_num, next_name) = vol.next_log_filename(&mut disk, logs).unwrap();
        assert_eq!(next_num, 36);
        assert_eq!(next_name, *b"00000036BIN");

        // 读回第 35 号文件（位于目录的第 2 个簇）
        let mut small_buf = [0u8; 4];
        assert_eq!(
            vol.read_file(&mut disk, logs, "00000035.BIN", &mut small_buf),
            Err(Fat32Error::FileTooLarge)
        );
        let mut ok_buf = [0u8; 16];
        let n = vol
            .read_file(&mut disk, logs, "00000035.BIN", &mut ok_buf)
            .unwrap();
        assert_eq!(&ok_buf[..n], b"LAST_LOG");

        // 未对齐初始数据 + append_sector 跨扇区追加校验
        let mut h = vol
            .create_or_overwrite_file(&mut disk, logs, "UNALGN.BIN", b"HEADER_10B")
            .unwrap();
        let tail = [0xABu8; 512];
        vol.append_sector(&mut disk, &mut h, &tail).unwrap();
        assert_eq!(h.file_size(), 522);
        let mut check = [0u8; 600];
        let rn = vol
            .read_file(&mut disk, logs, "UNALGN.BIN", &mut check)
            .unwrap();
        assert_eq!(rn, 522);
        assert_eq!(&check[..10], b"HEADER_10B");
        assert_eq!(&check[10..522], &tail[..]);

        // 验证双份 FAT 表完全镜像一致
        let mut fat_a = [0u8; 512];
        let mut fat_b = [0u8; 512];
        for s in 0..vol.fat_size_sectors {
            disk.read_sector(vol.fat_start_lba() + s, &mut fat_a)
                .unwrap();
            disk.read_sector(vol.fat_start_lba() + vol.fat_size_sectors + s, &mut fat_b)
                .unwrap();
            assert_eq!(fat_a, fat_b);
        }
    }

    struct AsyncMemDisk<'a, const SECTORS: usize>(&'a mut MemDisk<SECTORS>);

    impl<const SECTORS: usize> AsyncBlockDevice512 for AsyncMemDisk<'_, SECTORS> {
        type Error = ();

        async fn read_sector(&mut self, lba: u32, buf: &mut [u8; 512]) -> Result<(), Self::Error> {
            BlockDevice512::read_sector(self.0, lba, buf)
        }

        async fn write_sector(&mut self, lba: u32, buf: &[u8; 512]) -> Result<(), Self::Error> {
            BlockDevice512::write_sector(self.0, lba, buf)
        }
    }

    fn block_on_ready<F: core::future::Future>(fut: F) -> F::Output {
        use core::task::{Context, Poll, Waker};
        let waker = Waker::noop();
        let mut cx = Context::from_waker(waker);
        let mut pinned = core::pin::pin!(fut);
        match pinned.as_mut().poll(&mut cx) {
            Poll::Ready(v) => v,
            Poll::Pending => panic!("in-memory async disk future unexpectedly returned Pending"),
        }
    }

    #[test]
    fn fat32_async_mbr_mount_and_streaming_log_roundtrip() {
        let mut raw_disk: MemDisk<256> = MemDisk::new();
        let part_start = 32u32;
        let part_sectors = 224u32;
        let mut mbr = [0u8; 512];
        mbr[446 + 4] = 0x0C;
        mbr[446 + 8..446 + 12].copy_from_slice(&part_start.to_le_bytes());
        mbr[446 + 12..446 + 16].copy_from_slice(&part_sectors.to_le_bytes());
        mbr[510] = 0x55;
        mbr[511] = 0xAA;
        raw_disk.write_sector(0, &mbr).unwrap();
        format_minimal_fat32_at(&mut raw_disk, part_start, part_sectors).unwrap();

        let mut disk = AsyncMemDisk(&mut raw_disk);
        block_on_ready(async {
            let mut vol = Fat32Volume::mount_async(&mut disk).await.unwrap();
            assert_eq!(vol.partition_lba(), part_start);
            assert_eq!(vol.next_free_hint, 3); // FSInfo hint honored

            let apm = vol
                .ensure_dir_async(&mut disk, vol.root_cluster(), "APM")
                .await
                .unwrap();
            let logs = vol.ensure_dir_async(&mut disk, apm, "LOGS").await.unwrap();
            let (num, name) = vol.next_log_filename_async(&mut disk, logs).await.unwrap();
            assert_eq!(num, 1);

            let mut handle = vol
                .create_empty_file_async(&mut disk, logs, name)
                .await
                .unwrap();

            let mut expected = [0u8; 6 * 512];
            for idx in 0..6usize {
                let mut sec = [0u8; 512];
                for (j, b) in sec.iter_mut().enumerate() {
                    *b = ((idx * 37 + j * 5 + 3) & 0xFF) as u8;
                }
                if idx == 0 {
                    sec[0..3].copy_from_slice(&[0xA3, 0x95, 0x80]);
                }
                expected[idx * 512..(idx + 1) * 512].copy_from_slice(&sec);
                vol.append_sector_async(&mut disk, &mut handle, &sec, idx % 4 == 3)
                    .await
                    .unwrap();
            }
            vol.sync_file_async(&mut disk, &handle).await.unwrap();
            assert_eq!(handle.file_size(), 6 * 512);

            // Remount and verify file integrity + next log number
            let remounted = Fat32Volume::mount_async(&mut disk).await.unwrap();
            let mut readback = [0u8; 4096];
            let n = remounted
                .read_file_async(&mut disk, logs, "00000001.BIN", &mut readback)
                .await
                .unwrap();
            assert_eq!(n, expected.len());
            assert_eq!(&readback[..n], &expected[..]);

            let (next_num, _) = remounted
                .next_log_filename_async(&mut disk, logs)
                .await
                .unwrap();
            assert_eq!(next_num, 2);
        });
    }
}
