//! 单一职责：FAT32 驱动单元测试（内存盘）。

use super::*;

pub(super) struct MemDisk<const SECTORS: usize> {
    sectors: [[u8; 512]; SECTORS],
}

impl<const SECTORS: usize> MemDisk<SECTORS> {
    pub(super) fn new() -> Self {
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
    let apm_clus = vol
        .ensure_dir(&mut disk, vol.root_cluster(), "APM")
        .unwrap();
    let apm_clus_again = vol
        .ensure_dir(&mut disk, vol.root_cluster(), "apm")
        .unwrap();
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

    let apm = vol
        .ensure_dir(&mut disk, vol.root_cluster(), "APM")
        .unwrap();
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
    assert_eq!(
        Fat32Volume::mount(&mut disk),
        Err(Fat32Error::InvalidBootSector)
    );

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
    let apm = vol
        .ensure_dir(&mut disk, vol.root_cluster(), "APM")
        .unwrap();
    let logs = vol.ensure_dir(&mut disk, apm, "LOGS").unwrap();

    // 放入一个非日志普通文件与子目录，验证 next_log_filename 忽略它们
    vol.create_or_overwrite_file(&mut disk, logs, "README.TXT", b"hi")
        .unwrap();
    let _ = vol.ensure_dir(&mut disk, logs, "OLD").unwrap();

    for expected in 1..=35u32 {
        let (num, name) = vol.next_log_filename(&mut disk, logs).unwrap();
        assert_eq!(num, expected);
        let payload = if expected == 35 {
            &b"LAST_LOG"[..]
        } else {
            &[]
        };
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

pub(super) struct AsyncMemDisk<'a, const SECTORS: usize>(pub(super) &'a mut MemDisk<SECTORS>);

impl<const SECTORS: usize> AsyncBlockDevice512 for AsyncMemDisk<'_, SECTORS> {
    type Error = ();

    async fn read_sector(&mut self, lba: u32, buf: &mut [u8; 512]) -> Result<(), Self::Error> {
        BlockDevice512::read_sector(self.0, lba, buf)
    }

    async fn write_sector(&mut self, lba: u32, buf: &[u8; 512]) -> Result<(), Self::Error> {
        BlockDevice512::write_sector(self.0, lba, buf)
    }
}

pub(super) fn block_on_ready<F: core::future::Future>(fut: F) -> F::Output {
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
