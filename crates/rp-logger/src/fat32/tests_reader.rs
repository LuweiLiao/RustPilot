//! 单一职责：日志目录枚举与任意偏移分块读取测试。

use super::tests::{block_on_ready, AsyncMemDisk, MemDisk};
use super::*;

#[test]
fn log_catalog_lists_bin_files_and_reads_arbitrary_chunks_across_clusters() {
    let mut disk: MemDisk<512> = MemDisk::new();
    format_minimal_fat32(&mut disk, 512).unwrap();
    let mut vol = Fat32Volume::mount(&mut disk).unwrap();
    let logs = vol
        .ensure_dir(&mut disk, vol.root_cluster(), "LOGS")
        .unwrap();

    // 两个文件交替追加，使簇链不连续
    let mut a = vol
        .create_or_overwrite_file(&mut disk, logs, "00000007.BIN", &[])
        .unwrap();
    let mut b = vol
        .create_or_overwrite_file(&mut disk, logs, "00000002.BIN", &[])
        .unwrap();
    let data: [u8; 9000] = core::array::from_fn(|i| (i % 251) as u8);
    let other = [0xEEu8; 700];
    for chunk in data.chunks(700) {
        vol.append_bytes(&mut disk, &mut a, chunk).unwrap();
        vol.append_bytes(&mut disk, &mut b, &other[..chunk.len()])
            .unwrap();
    }
    vol.create_or_overwrite_file(&mut disk, logs, "NOTES.TXT", b"x")
        .unwrap();
    // 目录跨簇（1 KiB 簇 = 32 项）
    for n in 100..140u32 {
        vol.create_or_overwrite_file(&mut disk, logs, format_log_filename_83(n), b"z")
            .unwrap();
    }

    let mut all = [LogFileEntry::default(); 64];
    let n = vol.list_log_files(&mut disk, logs, &mut all).unwrap();
    assert_eq!(n, 42);
    assert!(all[..n].windows(2).all(|w| w[0].number < w[1].number));
    assert_eq!((all[0].number, all[1].number, all[41].number), (2, 7, 139));
    let log = all[1];
    assert_eq!(log.first_cluster, a.first_cluster());
    assert_eq!(log.file_size as usize, data.len());

    // 缓冲不足时保留最新的日志
    let mut newest = [LogFileEntry::default(); 3];
    assert_eq!(vol.list_log_files(&mut disk, logs, &mut newest).unwrap(), 3);
    assert_eq!(newest.map(|e| e.number), [137, 138, 139]);
    assert_eq!(vol.list_log_files(&mut disk, logs, &mut []).unwrap(), 0);

    let mut dst = [0u8; 2500];
    for offset in [0usize, 1, 511, 512, 1023, 1024, 1025, 4096, 6500, 8999] {
        for len in [1usize, 90, 512, 1024, 2500] {
            let got = vol
                .read_file_chunk(
                    &mut disk,
                    log.first_cluster,
                    log.file_size,
                    offset as u32,
                    &mut dst[..len],
                )
                .unwrap();
            assert_eq!(got, len.min(data.len() - offset), "off={offset} len={len}");
            assert_eq!(&dst[..got], &data[offset..offset + got]);
        }
    }
    for offset in [log.file_size, u32::MAX] {
        let got = vol.read_file_chunk(
            &mut disk,
            log.first_cluster,
            log.file_size,
            offset,
            &mut dst,
        );
        assert_eq!(got, Ok(0));
    }
    // 异步版本与同步版本结果一致
    let mut async_disk = AsyncMemDisk(&mut disk);
    let mut listed = [LogFileEntry::default(); 64];
    let mut out = [0u8; 2500];
    block_on_ready(async {
        let count = vol
            .list_log_files_async(&mut async_disk, logs, &mut listed)
            .await;
        assert_eq!(count, Ok(n));
        let got = vol
            .read_file_chunk_async(
                &mut async_disk,
                log.first_cluster,
                log.file_size,
                1023,
                &mut out,
            )
            .await;
        assert_eq!(got, Ok(2500));
    });
    assert_eq!(listed[..n], all[..n]);
    assert_eq!(out[..], data[1023..1023 + 2500]);
    // 声称的长度超过簇链时报错，而不是读到无关数据
    let bad = vol.read_file_chunk(&mut disk, log.first_cluster, 20_000, 12_000, &mut dst);
    assert_eq!(bad, Err(Fat32Error::Io));
}
