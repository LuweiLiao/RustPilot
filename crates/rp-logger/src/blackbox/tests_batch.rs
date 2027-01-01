//! 单一职责：`ImuBatchSampler` 与 `ISBH`/`ISBD` 帧测试。

use super::*;
use rp_ap_compat::dataflash::{
    DF_ISB_TYPE_GYRO, DF_LEN_ISBD, DF_LEN_ISBH, DF_MSG_ISBD, DF_MSG_ISBH,
};

fn le16(b: &[u8], at: usize) -> u16 {
    u16::from_le_bytes([b[at], b[at + 1]])
}

#[test]
fn batch_sampler_emits_header_then_blocks_with_quantized_samples() {
    let mut bb: BlackboxStore<2048> = BlackboxStore::new();
    let mut sampler: ImuBatchSampler = ImuBatchSampler::gyro(1);
    assert!(!sampler.emit(&mut bb, 0), "empty batch writes nothing");
    for i in 0..64u64 {
        let full = sampler.push(1_000 + i * 125, [i as f32 * 0.01, -1.0, 1e9]);
        assert_eq!(full, i == 63);
    }
    assert!(sampler.push(999_999, [9.0; 3]), "extra sample is dropped");
    assert_eq!(sampler.len(), 64);
    assert!((sampler.sample_rate_hz() - 8000.0).abs() < 0.01);
    assert!(sampler.emit(&mut bb, 20_000));
    assert!(sampler.is_empty());

    let bytes = bb.ram_bytes();
    assert_eq!(bytes.len(), DF_LEN_ISBH + 2 * DF_LEN_ISBD);
    assert_eq!(bytes[2], DF_MSG_ISBH);
    assert_eq!(
        (le16(bytes, 11), bytes[13], bytes[14]),
        (0, DF_ISB_TYPE_GYRO, 1)
    );
    assert_eq!((le16(bytes, 15), le16(bytes, 17)), (ISB_GYRO_MUL, 64));
    for block in 0..2usize {
        let d = &bytes[DF_LEN_ISBH + block * DF_LEN_ISBD..][..DF_LEN_ISBD];
        assert_eq!(d[2], DF_MSG_ISBD);
        assert_eq!((le16(d, 11), le16(d, 13)), (0, block as u16));
        for k in 0..32usize {
            let want = (((block * 32 + k) as f32 * 0.01) * f32::from(ISB_GYRO_MUL)).round();
            assert_eq!(le16(d, 15 + 2 * k) as i16, want as i16);
            assert_eq!(le16(d, 79 + 2 * k) as i16, -(ISB_GYRO_MUL as i16));
            assert_eq!(le16(d, 143 + 2 * k) as i16, i16::MAX);
        }
    }

    // 下一批序号递增
    sampler.push(30_000, [0.0; 3]);
    assert!(sampler.emit(&mut bb, 30_000));
    assert_eq!(le16(bb.ram_bytes(), DF_LEN_ISBH + 2 * DF_LEN_ISBD + 11), 1);
}
