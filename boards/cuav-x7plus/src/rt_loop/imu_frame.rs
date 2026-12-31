//! 把三路 SPI 原始帧解析为机体系 `ImuSample`。

use rp_bus::{ImuSample, TimestampUs};
use rp_drivers::{icm20689, icm42688p, SensorRotation};
use rp_math::{BodyFrd, Mps2, RadPerSec, Vec3};

use super::shared::{AxiSpiDmaBuf, Sram4Spi6BdmaBuf};

pub(super) fn parse_imu_frames(
    (ok4, ok1, ok6): (bool, bool, bool),
    axi: &AxiSpiDmaBuf,
    sram4: &Sram4Spi6BdmaBuf,
    now_ts: TimestampUs,
) -> [Option<ImuSample>; 3] {
    let parse_imu = |which: u8| -> Option<ImuSample> {
        let (ok, buf): (bool, &[u8]) = match which {
            0 => (ok4, &axi.spi4_rx[1..15]),
            1 => (ok1, &axi.spi1_rx[1..15]),
            _ => (ok6, &sram4.rx[1..15]),
        };
        if !ok {
            return None;
        }
        let raw: &[u8; 14] = buf.try_into().ok()?;
        let (temp_c, gyro, accel, clipped) = if which == 0 {
            icm42688p::parse_burst_14(raw, SensorRotation::Pitch180Yaw270)
        } else {
            icm20689::parse_burst_14(raw, SensorRotation::Pitch180Yaw270)
        };
        Some(ImuSample {
            imu_id: which,
            sample_time: now_ts,
            gyro: Vec3::<BodyFrd, RadPerSec>::new(gyro[0], gyro[1], gyro[2]),
            accel: Vec3::<BodyFrd, Mps2>::new(accel[0], accel[1], accel[2]),
            temp_c,
            accel_clipped: clipped,
        })
    };
    [parse_imu(0), parse_imu(1), parse_imu(2)]
}
