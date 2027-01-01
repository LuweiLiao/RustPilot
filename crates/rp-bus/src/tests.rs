use super::*;
use rp_math::{DualQuat, Quat, Vec3};

#[test]
fn event_ring_preserves_order_and_tracks_drops() {
    let mut ring: EventRing<u32, 3> = EventRing::new();
    assert!(ring.push(10));
    assert!(ring.push(20));
    assert!(ring.push(30));
    assert!(!ring.push(40));
    assert_eq!(ring.dropped_count(), 1);
    assert_eq!(ring.pop(), Some(10));
    assert_eq!(ring.pop(), Some(20));
    assert!(ring.push(50));
    assert_eq!(ring.pop(), Some(30));
    assert_eq!(ring.pop(), Some(50));
    assert_eq!(ring.pop(), None);
}

#[test]
fn vehicle_state_dual_quat_pose_roundtrip() {
    let mut st = VehicleState::default();
    let target_pose = DualQuat::from_rotation_translation(
        Quat::from_axis_angle([0.0, 1.0, 0.0], core::f32::consts::FRAC_PI_2),
        Vec3::new(3.5, -1.2, -7.0),
    );
    st.set_pose_b2n(target_pose);
    st.vel_ned = Vec3::new(0.0, 0.0, -2.0);

    let pose_back = st.pose_b2n();
    assert!(pose_back.real.angle_to(target_pose.real) < 1e-5);
    assert!((pose_back.translation() - target_pose.translation()).norm() < 1e-4);

    // +90° 仰角下机头朝天（-D），NED 向上速度 -2 m/s 映射至机体前向 +2 m/s
    let vb = st.vel_body();
    assert!((vb.x() - 2.0).abs() < 1e-4, "vb = {:?}", vb.raw);
}

#[test]
fn topic_cell_reports_generation_changes_once() {
    let mut cell: TopicCell<u32> = TopicCell::new();
    let mut seen = 0;
    assert_eq!(cell.read(), None);
    assert_eq!(cell.read_if_newer(&mut seen), None);

    cell.publish(7, TimestampUs(100));
    assert_eq!(cell.read_if_newer(&mut seen), Some((7, TimestampUs(100))));
    assert_eq!(cell.read_if_newer(&mut seen), None);

    // 值相同但重新发布，仍算新数据
    cell.publish(7, TimestampUs(200));
    assert_eq!(cell.read_if_newer(&mut seen), Some((7, TimestampUs(200))));

    let (value, meta) = cell.read().unwrap();
    assert_eq!(value, 7);
    assert_eq!(meta.generation, 2);
    assert_eq!(meta.publish_count, 2);
    assert_eq!(meta.last_pub_us, TimestampUs(200));
}

#[test]
fn topic_cell_staleness_boundaries() {
    let mut cell: TopicCell<u8> = TopicCell::default();
    assert!(cell.is_stale(TimestampUs(0), u64::MAX));
    assert_eq!(cell.age_us(TimestampUs(50)), u64::MAX);

    cell.publish(1, TimestampUs(1_000));
    assert_eq!(cell.age_us(TimestampUs(1_500)), 500);
    assert!(!cell.is_stale(TimestampUs(1_500), 500));
    assert!(cell.is_stale(TimestampUs(1_501), 500));
    assert_eq!(cell.age_us(TimestampUs(900)), 0);
}

#[test]
fn double_buffer_hides_back_slot_until_swap() {
    let mut buf = DoubleBuffer::new([0u32; 2]);
    buf.back_mut()[0] = 1;
    assert_eq!(buf.read(), [0, 0]);
    buf.back_mut()[1] = 2;
    buf.swap();
    assert_eq!(buf.read(), [1, 2]);
    buf.publish([3, 4]);
    assert_eq!(buf.read(), [3, 4]);
}

#[test]
fn spsc_queue_counts_drops_and_high_water_mark() {
    let mut q: SpscQueue<u32, 3> = SpscQueue::new();
    assert_eq!(q.try_push(1), Ok(()));
    assert_eq!(q.try_push(2), Ok(()));
    assert_eq!(q.high_water_mark(), 2);
    assert_eq!(q.try_pop(), Some(1));
    assert_eq!(q.try_push(3), Ok(()));
    assert_eq!(q.try_push(4), Ok(()));
    assert_eq!(q.try_push(5), Err(5));
    assert_eq!(q.try_push(6), Err(6));
    assert_eq!(q.dropped_count(), 2);
    assert_eq!(q.high_water_mark(), 3);
    assert_eq!(q.try_pop(), Some(2));
    assert_eq!(q.high_water_mark(), 3);
}

#[test]
fn spsc_queue_drain_latest_empties_queue() {
    let mut q: SpscQueue<u32, 4> = SpscQueue::default();
    assert_eq!(q.drain_latest(), None);
    for v in [10, 20, 30] {
        q.try_push(v).unwrap();
    }
    assert_eq!(q.drain_latest(), Some(30));
    assert!(q.is_empty());
    assert_eq!(q.len(), 0);
    assert_eq!(q.try_pop(), None);
}

#[test]
fn zero_capacity_queue_rejects_everything() {
    let mut q: SpscQueue<u8, 0> = SpscQueue::new();
    assert_eq!(q.try_push(1), Err(1));
    assert_eq!(q.try_pop(), None);
    assert_eq!(q.dropped_count(), 1);
}
