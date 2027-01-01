//! ArduPilot Copter 高级模式的无欧拉角制导组件。
//!
//! 这些组件只输出位置、速度和角速度目标，姿态目标仍由 `rp-math` 的四元数
//! 算子构造。它们可以在 SITL、真机和后续的跟随/避障输入中共用。

use libm::{cosf, sinf, sqrtf};
use rp_math::clamp_f32;

/// 高级模式统一的局部 NED 目标。
#[derive(Copy, Clone, Debug, Default, PartialEq)]
pub struct GuidanceTarget {
    pub position_ned: [f32; 3],
    pub velocity_ned: [f32; 3],
    pub heading_ne: [f32; 2],
}

/// SmartRTL 的静态路径记录器。
///
/// ArduPilot SmartRTL 记录飞行轨迹并反向走回安全点。这里使用固定容量数组，
/// 满载时丢弃最早的点，避免在飞行过程中分配内存。
#[derive(Copy, Clone, Debug, PartialEq)]
pub struct SmartRtlPath<const N: usize = 128> {
    points: [[f32; 3]; N],
    len: usize,
    min_spacing_m: f32,
}

impl<const N: usize> SmartRtlPath<N> {
    pub const fn new(min_spacing_m: f32) -> Self {
        Self {
            points: [[0.0; 3]; N],
            len: 0,
            min_spacing_m,
        }
    }

    pub const fn len(&self) -> usize {
        self.len
    }

    pub const fn is_empty(&self) -> bool {
        self.len == 0
    }

    pub fn clear(&mut self) {
        self.len = 0;
    }

    pub fn push(&mut self, point: [f32; 3]) {
        if N == 0 {
            return;
        }
        if let Some(last) = self.points.get(self.len.saturating_sub(1)) {
            let dx = point[0] - last[0];
            let dy = point[1] - last[1];
            let dz = point[2] - last[2];
            if sqrtf(dx * dx + dy * dy + dz * dz) < self.min_spacing_m {
                return;
            }
        }
        if self.len < N {
            self.points[self.len] = point;
            self.len += 1;
        } else {
            let mut i = 1;
            while i < N {
                self.points[i - 1] = self.points[i];
                i += 1;
            }
            self.points[N - 1] = point;
        }
    }

    /// 返回从当前位置开始的反向路径目标。`reverse_index=0` 是最后记录点。
    pub fn reverse_target(&self, reverse_index: usize) -> Option<[f32; 3]> {
        if reverse_index >= self.len {
            None
        } else {
            Some(self.points[self.len - 1 - reverse_index])
        }
    }

    /// 找到距离当前位置最近的记录点，并从该点开始反向回放。
    pub fn nearest_reverse_index(&self, current: [f32; 3]) -> Option<usize> {
        if self.len == 0 {
            return None;
        }
        let mut best = 0;
        let mut best_d2 = f32::MAX;
        let mut i = 0;
        while i < self.len {
            let p = self.points[i];
            let dx = p[0] - current[0];
            let dy = p[1] - current[1];
            let dz = p[2] - current[2];
            let d2 = dx * dx + dy * dy + dz * dz;
            if d2 < best_d2 {
                best_d2 = d2;
                best = i;
            }
            i += 1;
        }
        Some(self.len - 1 - best)
    }
}

impl<const N: usize> Default for SmartRtlPath<N> {
    fn default() -> Self {
        Self::new(1.5)
    }
}

/// Brake 模式的速度闭环目标。
#[derive(Copy, Clone, Debug, PartialEq)]
pub struct BrakeController {
    pub decel_mps2: f32,
    pub max_speed_mps: f32,
}

impl Default for BrakeController {
    fn default() -> Self {
        Self {
            decel_mps2: 7.5,
            max_speed_mps: 30.0,
        }
    }
}

impl BrakeController {
    pub fn target(&self, position_ned: [f32; 3], velocity_ned: [f32; 3]) -> GuidanceTarget {
        self.target_with_heading(position_ned, velocity_ned, [1.0, 0.0])
    }

    pub fn target_with_heading(
        &self,
        position_ned: [f32; 3],
        velocity_ned: [f32; 3],
        heading_ne: [f32; 2],
    ) -> GuidanceTarget {
        let decel = self.decel_mps2.max(0.1);
        let vx = clamp_f32(velocity_ned[0], -self.max_speed_mps, self.max_speed_mps);
        let vy = clamp_f32(velocity_ned[1], -self.max_speed_mps, self.max_speed_mps);
        let vz = clamp_f32(velocity_ned[2], -self.max_speed_mps, self.max_speed_mps);
        let stop = sqrtf(vx * vx + vy * vy + vz * vz) / decel;
        GuidanceTarget {
            position_ned: [
                position_ned[0] + 0.5 * vx * stop,
                position_ned[1] + 0.5 * vy * stop,
                position_ned[2] + 0.5 * vz * stop,
            ],
            velocity_ned: [0.0; 3],
            heading_ne,
        }
    }
}

/// Circle 模式的平面轨迹。
#[derive(Copy, Clone, Debug, PartialEq)]
pub struct CircleController {
    pub center_ne: [f32; 2],
    pub radius_m: f32,
    pub angular_speed_rad_s: f32,
    pub angle_rad: f32,
    pub altitude_m: f32,
}

impl Default for CircleController {
    fn default() -> Self {
        Self {
            center_ne: [0.0; 2],
            radius_m: 20.0,
            angular_speed_rad_s: 0.5,
            angle_rad: 0.0,
            altitude_m: 10.0,
        }
    }
}

impl CircleController {
    pub fn reset(&mut self, current_ne: [f32; 2], altitude_m: f32, heading_rad: f32) {
        let radius = self.radius_m.max(2.0);
        self.center_ne = [
            current_ne[0] - radius * cosf(heading_rad),
            current_ne[1] - radius * sinf(heading_rad),
        ];
        self.angle_rad = heading_rad;
        self.altitude_m = altitude_m;
    }

    pub fn update(&mut self, dt_s: f32) -> GuidanceTarget {
        let dt = clamp_f32(dt_s, 0.0001, 0.2);
        let radius = self.radius_m.max(2.0);
        self.angle_rad += self.angular_speed_rad_s * dt;
        let sn = sinf(self.angle_rad);
        let cs = cosf(self.angle_rad);
        GuidanceTarget {
            position_ned: [
                self.center_ne[0] + radius * cs,
                self.center_ne[1] + radius * sn,
                -self.altitude_m,
            ],
            velocity_ned: [
                -radius * self.angular_speed_rad_s * sn,
                radius * self.angular_speed_rad_s * cs,
                0.0,
            ],
            heading_ne: [cs, sn],
        }
    }
}

/// Follow 模式的目标机位置和速度。
#[derive(Copy, Clone, Debug, PartialEq)]
pub struct FollowController {
    pub offset_ned: [f32; 3],
    pub follow_radius_m: f32,
    pub max_speed_mps: f32,
}

impl Default for FollowController {
    fn default() -> Self {
        Self {
            offset_ned: [-8.0, 0.0, -5.0],
            follow_radius_m: 3.0,
            max_speed_mps: 8.0,
        }
    }
}

impl FollowController {
    pub fn target(
        &self,
        target_pos_ned: [f32; 3],
        target_vel_ned: [f32; 3],
        own_pos_ned: [f32; 3],
    ) -> GuidanceTarget {
        let desired = [
            target_pos_ned[0] + self.offset_ned[0],
            target_pos_ned[1] + self.offset_ned[1],
            target_pos_ned[2] + self.offset_ned[2],
        ];
        let dx = desired[0] - own_pos_ned[0];
        let dy = desired[1] - own_pos_ned[1];
        let dz = desired[2] - own_pos_ned[2];
        let d = sqrtf(dx * dx + dy * dy + dz * dz);
        let gain = if d > self.follow_radius_m {
            clamp_f32((d - self.follow_radius_m) / d.max(0.01), 0.0, 1.0)
        } else {
            0.0
        };
        let mut velocity = [
            target_vel_ned[0] + dx * gain,
            target_vel_ned[1] + dy * gain,
            target_vel_ned[2] + dz * gain,
        ];
        let speed = sqrtf(
            velocity[0] * velocity[0] + velocity[1] * velocity[1] + velocity[2] * velocity[2],
        );
        if speed > self.max_speed_mps {
            let scale = self.max_speed_mps / speed;
            velocity[0] *= scale;
            velocity[1] *= scale;
            velocity[2] *= scale;
        }
        let h = sqrtf(velocity[0] * velocity[0] + velocity[1] * velocity[1]);
        GuidanceTarget {
            position_ned: desired,
            velocity_ned: velocity,
            heading_ne: if h > 0.01 {
                [velocity[0] / h, velocity[1] / h]
            } else {
                [1.0, 0.0]
            },
        }
    }
}

/// Throw 模式的释放检测器。
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum ThrowState {
    Waiting,
    Detected,
    Completed,
}

#[derive(Copy, Clone, Debug, PartialEq)]
pub struct ThrowDetector {
    pub state: ThrowState,
    pub min_speed_mps: f32,
    pub min_accel_mps2: f32,
    pub elapsed_s: f32,
}

impl Default for ThrowDetector {
    fn default() -> Self {
        Self {
            state: ThrowState::Waiting,
            min_speed_mps: 3.0,
            min_accel_mps2: 12.0,
            elapsed_s: 0.0,
        }
    }
}

impl ThrowDetector {
    pub fn reset(&mut self) {
        self.state = ThrowState::Waiting;
        self.elapsed_s = 0.0;
    }

    pub fn update(
        &mut self,
        dt_s: f32,
        velocity_ned: [f32; 3],
        accel_body: [f32; 3],
    ) -> ThrowState {
        if self.state != ThrowState::Waiting {
            return self.state;
        }
        self.elapsed_s += clamp_f32(dt_s, 0.0, 0.2);
        let speed = sqrtf(
            velocity_ned[0] * velocity_ned[0]
                + velocity_ned[1] * velocity_ned[1]
                + velocity_ned[2] * velocity_ned[2],
        );
        let accel = sqrtf(
            accel_body[0] * accel_body[0]
                + accel_body[1] * accel_body[1]
                + accel_body[2] * accel_body[2],
        );
        if self.elapsed_s > 0.15 && (speed >= self.min_speed_mps || accel >= self.min_accel_mps2) {
            self.state = ThrowState::Detected;
        }
        self.state
    }
}

/// SystemID 模式的确定性多正弦激励器。
#[derive(Copy, Clone, Debug, PartialEq)]
pub struct SystemIdExcitation {
    pub elapsed_s: f32,
    pub amplitude: f32,
    pub frequency_hz: [f32; 3],
    pub duration_s: f32,
}

impl Default for SystemIdExcitation {
    fn default() -> Self {
        Self {
            elapsed_s: 0.0,
            amplitude: 0.15,
            frequency_hz: [0.35, 0.55, 0.85],
            duration_s: 30.0,
        }
    }
}

impl SystemIdExcitation {
    pub fn reset(&mut self) {
        self.elapsed_s = 0.0;
    }

    pub fn update(&mut self, dt_s: f32) -> ([f32; 3], bool) {
        self.elapsed_s += clamp_f32(dt_s, 0.0, 0.2);
        let t = self.elapsed_s;
        let amp = if t < self.duration_s {
            self.amplitude
        } else {
            0.0
        };
        let out = [
            amp * sinf(2.0 * core::f32::consts::PI * self.frequency_hz[0] * t),
            amp * sinf(2.0 * core::f32::consts::PI * self.frequency_hz[1] * t),
            amp * sinf(2.0 * core::f32::consts::PI * self.frequency_hz[2] * t),
        ];
        (out, t >= self.duration_s)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn smart_rtl_records_and_reverses_without_heap() {
        let mut path = SmartRtlPath::<3>::new(0.5);
        path.push([0.0, 0.0, -2.0]);
        path.push([0.1, 0.1, -2.0]);
        path.push([2.0, 0.0, -2.0]);
        path.push([4.0, 0.0, -2.0]);
        assert_eq!(path.len(), 3);
        assert_eq!(path.reverse_target(0), Some([4.0, 0.0, -2.0]));
        assert!(path.nearest_reverse_index([3.9, 0.0, -2.0]).is_some());
    }

    #[test]
    fn circle_and_follow_produce_bounded_targets() {
        let mut circle = CircleController::default();
        circle.reset([0.0, 0.0], 10.0, 0.0);
        let target = circle.update(0.02);
        assert!((target.position_ned[2] + 10.0).abs() < 1e-6);
        let follow = FollowController::default();
        let t = follow.target([10.0, 0.0, -4.0], [1.0, 0.0, 0.0], [0.0; 3]);
        assert!(
            sqrtf(t.velocity_ned[0] * t.velocity_ned[0] + t.velocity_ned[1] * t.velocity_ned[1])
                <= follow.max_speed_mps + 1e-4
        );
    }

    #[test]
    fn throw_detector_and_system_id_are_deterministic() {
        let mut detector = ThrowDetector::default();
        assert_eq!(
            detector.update(0.2, [4.0, 0.0, 0.0], [0.0; 3]),
            ThrowState::Detected
        );
        let mut id = SystemIdExcitation::default();
        let a = id.update(0.01).0;
        id.reset();
        let b = id.update(0.01).0;
        assert!((a[0] - b[0]).abs() < 1e-6);
    }
}
