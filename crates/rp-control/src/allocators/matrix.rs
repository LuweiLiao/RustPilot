//! 单一职责：通用 4×N 效率矩阵控制分配器（PX4 `ControlAllocation` 同款）。
//!
//! - 效率矩阵 `B` 把归一化执行器指令 `u[0..N]` 映射为 `[roll, pitch, yaw, thrust]`；
//! - 健康掩码感知的阻尼伪逆只在 `feedback.healthy_mask` 或 `B` 变化时重算，常规节拍只做 `O(N)` 乘加；
//! - 顺序优先级去饱和：全健康时先让推力、再让偏航（电机失效后偏航优先级最低），最后才按比例缩小滚转/俯仰，并给出逐轴饱和标志；
//! - 电机失效后失效列清零、输出强制为 0，剩余电机重新求解（六/八旋翼保四轴，四旋翼放弃偏航）。

use rp_math::clamp_f32;

use super::matrix_solver::{axpy, build_pinv, desaturation_gain, PinvMode};
use crate::{ActuatorFeedback, AllocationStatus, ControlAllocator, ControlWrench};

const ROLL: usize = 0;
const PITCH: usize = 1;
const YAW: usize = 2;
const THRUST: usize = 3;
/// 判定某轴被去饱和改动、或最终裁剪生效的阈值
const SAT_EPS: f32 = 1e-5;
/// 默认相对阻尼：`lambda = 1e-5 * trace(B B^T) / 4`，对 `B u` 的复现误差 < 1e-4
pub const DEFAULT_PINV_DAMPING: f32 = 1e-5;

/// 单个电机的 ArduPilot 风格混控因子（`add_motor_raw(roll, pitch, yaw)` 同义，推力因子默认 1）
#[derive(Copy, Clone, Debug, PartialEq)]
pub struct MotorGeometry {
    pub roll: f32,
    pub pitch: f32,
    pub yaw: f32,
    pub thrust: f32,
}

impl MotorGeometry {
    /// 由滚转/俯仰/偏航因子构造（推力因子 1.0）
    pub const fn new(roll: f32, pitch: f32, yaw: f32) -> Self {
        Self {
            roll,
            pitch,
            yaw,
            thrust: 1.0,
        }
    }

    /// 按 ArduPilot `add_motor(angle_deg, yaw_factor)` 由机臂角度构造：
    /// `roll = cos(angle + 90°)`，`pitch = cos(angle)`（0° 为机头，顺时针为正）
    pub fn from_angle_deg(angle_deg: f32, yaw: f32) -> Self {
        let rad = angle_deg.to_radians();
        let (s, c) = libm::sincosf(rad);
        Self::new(-s, c, yaw)
    }
}

/// 分配器的机架来源（决定 `DynamicAllocator` 电机恢复健康后能否退回原版混控器）
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum MatrixFrame {
    QuadX,
    QuadPlus,
    HexaX,
    OctoX,
    Y6,
    CoaxOcto,
    Custom,
}

/// 通用效率矩阵控制分配器（`N <= 16`，零堆分配）
#[derive(Copy, Clone, Debug)]
pub struct MatrixAllocator<const N: usize> {
    b: [[f32; N]; 4],
    pinv: [[f32; 4]; N],
    motor_count: usize,
    frame: MatrixFrame,
    u_min: f32,
    u_max: f32,
    thrust_priority: f32,
    damping: f32,
    cached_mask: u16,
    mode: PinvMode,
    dirty: bool,
    rebuilds: u32,
}

impl<const N: usize> MatrixAllocator<N> {
    /// 直接以 `4 x N` 效率矩阵构造（前 `motor_count` 列有效，其余列视为未安装）
    pub fn from_effectiveness(b: [[f32; N]; 4], motor_count: usize) -> Self {
        const {
            assert!(N != 0, "MatrixAllocator needs at least one actuator");
            assert!(N <= 16, "MatrixAllocator supports at most 16 actuators");
        };
        let count = motor_count.min(N);
        let mut b = b;
        for row in b.iter_mut() {
            for slot in row.iter_mut().skip(count) {
                *slot = 0.0;
            }
        }
        Self {
            b,
            pinv: [[0.0; 4]; N],
            motor_count: count,
            frame: MatrixFrame::Custom,
            u_min: 0.0,
            u_max: 1.0,
            thrust_priority: 0.0,
            damping: DEFAULT_PINV_DAMPING,
            cached_mask: 0,
            mode: PinvMode::Degenerate,
            dirty: true,
            rebuilds: 0,
        }
    }

    /// 由 ArduPilot 混控因子构造：`B` 的每一行取对应因子列并除以其平方和，
    /// 因此对称机架在全健康时 `pinv(B)` 精确等于 ArduPilot 混控矩阵 `[roll | pitch | yaw | thrust]`。
    pub fn custom(geometry: &[MotorGeometry]) -> Self {
        Self::from_geometry(MatrixFrame::Custom, geometry)
    }

    pub(super) fn from_geometry(frame: MatrixFrame, geometry: &[MotorGeometry]) -> Self {
        let count = geometry.len().min(N);
        let mut norms = [0.0f32; 4];
        for g in geometry.iter().take(count) {
            norms[ROLL] += g.roll * g.roll;
            norms[PITCH] += g.pitch * g.pitch;
            norms[YAW] += g.yaw * g.yaw;
            norms[THRUST] += g.thrust * g.thrust;
        }
        let mut b = [[0.0f32; N]; 4];
        for (i, g) in geometry.iter().take(count).enumerate() {
            let factors = [g.roll, g.pitch, g.yaw, g.thrust];
            for axis in 0..4 {
                if norms[axis] > 1e-9 {
                    b[axis][i] = factors[axis] / norms[axis];
                }
            }
        }
        let mut alloc = Self::from_effectiveness(b, count);
        alloc.frame = frame;
        alloc
    }

    /// 设置执行器上下限（默认 `[0.0, 1.0]`）
    pub fn with_bounds(mut self, u_min: f32, u_max: f32) -> Self {
        let lo = clamp_f32(u_min, -1.0, 1.0);
        self.u_min = lo;
        self.u_max = clamp_f32(u_max, lo, 1.0);
        self
    }

    /// 设置推力优先权重 `[0.0, 1.0]`：0（默认，ArduPilot 行为）先让推力保姿态；1 尽量保推力、改缩姿态力矩
    pub fn with_thrust_priority(mut self, weight: f32) -> Self {
        self.thrust_priority = clamp_f32(weight, 0.0, 1.0);
        self
    }

    /// 设置伪逆相对阻尼系数（`[0.0, 0.1]`）
    pub fn with_damping(mut self, damping: f32) -> Self {
        self.damping = clamp_f32(damping, 0.0, 0.1);
        self.dirty = true;
        self
    }

    /// 在线替换效率矩阵（下一拍重算伪逆）
    pub fn set_effectiveness(&mut self, b: [[f32; N]; 4]) {
        self.b = b;
        for row in self.b.iter_mut() {
            for slot in row.iter_mut().skip(self.motor_count) {
                *slot = 0.0;
            }
        }
        self.dirty = true;
    }

    pub const fn effectiveness(&self) -> &[[f32; N]; 4] {
        &self.b
    }

    /// 当前缓存的伪逆（第 `i` 行为电机 `i` 对 `[roll, pitch, yaw, thrust]` 的混控系数）
    pub const fn pseudo_inverse(&self) -> &[[f32; 4]; N] {
        &self.pinv
    }

    pub const fn motor_count(&self) -> usize {
        self.motor_count
    }

    pub const fn frame(&self) -> MatrixFrame {
        self.frame
    }

    /// 当前伪逆保留的控制轴
    pub const fn solver_mode(&self) -> PinvMode {
        self.mode
    }

    /// 伪逆累计重算次数（验证常规节拍不重算）
    pub const fn pinv_rebuild_count(&self) -> u32 {
        self.rebuilds
    }

    /// 机架全部电机对应的掩码位
    pub const fn motor_bits(&self) -> u16 {
        if self.motor_count >= 16 {
            u16::MAX
        } else {
            ((1u32 << self.motor_count) - 1) as u16
        }
    }

    /// 上一次求解所用的健康掩码（仅含机架电机位）
    pub const fn active_mask(&self) -> u16 {
        self.cached_mask
    }

    /// 计算 `B * u` 得到执行器指令实际产生的 `[roll, pitch, yaw, thrust]`
    pub fn achieved_wrench(&self, u: &[f32; 16]) -> [f32; 4] {
        let mut v = [0.0f32; 4];
        for (axis, slot) in v.iter_mut().enumerate() {
            for (i, &ui) in u.iter().enumerate().take(N) {
                *slot += self.b[axis][i] * ui;
            }
        }
        v
    }

    /// 掩码或 `B` 变化时重算伪逆（其余节拍直接复用缓存）
    fn refresh(&mut self, mask: u16) {
        if self.dirty || mask != self.cached_mask {
            self.mode = build_pinv(&self.b, mask, self.damping, &mut self.pinv);
            self.cached_mask = mask;
            self.dirty = false;
            self.rebuilds = self.rebuilds.wrapping_add(1);
        }
    }

    fn column(&self, axis: usize) -> [f32; N] {
        let mut c = [0.0f32; N];
        for (slot, row) in c.iter_mut().zip(self.pinv.iter()) {
            *slot = row[axis];
        }
        c
    }

    /// PX4 式两段去饱和：沿 `d` 施加增益并限制在 `[k_lo, k_hi]`，返回累计施加的增益
    fn desaturate(&self, u: &mut [f32; N], d: &[f32; N], weight: f32, k_lo: f32, k_hi: f32) -> f32 {
        let (lo, hi) = self.bounds();
        let k1 = clamp_f32(weight * desaturation_gain(d, u, &lo, &hi), k_lo, k_hi);
        axpy(u, k1, d);
        let k2 = clamp_f32(
            0.5 * weight * desaturation_gain(d, u, &lo, &hi),
            k_lo - k1,
            k_hi - k1,
        );
        axpy(u, k2, d);
        k1 + k2
    }

    fn bounds(&self) -> ([f32; N], [f32; N]) {
        let mut lo = [0.0f32; N];
        let mut hi = [0.0f32; N];
        for i in 0..self.motor_count {
            if (self.cached_mask & (1u16 << i)) != 0 {
                lo[i] = self.u_min;
                hi[i] = self.u_max;
            }
        }
        (lo, hi)
    }
}

impl<const N: usize> ControlAllocator for MatrixAllocator<N> {
    fn allocate(
        &mut self,
        wrench: &ControlWrench,
        feedback: &ActuatorFeedback,
        out_actuators: &mut [f32; 16],
    ) -> AllocationStatus {
        *out_actuators = [0.0; 16];
        self.refresh(feedback.healthy_mask & self.motor_bits());
        let v = [
            clamp_f32(wrench.torque_body[0], -1.0, 1.0),
            clamp_f32(wrench.torque_body[1], -1.0, 1.0),
            clamp_f32(wrench.torque_body[2], -1.0, 1.0),
            clamp_f32(wrench.force_body[2], 0.0, 1.0),
        ];
        let cols = [
            self.column(ROLL),
            self.column(PITCH),
            self.column(YAW),
            self.column(THRUST),
        ];
        let mut u = [0.0f32; N];
        for axis in 0..4 {
            axpy(&mut u, v[axis], &cols[axis]);
        }

        // 全健康（ArduPilot 行为）：1) 先让推力 → 2) 再让偏航 → 3) 推力补位；
        // 失效重构态：偏航优先级最低，1) 先让偏航 → 2) 再让推力（保滚转/俯仰/推力，放弃偏航）。
        // 之后 4) 按比例缩小滚转/俯仰 → 5) 推力兜底。
        let keep_t = 1.0 - self.thrust_priority;
        let reconfigured = self.cached_mask != self.motor_bits();
        let mut thrust = v[THRUST];
        let mut dy = 0.0f32;
        if reconfigured {
            dy = self.desaturate(&mut u, &cols[YAW], 1.0, -1.0 - v[YAW], 1.0 - v[YAW]);
        }
        thrust += self.desaturate(&mut u, &cols[THRUST], keep_t, -thrust, 1.0 - thrust);
        if !reconfigured {
            dy = self.desaturate(&mut u, &cols[YAW], 1.0, -1.0 - v[YAW], 1.0 - v[YAW]);
            thrust += self.desaturate(&mut u, &cols[THRUST], keep_t, -thrust, 1.0 - thrust);
        }
        let mut rp = [0.0f32; N];
        for (i, slot) in rp.iter_mut().enumerate() {
            *slot = v[ROLL] * cols[ROLL][i] + v[PITCH] * cols[PITCH][i];
        }
        let k_rp = self.desaturate(&mut u, &rp, 1.0, -1.0, 0.0);
        thrust += self.desaturate(&mut u, &cols[THRUST], 1.0, -thrust, 1.0 - thrust);

        let attitude_lost = self.mode == PinvMode::Degenerate;
        let mut status = AllocationStatus {
            thrust_saturated: libm::fabsf(thrust - v[THRUST]) > SAT_EPS,
            roll_saturated: libm::fabsf(v[ROLL]) > SAT_EPS && (k_rp < -SAT_EPS || attitude_lost),
            pitch_saturated: libm::fabsf(v[PITCH]) > SAT_EPS && (k_rp < -SAT_EPS || attitude_lost),
            // 偏航不可控（四旋翼单发失效等）时偏航恒视为饱和，防止偏航积分器失控累积
            yaw_saturated: libm::fabsf(dy) > SAT_EPS || self.mode != PinvMode::Full,
        };

        let (lo, hi) = self.bounds();
        let mut clipped = false;
        for i in 0..N {
            let healthy = i < self.motor_count && (self.cached_mask & (1u16 << i)) != 0;
            let c = if healthy {
                clamp_f32(u[i], lo[i], hi[i])
            } else {
                0.0
            };
            clipped |= healthy && libm::fabsf(c - u[i]) > SAT_EPS;
            out_actuators[i] = c;
        }
        if clipped {
            status = AllocationStatus {
                thrust_saturated: true,
                roll_saturated: true,
                pitch_saturated: true,
                yaw_saturated: true,
            };
        }
        status
    }
}
