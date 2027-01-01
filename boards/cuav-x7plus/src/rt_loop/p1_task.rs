//! P1 4 kHz 硬实时控制主环（`TIM7`）：采集 → `FastLoopKernel::step` → DShot / PWM / AM32 输出。

use core::sync::atomic::Ordering;

use embassy_time::{Duration, Instant, Ticker};
use rp_bus::{ActuatorCommand, TimestampUs};
use rp_drivers::{icm20689, icm42688p};
use rp_estimator::STANDARD_GRAVITY_MPS2;
use rp_params::CoreParams;
use rp_runtime::flight_kernel::{FastLoopInput, FastLoopKernel, FastLoopOutput};
use rp_runtime::state::{Am32DirectionJob, MotorTestCmd};

use super::control::{modify_control_input, read_control_input};
use super::executors::{P1_DT_S, P1_FREQ_HZ, P1_PERIOD_US, P2_DECIM_DIV};
use super::imu_frame::parse_imu_frames;
use super::output::X7OutputStage;
#[cfg(feature = "renode-sim")]
use super::renode as sensor_io;
use super::requests::{is_esc_passthrough_active, push_status_event};
#[cfg(not(feature = "renode-sim"))]
use super::sensors_spi as sensor_io;
use super::shared::*;
use crate::dshot_dma::{
    AM32_CMD_SAVE_SETTINGS, AM32_CMD_SET_NORMAL_DIRECTION, AM32_CMD_SET_REVERSED_DIRECTION,
};
use crate::safety_buzzer;

#[embassy_executor::task]
pub async fn p1_fast_control_task(
    mut sensors: sensor_io::RtSensors,
    mut output: X7OutputStage<'static>,
    initial_params: CoreParams,
) -> ! {
    CELLS.params.lock(|c| c.set(initial_params));

    // 全部高频控制/滤波/标定核心结构驻留 480 MHz 零等待 DTCM (0x2000_0000)
    let dtcm = init_p1_dtcm(P1DtcmState {
        kernel: FastLoopKernel::new(
            &initial_params,
            P1_FREQ_HZ,
            P2_DECIM_DIV,
            cfg!(feature = "renode-sim"),
        ),
    });
    configure_kernel(&mut dtcm.kernel, &initial_params);
    let (axi, sram4) = init_spi_dma_buffers();

    // 预填充静态 SPI 命令首字节（后续每拍仅零拷贝直发 DMA）
    axi.spi4_tx[0] = icm42688p::REG_TEMP_DATA1 | 0x80;
    axi.spi1_tx[0] = icm20689::REG_ACCEL_XOUT_H | 0x80;
    sram4.tx[0] = icm20689::REG_ACCEL_XOUT_H | 0x80;

    let mut baro = sensor_io::BaroSampler::default();
    sensor_io::start_baro_conversion(&mut sensors, axi).await;

    let dshot_rate_khz = output.dshot_rate_khz();
    let mut ticker = Ticker::every(Duration::from_micros(P1_PERIOD_US));
    let mut last_tick_us = Instant::now().as_micros();
    let mut loop_count: u32 = 0;
    let mut win_max_jitter_us: u32 = 0;
    let mut win_max_cpu_us: u32 = 0;
    let mut win_max_wall_us: u32 = 0;
    let mut win_start_loop: u32 = 0;
    let mut am32_job: Option<Am32DirectionJob> = None;

    loop {
        ticker.next().await;

        let tick_start_us = Instant::now().as_micros();
        let dt_us = tick_start_us.saturating_sub(last_tick_us);
        last_tick_us = tick_start_us;

        let jitter_us = dt_us.abs_diff(P1_PERIOD_US) as u32;
        if loop_count > 80 && jitter_us > win_max_jitter_us {
            win_max_jitter_us = jitter_us;
        }
        loop_count = loop_count.wrapping_add(1);

        // 1. 零等待拉取参数热更新与控制命令
        apply_pending_commands(&mut dtcm.kernel, tick_start_us);

        // 2. SPI 采集（真机：三总线并行 DMA；Renode：硬件 SPI4 同步传输）
        let imu_ok = sensor_io::read_imu_bursts(&mut sensors, axi, sram4).await;
        // MS5611（真机 100 Hz 错峰每 40 拍；Renode 200 Hz 下每 10 拍 = 10 Hz 完整 D1/D2）
        let baro_raw = baro.poll(&mut sensors, axi, loop_count).await;
        let spi1_mag_raw = sensor_io::poll_spi1_mag(&mut sensors, axi, loop_count).await;

        // --- 纯 CPU 计算段计时起点（不含 DMA 异步等待） ---
        let cpu_start_us = Instant::now().as_micros();

        // 3. 解析三路 IMU 帧并交给 rp-runtime FastLoopKernel
        let raw_imus = parse_imu_frames(imu_ok, axi, sram4, TimestampUs(tick_start_us));
        let ctrl = read_control_input();
        let safety_engaged = safety_buzzer::is_safety_engaged();
        let pwr = rp_hal_stm32::power_adc::read_power_readings();
        let cpu_us = Instant::now().as_micros().saturating_sub(cpu_start_us) as u32;
        win_max_cpu_us = win_max_cpu_us.max(cpu_us);
        let fast_input = FastLoopInput {
            raw_imus,
            timestamp_us: tick_start_us,
            gyro: raw_imus[0].map(|x| x.gyro.raw).unwrap_or([0.0; 3]),
            accel: raw_imus[0]
                .map(|x| x.accel.raw)
                .unwrap_or([0.0, 0.0, -STANDARD_GRAVITY_MPS2]),
            anchor: LINK.eskf_to_p1.lock(|c| c.get()),
            ctrl,
            safety_engaged,
            board_5v: pwr.vdd_5v_v,
            dshot_rate_khz,
            baro_raw,
            spi1_mag_raw,
            p1_max_jitter_us: win_max_jitter_us,
            p1_max_cpu_us: win_max_cpu_us,
            p1_max_wall_us: win_max_wall_us,
            temp_c: raw_imus[0].map(|x| x.temp_c).unwrap_or(25.0),
            dt_s: P1_DT_S,
            armed: dtcm.kernel.is_armed(),
            esc_passthrough_active: is_esc_passthrough_active(),
        };
        let out = dtcm.kernel.step(&fast_input);
        publish_kernel_events(&out);
        let act_cmd = out.act_cmd;
        let mtest_active = out.motor_test_active && !act_cmd.armed;
        if am32_job.is_none() {
            am32_job = accept_am32_request(
                &mut dtcm.kernel,
                act_cmd.armed,
                safety_engaged,
                dshot_rate_khz,
            );
        }
        let cpu_us = Instant::now().as_micros().saturating_sub(cpu_start_us) as u32;
        win_max_cpu_us = win_max_cpu_us.max(cpu_us);

        // 4. 硬件输出：DShot600/300/150 DMA（异步不阻塞 CPU）或 400 Hz PWM
        dispatch_outputs(
            &mut output,
            &mut am32_job,
            &act_cmd,
            mtest_active,
            safety_engaged,
            &out.motor_test_pwm16,
        )
        .await;

        let wall_us = Instant::now().as_micros().saturating_sub(tick_start_us) as u32;
        win_max_wall_us = win_max_wall_us.max(wall_us);
        if let Some(pkt) = out.decim_pkt {
            LINK.imu_to_p2.signal(pkt);
            // 抖动与耗时峰值按 1 s 窗口统计；本窗末值已随上面的包送给 P2。
            if loop_count.wrapping_sub(win_start_loop) >= P1_FREQ_HZ as u32 {
                win_start_loop = loop_count;
                win_max_jitter_us = 0;
                win_max_cpu_us = 0;
                win_max_wall_us = 0;
            }
        }
    }
}

fn apply_pending_commands(kernel: &mut FastLoopKernel, tick_start_us: u64) {
    if let Some((new_params, gens)) = CMD.p1_params.try_take() {
        kernel.apply_params_with_generations(&new_params, &gens);
        // 用实际生效的参数（未变分组的字段保持旧值）配置陷波与舵机通道。
        let applied = kernel.params;
        configure_kernel(kernel, &applied);
    }
    if let Some(cmd) = CMD.calibration.try_take() {
        if let Some(ev) = kernel.handle_cal_command(cmd) {
            let _ = QUEUES.cal_events.try_send(ev);
        }
    }
    if let Some(cmd) = CMD.motor_test.try_take() {
        match cmd {
            MotorTestCmd::Start(req) => {
                let _ =
                    kernel.start_motor_test(req, safety_buzzer::is_safety_engaged(), tick_start_us);
            }
            MotorTestCmd::Stop => kernel.stop_motor_test(),
        }
    }
}

/// 把内核输出的解锁清除、蜂鸣音、标定与状态事件分发出去。
fn publish_kernel_events(out: &FastLoopOutput) {
    if out.arm_request_clear {
        modify_control_input(|ci| ci.arm_request = false);
    }
    if let Some(armed) = out.system_armed_change {
        safety_buzzer::set_system_armed(armed);
    }
    if let Some(tone) = out.tone {
        safety_buzzer::play_tone(to_hal_tone(tone));
    }
    if let Some(ev) = out.cal_event {
        let _ = QUEUES.cal_events.try_send(ev);
    }
    for ev in out.status_events.into_iter().flatten() {
        push_status_event(ev.0, ev.1);
    }
}

/// 空闲时接收一条 AM32 转向请求；仅在未解锁、安全开关关闭且使用 DShot 时接受。
fn accept_am32_request(
    kernel: &mut FastLoopKernel,
    armed: bool,
    safety_engaged: bool,
    dshot_rate_khz: u16,
) -> Option<Am32DirectionJob> {
    let req = CMD.am32_direction.try_take()?;
    if !armed && !safety_engaged && dshot_rate_khz > 0 {
        kernel.motor_test.stop();
        Some(Am32DirectionJob {
            motor_mask: req.motor_mask,
            command: if req.reversed {
                AM32_CMD_SET_REVERSED_DIRECTION
            } else {
                AM32_CMD_SET_NORMAL_DIRECTION
            },
            frames_left: 6,
            wait_ticks: 0,
        })
    } else {
        push_status_event(4, "AM32 direction rejected: DShot/safety gate");
        None
    }
}

/// 本拍的唯一一次硬件输出。若后台正在执行 AM32 单线 Bootloader 参数直读/直写，且当前处于
/// 未解锁安全态，暂停对 TIM5/PH10..PI0 的任何访问并确认交出引脚控制权。
async fn dispatch_outputs(
    output: &mut X7OutputStage<'static>,
    am32_job: &mut Option<Am32DirectionJob>,
    act_cmd: &ActuatorCommand,
    mtest_active: bool,
    safety_engaged: bool,
    test_pwm16: &[u16; 16],
) {
    let passthrough_active = CMD.passthrough_req.load(Ordering::Acquire)
        && !act_cmd.armed
        && !mtest_active
        && !safety_engaged;
    if passthrough_active {
        *am32_job = None;
        CMD.passthrough_ack.store(true, Ordering::Release);
        return;
    }
    CMD.passthrough_ack.store(false, Ordering::Release);
    let aux_ov = if !act_cmd.armed && !safety_engaged {
        CELLS.aux_servo.lock(|c| c.get())
    } else {
        [0u16; 4]
    };
    if step_am32_job(output, am32_job).await {
        // 配置帧已经由上面的 DShot 输出发出，本拍不再叠加普通 PWM/DShot 帧。
    } else if mtest_active {
        output.apply_motor_test(test_pwm16).await;
    } else {
        output.apply_normal(act_cmd, aux_ov).await;
    }
}

/// 推进 AM32 配置任务一拍；返回 `true` 表示本拍输出被配置流程占用。
async fn step_am32_job(
    output: &mut X7OutputStage<'static>,
    am32_job: &mut Option<Am32DirectionJob>,
) -> bool {
    let Some(mut job) = *am32_job else {
        return false;
    };
    if job.wait_ticks > 0 {
        // 等待间隔期间绝不能发 DShot 0 帧，否则 AM32 会把 command_count 清零。
        job.wait_ticks -= 1;
        *am32_job = Some(job);
        true
    } else if output.apply_am32_command(job.motor_mask, job.command).await {
        if job.frames_left > 1 {
            job.frames_left -= 1;
            job.wait_ticks = 3;
            *am32_job = Some(job);
        } else if job.command == AM32_CMD_SAVE_SETTINGS {
            *am32_job = None;
            push_status_event(6, "AM32 direction saved");
        } else {
            job.command = AM32_CMD_SAVE_SETTINGS;
            job.frames_left = 6;
            job.wait_ticks = 20;
            *am32_job = Some(job);
        }
        true
    } else {
        *am32_job = None;
        push_status_event(4, "AM32 direction rejected: PWM output");
        false
    }
}

/// 共享内核构造/热更新时不覆盖的板级设置：陷波器平滑、谐波掩码与频率范围，电机测试的舵机通道。
fn configure_kernel(kernel: &mut FastLoopKernel, params: &CoreParams) {
    kernel.notch.set_freq_smoothing(0.15);
    kernel
        .notch
        .set_harmonic_mask(params.ins_hntch_hmncs as u32);
    kernel.notch.set_freq_bounds(45.0, P1_FREQ_HZ * 0.45);
    kernel
        .motor_test
        .set_servo_channels(kernel.allocator.bipolar_servo_mask());
}
