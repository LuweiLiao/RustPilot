#![no_std]
#![no_main]
//! Pixhawk 6X (STM32H753 @ 480 MHz) 最小启动固件：1 kHz P1 / 500 Hz P2 内核节拍、
//! USART2 MAVLink2 遥测与 IWDG。不驱动传感器与任何输出，安全开关视为接通，无法解锁。

mod board_generated;
mod clocks;

use core::cell::Cell;
use core::fmt::Write as _;
use core::mem::MaybeUninit;
use core::panic::PanicInfo;

use board_generated::{BoardUartDesc, BOARD_ID, BOARD_NAME};
use embassy_executor::Spawner;
use embassy_futures::join::join;
use embassy_stm32::usart::{BufferedUart, BufferedUartTx, Config as UartConfig};
use embassy_stm32::{bind_interrupts, peripherals, usart};
use embassy_time::{Duration, Instant, Ticker};
use embedded_io_async::Write as _;
use rp_ap_compat::mavlink_ext::{encode_statustext, MAV_SEVERITY_INFO};
use rp_ap_compat::telemetry::{self, TelemetryLinkKind};
use rp_params::CoreParams;
use rp_runtime::flight_kernel::{FastLoopInput, FastLoopKernel, SlowLoopInput, SlowLoopKernel};
use rp_runtime::rc::RcStickStateMachine;
use rp_runtime::state::{BoardHwSummary, PowerReadings, RtControlInput, RtSnapshot};

const P1_HZ: u32 = 1000;
const P2_DECIM: u8 = 2;
const TELEM_STEP_MS: u64 = 200;

const fn usart2() -> &'static BoardUartDesc {
    let mut i = 0;
    while !matches!(board_generated::UARTS[i].periph.as_bytes(), b"USART2") {
        i += 1;
    }
    &board_generated::UARTS[i]
}
const TELEM: &BoardUartDesc = usart2();
// 下面按类型取用的引脚必须与 board.toml 一致。
const _: () = assert!(matches!(TELEM.tx_pin.unwrap().as_bytes(), b"PD5"));
const _: () = assert!(matches!(TELEM.rx_pin.unwrap().as_bytes(), b"PA3"));

bind_interrupts!(struct Irqs {
    USART2 => usart::BufferedInterruptHandler<peripherals::USART2>;
});

// Bootloader 跳转过来时可能留有 BASEPRI / CONTROL 状态。
core::arch::global_asm!(
    ".global __pre_init",
    ".type __pre_init, %function",
    ".thumb_func",
    "__pre_init:",
    "  cpsid i",
    "  movs r0, #0",
    "  msr basepri, r0",
    "  msr control, r0",
    "  isb",
    "  bx lr",
);

struct Kernels {
    fast: FastLoopKernel,
    slow: SlowLoopKernel,
}

#[link_section = ".dtcm"]
static mut KERNELS: MaybeUninit<Kernels> = MaybeUninit::uninit();

/// # Safety
/// 整个程序只能调用一次。
unsafe fn init_kernels(params: &CoreParams) -> &'static mut Kernels {
    (*core::ptr::addr_of_mut!(KERNELS)).write(Kernels {
        fast: FastLoopKernel::new(params, P1_HZ as f32, P2_DECIM, false),
        slow: SlowLoopKernel::new(params, f32::from(P2_DECIM) / P1_HZ as f32),
    })
}

#[embassy_executor::main]
async fn main(_spawner: Spawner) {
    // Safety: `VTOR_ADDR` 与链接脚本的 FLASH 起点同由 board.toml 生成。
    unsafe { rp_hal_stm32::boot::bootloader_handoff_reset_and_vtor(board_generated::VTOR_ADDR) };
    let p = embassy_stm32::init(clocks::config());
    rp_hal_stm32::boot::init_iwdg();

    let mut params = CoreParams::const_default();
    params.brd_type = BOARD_ID;
    // Safety: `main` 只执行一次。
    let kernels = unsafe { init_kernels(&params) };

    let mut uart_cfg = UartConfig::default();
    uart_cfg.baudrate = const { TELEM.default_baud.unwrap() };
    let (mut tx_buf, mut rx_buf) = ([0u8; 256], [0u8; 64]);
    let uart = BufferedUart::new(
        p.USART2,
        p.PA3,
        p.PD5,
        &mut tx_buf,
        &mut rx_buf,
        Irqs,
        uart_cfg,
    )
    .unwrap();
    // 接收半边保留到固件结束；drop 会把 RX 引脚断开。
    let (mut tx, _rx) = uart.split();

    let snapshot = Cell::new(RtSnapshot::default());
    join(
        control_loop(kernels, &params, &snapshot),
        telemetry_loop(&mut tx, &params, &snapshot),
    )
    .await;
}

/// 1 kHz P1；每 `P2_DECIM` 拍运行一次 P2 并喂狗，任一环停摆都会触发复位。
async fn control_loop(k: &mut Kernels, params: &CoreParams, snapshot: &Cell<RtSnapshot>) -> ! {
    let mut sticks = RcStickStateMachine::new();
    let mut ctrl = RtControlInput::default();
    ctrl.rc.failsafe = true; // 未接收机：按失控处理
    let mut anchor = FastLoopInput::default().anchor;
    let mut ticker = Ticker::every(Duration::from_hz(u64::from(P1_HZ)));
    loop {
        ticker.next().await;
        let now_us = Instant::now().as_micros();
        let out = k.fast.step(&FastLoopInput {
            timestamp_us: now_us,
            anchor,
            ctrl,
            dt_s: 1.0 / P1_HZ as f32,
            ..FastLoopInput::default()
        });
        if out.arm_request_clear {
            ctrl.arm_request = false;
        }
        let Some(pkt) = out.decim_pkt else { continue };
        let slow = k.slow.step(&SlowLoopInput {
            timestamp_us: pkt.timestamp_us,
            pkt,
            ctrl,
            ..SlowLoopInput::default()
        });
        anchor = slow.anchor;
        snapshot.set(slow.snapshot);
        let actions = sticks.update(
            &ctrl.rc,
            &ctrl.rc_channels_us,
            params,
            k.slow.vehicle_class,
            slow.snapshot.safety_engaged,
            now_us,
        );
        ctrl.emergency_stop = actions.emergency_stop.unwrap_or(ctrl.emergency_stop);
        ctrl.arm_request = actions.arm_request.unwrap_or(ctrl.arm_request);
        if let Some(mode) = actions.mode_switch {
            k.slow.request_mode_switch(mode);
        }
        rp_hal_stm32::boot::kick_iwdg();
    }
}

/// 5 Hz 节拍的 MAVLink2 周期遥测（心跳 1 Hz），首拍前发板卡标识。
async fn telemetry_loop(
    tx: &mut BufferedUartTx<'_>,
    params: &CoreParams,
    snapshot: &Cell<RtSnapshot>,
) -> ! {
    let board = BoardHwSummary {
        uid_words: rp_hal_stm32::boot::read_stm32_uid_words(),
        ..BoardHwSummary::default()
    }
    .to_telemetry_board_info(
        "RustPilot (v1.0.0) bringup",
        "ChibiOS-compat: RustPilot STM32H753 480MHz",
        BOARD_NAME,
        false,
        false,
    );
    let sys_id = params.sysid_thismav.max(1);
    let power = PowerReadings::zeroed();
    let mut seq = 0u8;
    let mut frame = [0u8; 280];
    let mut hello: heapless::String<50> = heapless::String::new();
    let _ = write!(hello, "{BOARD_NAME} BRD_TYPE={BOARD_ID}");
    if let Some(n) = encode_statustext(sys_id, 1, seq, MAV_SEVERITY_INFO, &hello, &mut frame) {
        seq = seq.wrapping_add(1);
        let _ = tx.write_all(&frame[..n]).await;
    }

    let mut batch: heapless::Vec<u8, 2048> = heapless::Vec::new();
    let mut ticker = Ticker::every(Duration::from_millis(TELEM_STEP_MS));
    let mut tick = 0u32;
    loop {
        ticker.next().await;
        let snap = snapshot.get();
        let input = snap.to_telemetry_input(&power, false, snap.rc_rssi, 0, 0);
        batch.clear();
        telemetry::emit_periodic_telemetry(
            TelemetryLinkKind::TelemRadio,
            tick,
            Instant::now().as_millis() as u32,
            sys_id,
            &mut seq,
            &input,
            params,
            &board,
            // 放不下时整帧丢弃，不发送半帧。
            |f| {
                let _ = batch.extend_from_slice(f);
            },
        );
        let _ = tx.write_all(&batch).await;
        tick = tick.wrapping_add(1);
    }
}

#[panic_handler]
fn panic(_info: &PanicInfo) -> ! {
    cortex_m::interrupt::disable();
    cortex_m::peripheral::SCB::sys_reset();
}

#[cortex_m_rt::exception]
unsafe fn HardFault(_frame: &cortex_m_rt::ExceptionFrame) -> ! {
    cortex_m::peripheral::SCB::sys_reset();
}
