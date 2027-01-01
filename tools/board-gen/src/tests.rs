use std::fs;
use std::path::PathBuf;

use super::*;

const BOARDS: [&str; 6] = [
    "cuav-x7plus",
    "gd32-h757-fc",
    "imxrt-rt1062-fc",
    "imxrt-rt1176-fc",
    "sitl-generic",
    "stm32-pixhawk6x",
];

fn board_file(board: &str, file: &str) -> String {
    let path = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("../../boards")
        .join(board)
        .join(file);
    fs::read_to_string(&path).unwrap_or_else(|e| panic!("{}: {e}", path.display()))
}

fn load(board: &str) -> BoardSpec {
    parse_board_toml(&board_file(board, "board.toml")).unwrap()
}

/// 改坏真实的 X7+ 配置，断言指定规则报错。
fn assert_rejected(rule: &str, break_it: impl FnOnce(&mut BoardSpec)) {
    let mut spec = load("cuav-x7plus");
    break_it(&mut spec);
    let errors = validate_board(&spec).unwrap_err();
    assert!(
        errors.iter().any(|e| e.starts_with(rule)),
        "expected {rule}, got {errors:?}"
    );
}

#[test]
fn all_real_boards_validate() {
    for board in BOARDS {
        let result = validate_board(&load(board));
        assert!(result.is_ok(), "{board}: {result:?}");
    }
}

#[test]
fn x7plus_matches_hardware_facts() {
    let spec = load("cuav-x7plus");
    assert_eq!(spec.board.arch, "stm32h743bi");
    assert_eq!(spec.board.board_id, 1010);
    assert!(spec.imu.iter().all(|i| i.sample_rate_hz == 4000));
    let telem1 = spec.uart.iter().find(|u| u.ap_serial_index == 1).unwrap();
    assert_eq!(telem1.default_baud, Some(57_600));
}

#[test]
fn generated_memory_x_matches_x7plus_layout() {
    let generated = generate_memory_x(&load("cuav-x7plus")).unwrap();
    let directives = linker_directives(&generated);
    for expected in [
        "FLASH : ORIGIN = 0x08020000, LENGTH = 1920K",
        "DTCM : ORIGIN = 0x20000000, LENGTH = 128K",
        "RAM : ORIGIN = 0x24000000, LENGTH = 512K",
        "SRAM4 : ORIGIN = 0x38000000, LENGTH = 64K",
        ".dtcm (NOLOAD) : ALIGN(8)",
        ".sram4 (NOLOAD) : ALIGN(8)",
    ] {
        assert!(
            directives.iter().any(|l| l.contains(expected)),
            "missing linker directive `{expected}` in {directives:?}"
        );
    }
    let pixhawk = generate_memory_x(&load("stm32-pixhawk6x")).unwrap();
    assert!(pixhawk.contains("FLASH : ORIGIN = 0x08020000, LENGTH = 1920K"));
}

#[test]
fn memory_x_requires_flash_section() {
    assert!(generate_memory_x(&load("sitl-generic")).is_none());
}

#[test]
fn generated_rust_exposes_constants() {
    let code = generate_board_rs(&load("cuav-x7plus"));
    for expected in [
        "pub const BOARD_NAME: &str = \"CUAV-X7Plus\";",
        "pub const BOARD_ID: u16 = 1010;",
        "pub const HSE_HZ: u32 = 16000000;",
        "pub const VTOR_ADDR: u32 = 0x08020000;",
        "pub const DMA_NOCACHE_BYTES: u64 = 65536;",
        "pub const IMU_COUNT: usize = 3;",
        "pub const PWM_CHANNEL_COUNT: usize = 14;",
    ] {
        assert!(code.contains(expected), "missing {expected}");
    }
    assert!(!code.contains("#!["), "include! rejects inner attributes");
}

#[test]
fn file_generation_writes_outputs() {
    let out = std::env::temp_dir().join(format!("board-gen-test-{}", std::process::id()));
    fs::create_dir_all(&out).unwrap();
    let toml =
        PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../boards/cuav-x7plus/board.toml");
    generate_from_file_to_out_dir(toml, &out).unwrap();
    assert!(out.join("board_gen.rs").is_file());
    assert!(out.join("memory.x").is_file());
    fs::remove_dir_all(&out).unwrap();
}

#[test]
fn unknown_key_is_rejected() {
    let text = board_file("sitl-generic", "board.toml").replace("hse_hz", "hse_mhz");
    assert!(matches!(
        parse_board_toml(&text),
        Err(BoardGenError::Parse(_))
    ));
}

#[test]
fn rejects_pin_conflict() {
    assert_rejected("[R01]", |s| s.uart[1].tx_pin = Some("pa15".into()));
}

#[test]
fn rejects_dma_conflict() {
    assert_rejected("[R02]", |s| s.imu[1].dma_tx = s.imu[0].dma_tx.clone());
}

#[test]
fn rejects_spi6_on_dma1_and_bdma_elsewhere() {
    assert_rejected("[R03]", |s| s.imu[2].dma_tx = Some("DMA1_CH5".into()));
    assert_rejected("[R03]", |s| s.imu[0].dma_tx = Some("BDMA_CH2".into()));
}

#[test]
fn rejects_duplicate_timer() {
    assert_rejected("[R04]", |s| s.pwm_group[1].timer = "TIM5".into());
}

#[test]
fn rejects_bad_servo_mapping() {
    assert_rejected("[R05]", |s| s.pwm_group[0].channels[0] = 17);
    assert_rejected("[R05]", |s| s.pwm_group[1].channels[0] = 1);
    assert_rejected("[R05]", |s| s.pwm_group[0].pins.truncate(3));
}

#[test]
fn rejects_non_power_of_two_mpu_region() {
    assert_rejected("[R06]", |s| s.memory.dma_nocache_kb = 48);
    assert_rejected("[R06]", |s| s.memory.dma_nocache_kb = 0);
}

#[test]
fn rejects_bad_vtor_alignment_and_flash_range() {
    let place = |address: u32| {
        move |s: &mut BoardSpec| {
            let flash = s.flash.as_mut().unwrap();
            flash.flash_origin = address;
            flash.vtor_offset = address;
        }
    };
    assert_rejected("[R07]", place(0x0802_0100));
    // 0x200 对齐对 166 项向量表仍然不够。
    assert_rejected("[R07]", place(0x0802_0200));
    assert_rejected("[R07]", place(0x2400_0000));
}

#[test]
fn rejects_serial_index_reuse_and_range() {
    assert_rejected("[R08]", |s| s.uart[1].ap_serial_index = 0);
    assert_rejected("[R08]", |s| s.uart[1].ap_serial_index = 10);
}

#[test]
fn rejects_clock_overflow() {
    assert_rejected("[R09]", |s| {
        s.clocks.as_mut().unwrap().m7_core_hz = 480_000_001;
    });
    assert_rejected("[R09]", |s| s.board.hse_hz = 0);
}

#[test]
fn rejects_bad_imu_entries() {
    assert_rejected("[R10]", |s| s.imu[1].id = 0);
    assert_rejected("[R10]", |s| s.imu[0].rotation = "ROTATION_SIDEWAYS".into());
    assert_rejected("[R10]", |s| s.imu[0].sample_rate_hz = 0);
}

#[test]
fn rejects_duplicate_can_bus() {
    assert_rejected("[R11]", |s| s.can[1].index = 0);
    assert_rejected("[R11]", |s| s.can[1].periph = "FDCAN1".into());
}

#[test]
fn rejects_memory_budget_overrun() {
    assert_rejected("[R12]", |s| s.memory.script_arena_kb = 513);
    assert_rejected("[R12]", |s| s.memory.sram123_kb = Some(32));
}
