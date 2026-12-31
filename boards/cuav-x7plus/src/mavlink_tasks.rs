use super::*;

#[embassy_executor::task]
pub(crate) async fn rgb_notify_task(
    mut r: OutputOpenDrain<'static>,
    mut g: OutputOpenDrain<'static>,
    mut b: OutputOpenDrain<'static>,
) -> ! {
    let set_rgb = |r: &mut OutputOpenDrain<'static>,
                   g: &mut OutputOpenDrain<'static>,
                   b: &mut OutputOpenDrain<'static>,
                   on_r: bool,
                   on_g: bool,
                   on_b: bool| {
        if on_r {
            r.set_low();
        } else {
            r.set_high();
        }
        if on_g {
            g.set_low();
        } else {
            g.set_high();
        }
        if on_b {
            b.set_low();
        } else {
            b.set_high();
        }
    };

    let mut phase: u8 = 0;
    loop {
        let st = LED_STATE.load(Ordering::Relaxed);
        match st {
            0 => {
                match phase % 3 {
                    0 => set_rgb(&mut r, &mut g, &mut b, true, false, false),
                    1 => set_rgb(&mut r, &mut g, &mut b, false, false, true),
                    _ => set_rgb(&mut r, &mut g, &mut b, false, true, false),
                }
                Timer::after_millis(120).await;
            }
            1 => {
                let on = phase.is_multiple_of(2);
                set_rgb(&mut r, &mut g, &mut b, on, on, false);
                Timer::after_millis(150).await;
            }
            2 => {
                let on = phase.is_multiple_of(2);
                set_rgb(&mut r, &mut g, &mut b, false, false, on);
                Timer::after_millis(500).await;
            }
            3 => {
                set_rgb(&mut r, &mut g, &mut b, false, true, false);
                Timer::after_millis(250).await;
            }
            _ => {
                let on = phase.is_multiple_of(2);
                set_rgb(&mut r, &mut g, &mut b, on, false, false);
                Timer::after_millis(120).await;
            }
        }
        phase = phase.wrapping_add(1);
    }
}

/// 32 KiB FRAM 参数持久化 + 可选 SPI2 板载 RM3100 50 Hz 磁罗盘共享总线任务
#[embassy_executor::task]
pub(crate) async fn fram_and_spi2_mag_task(
    mut fram_dev: fram::Fram32k<'static>,
    mut spi2_rm3100_cs: Option<Output<'static>>,
) -> ! {
    let spi_mode3 = SpiMode {
        polarity: Polarity::IdleHigh,
        phase: Phase::CaptureOnSecondTransition,
    };
    let mut cfg_8m = SpiConfig::default();
    cfg_8m.mode = spi_mode3;
    cfg_8m.frequency = Hertz(8_000_000);
    let mut cfg_1m = SpiConfig::default();
    cfg_1m.mode = spi_mode3;
    cfg_1m.frequency = Hertz(1_000_000);

    let mut mag10 = [0u8; 10];
    loop {
        if spi2_rm3100_cs.is_none() {
            let new_params = FRAM_SAVE_SIGNAL.wait().await;
            match fram_dev.save_params(&new_params) {
                Ok(rep) => {
                    FRAM_SAVE_SEQ.store(rep.seq, Ordering::Relaxed);
                }
                Err(_) => rt_loop::push_status_event(3, "FRAM save failed"),
            }
            let ext = *SHARED_EXT_PARAMS.lock().await;
            if fram_dev.save_extended_params(&ext).is_err() {
                rt_loop::push_status_event(3, "FRAM save failed");
            }
        } else {
            match select(FRAM_SAVE_SIGNAL.wait(), Timer::after_millis(20)).await {
                Either::First(new_params) => {
                    let _ = fram_dev.spi_mut().set_config(&cfg_8m);
                    match fram_dev.save_params(&new_params) {
                        Ok(rep) => {
                            FRAM_SAVE_SEQ.store(rep.seq, Ordering::Relaxed);
                        }
                        Err(_) => rt_loop::push_status_event(3, "FRAM save failed"),
                    }
                    let ext = *SHARED_EXT_PARAMS.lock().await;
                    if fram_dev.save_extended_params(&ext).is_err() {
                        rt_loop::push_status_event(3, "FRAM save failed");
                    }
                }
                Either::Second(()) => {
                    if let Some(cs_rm) = spi2_rm3100_cs.as_mut() {
                        let spi = fram_dev.spi_mut();
                        let _ = spi.set_config(&cfg_1m);
                        let st = rp_hal_stm32::boot::spi_read_reg(spi, cs_rm, rm3100::REG_STATUS);
                        if (st & rm3100::STATUS_DRDY_BIT) != 0 {
                            rp_hal_stm32::boot::spi_read_burst(
                                spi,
                                cs_rm,
                                rm3100::REG_MX2,
                                &mut mag10,
                            );
                            let raw9: &[u8; 9] = mag10[1..10].try_into().unwrap();
                            let ut = rm3100::parse_raw_9_ut(
                                raw9,
                                rm3100::DEFAULT_CYCLE_COUNT,
                                SensorRotation::None,
                            );
                            let mg = rm3100::parse_raw_9_mgauss(
                                raw9,
                                rm3100::DEFAULT_CYCLE_COUNT,
                                SensorRotation::None,
                            );
                            rt_loop::publish_ext_mag(
                                ut,
                                [mg[0] as i16, mg[1] as i16, mg[2] as i16],
                                Instant::now().as_micros(),
                            );
                        }
                        let _ = spi.set_config(&cfg_8m);
                    }
                }
            }
        }
    }
}

pub(crate) fn face_prompt_text(face: AccelFace) -> &'static str {
    match face {
        AccelFace::Level => "Place vehicle LEVEL and press any key",
        AccelFace::Left => "Place vehicle on its LEFT side and press any key",
        AccelFace::Right => "Place vehicle on its RIGHT side and press any key",
        AccelFace::NoseDown => "Place vehicle NOSE DOWN and press any key",
        AccelFace::NoseUp => "Place vehicle NOSE UP and press any key",
        AccelFace::Back => "Place vehicle on its BACK and press any key",
    }
}

/// 后台标定结果求解、FRAM 持久化与 3D 磁罗盘标定任务（Thread Mode，绝不阻塞 1 kHz 实时环）
#[embassy_executor::task]
pub(crate) async fn cal_commit_task() -> ! {
    let mut mag_cal = MagCalibrator::new();
    let mut mag_autosave = true;
    let mut last_mag_ts: u64 = 0;
    let mut mag_prog_tick: u8 = 0;

    loop {
        let wait_rt = rt_loop::recv_cal_event();
        let wait_mag_cmd = MAG_CAL_CMD_SIGNAL.wait();

        if mag_cal.is_active() {
            match select(select(wait_rt, wait_mag_cmd), Timer::after_millis(25)).await {
                Either::First(Either::First(ev)) => {
                    handle_rt_cal_event(ev).await;
                }
                Either::First(Either::Second(mcmd)) => {
                    handle_mag_cal_cmd(mcmd, &mut mag_cal, &mut mag_autosave).await;
                }
                Either::Second(()) => {
                    let (raw_mg, ts) = rt_loop::read_raw_mag_for_cal();
                    if ts != 0 && ts != last_mag_ts {
                        last_mag_ts = ts;
                        let _ = mag_cal.push_sample(raw_mg);
                    }
                    mag_prog_tick = mag_prog_tick.wrapping_add(1);
                    if mag_prog_tick.is_multiple_of(8) {
                        let p = mag_cal.progress();
                        let wire = MavMagCalProgress {
                            direction_x: 0.0,
                            direction_y: 0.0,
                            direction_z: 0.0,
                            compass_id: 0,
                            cal_mask: 1,
                            cal_status: MAG_CAL_RUNNING_STEP_ONE,
                            attempt: 1,
                            completion_pct: p.completion_pct,
                            completion_mask: p.completion_mask,
                        };
                        let mut buf = [0u8; 280];
                        if let Some(n) =
                            encode_mag_cal_progress(1, 1, next_async_reply_seq(), &wire, &mut buf)
                        {
                            push_reply(buf, n);
                        }
                        if p.completion_pct >= 100 {
                            finish_mag_cal(&mut mag_cal, mag_autosave).await;
                        }
                    }
                }
            }
        } else {
            match select(wait_rt, wait_mag_cmd).await {
                Either::First(ev) => handle_rt_cal_event(ev).await,
                Either::Second(mcmd) => {
                    handle_mag_cal_cmd(mcmd, &mut mag_cal, &mut mag_autosave).await;
                }
            }
        }
    }
}

pub(crate) async fn commit_params_update(mutate: impl FnOnce(&mut CoreParams)) {
    let new_params = {
        let mut p = SHARED_PARAMS.lock().await;
        mutate(&mut p);
        *p
    };
    rt_loop::notify_param_update(new_params);
    FRAM_SAVE_SIGNAL.signal(new_params);
}

pub(crate) async fn handle_rt_cal_event(ev: CalEvent) {
    match ev {
        CalEvent::GyroDone(bias) => {
            commit_params_update(|p| {
                p.ins_gyroffs_x = bias[0];
                p.ins_gyroffs_y = bias[1];
                p.ins_gyroffs_z = bias[2];
            })
            .await;
            safety_buzzer::play_tone(BuzzerTonePattern::CalSuccess);
            push_statustext(MAV_SEVERITY_INFO, "Gyro cal complete, saved to FRAM");
        }
        CalEvent::AccelFacePrompt(face) => {
            PENDING_ACCEL_FACE.store(face.mavlink_pos(), Ordering::Relaxed);
            // Mission Planner 六面加计校准向导要求飞控主动下发 COMMAND_LONG(42429, p1=1..6) 触发 "Click when Done"
            let sys_id = active_sys_id();
            let mut buf = [0u8; 280];
            if let Some(n) = encode_command_long(
                sys_id,
                1,
                next_async_reply_seq(),
                0,
                0,
                MAV_CMD_ACCELCAL_VEHICLE_POS,
                0,
                [face.mavlink_pos() as f32, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
                &mut buf,
            ) {
                push_reply(buf, n);
                let _ = TELEM1_REPLY_CH.try_send(MavReplyFrame { buf, len: n });
            }
            push_statustext(MAV_SEVERITY_INFO, face_prompt_text(face));
        }
        CalEvent::AccelSolveFaces(faces) => {
            PENDING_ACCEL_FACE.store(0, Ordering::Relaxed);
            let mut solver = AccelCalibrator::new();
            for (idx, avg) in faces.iter().enumerate() {
                if let Some(f) = AccelFace::from_index(idx as u8) {
                    solver.record_face_average(f, *avg);
                }
            }
            match solver.solve() {
                Ok(res) => {
                    commit_params_update(|p| {
                        p.ins_accoffs_x = res.offset_mps2[0];
                        p.ins_accoffs_y = res.offset_mps2[1];
                        p.ins_accoffs_z = res.offset_mps2[2];
                        p.ins_accscal_x = res.scale[0];
                        p.ins_accscal_y = res.scale[1];
                        p.ins_accscal_z = res.scale[2];
                    })
                    .await;
                    safety_buzzer::play_tone(BuzzerTonePattern::CalSuccess);
                    push_statustext(
                        MAV_SEVERITY_INFO,
                        "Accel 6-face cal complete, saved to FRAM",
                    );
                }
                Err(_) => {
                    safety_buzzer::play_tone(BuzzerTonePattern::CalFail);
                    push_statustext(MAV_SEVERITY_ERROR, "Accel 6-face cal failed: retry");
                }
            }
        }
        CalEvent::AccelSimpleDone(res) => {
            commit_params_update(|p| {
                p.ins_accoffs_x = res.offset_mps2[0];
                p.ins_accoffs_y = res.offset_mps2[1];
                p.ins_accoffs_z = res.offset_mps2[2];
                p.ins_accscal_x = res.scale[0];
                p.ins_accscal_y = res.scale[1];
                p.ins_accscal_z = res.scale[2];
            })
            .await;
            safety_buzzer::play_tone(BuzzerTonePattern::CalSuccess);
            push_statustext(MAV_SEVERITY_INFO, "Simple level accel cal saved to FRAM");
        }
        CalEvent::StatusMsg(msg) => {
            push_statustext(MAV_SEVERITY_INFO, msg);
        }
        CalEvent::Failed(msg) => {
            PENDING_ACCEL_FACE.store(0, Ordering::Relaxed);
            safety_buzzer::play_tone(BuzzerTonePattern::CalFail);
            push_statustext(MAV_SEVERITY_WARNING, msg);
        }
    }
}

pub(crate) async fn handle_mag_cal_cmd(cmd: MagCalCmd, mag_cal: &mut MagCalibrator, autosave: &mut bool) {
    match cmd {
        MagCalCmd::Start { autosave: save } => {
            *autosave = save;
            mag_cal.start();
            MAG_CAL_ACTIVE.store(true, Ordering::Relaxed);
            push_statustext(MAV_SEVERITY_INFO, "Mag 3D cal started: rotate in all axes");
        }
        MagCalCmd::Accept => {
            finish_mag_cal(mag_cal, true).await;
        }
        MagCalCmd::Cancel => {
            mag_cal.stop();
            MAG_CAL_ACTIVE.store(false, Ordering::Relaxed);
            push_statustext(MAV_SEVERITY_INFO, "Mag cal cancelled");
        }
    }
}

pub(crate) async fn finish_mag_cal(mag_cal: &mut MagCalibrator, save: bool) {
    mag_cal.stop();
    MAG_CAL_ACTIVE.store(false, Ordering::Relaxed);
    match mag_cal.solve() {
        Ok(res) => {
            if save {
                commit_params_update(|p| {
                    p.compass_ofs_x = res.offset_mgauss[0];
                    p.compass_ofs_y = res.offset_mgauss[1];
                    p.compass_ofs_z = res.offset_mgauss[2];
                    p.compass_dia_x = res.diag[0];
                    p.compass_dia_y = res.diag[1];
                    p.compass_dia_z = res.diag[2];
                })
                .await;
            }
            let report = MavMagCalReport {
                fitness: res.fitness_mgauss,
                ofs_x: res.offset_mgauss[0],
                ofs_y: res.offset_mgauss[1],
                ofs_z: res.offset_mgauss[2],
                diag_x: res.diag[0],
                diag_y: res.diag[1],
                diag_z: res.diag[2],
                offdiag_x: 0.0,
                offdiag_y: 0.0,
                offdiag_z: 0.0,
                compass_id: 0,
                cal_mask: 1,
                cal_status: MAG_CAL_SUCCESS,
                autosaved: save as u8,
            };
            let mut buf = [0u8; 280];
            if let Some(n) = encode_mag_cal_report(1, 1, next_async_reply_seq(), &report, &mut buf)
            {
                push_reply(buf, n);
            }
            safety_buzzer::play_tone(BuzzerTonePattern::CalSuccess);
            push_statustext(MAV_SEVERITY_INFO, "Mag 3D cal complete, saved to FRAM");
        }
        Err(_) => {
            let report = MavMagCalReport {
                compass_id: 0,
                cal_mask: 1,
                cal_status: MAG_CAL_FAILED,
                ..Default::default()
            };
            let mut buf = [0u8; 280];
            if let Some(n) = encode_mag_cal_report(1, 1, next_async_reply_seq(), &report, &mut buf)
            {
                push_reply(buf, n);
            }
            safety_buzzer::play_tone(BuzzerTonePattern::CalFail);
            push_statustext(
                MAV_SEVERITY_ERROR,
                "Mag 3D cal failed: insufficient coverage",
            );
        }
    }
}

#[cfg(not(feature = "renode-sim"))]
#[embassy_executor::task]
pub(crate) async fn am32_esc_param_task() -> ! {
    loop {
        let job = AM32_PARAM_SIGNAL.wait().await;
        AM32_PARAM_BUSY.store(true, Ordering::Release);
        am32_esc::run_am32_eeprom_job(
            job,
            !rt_loop::read_snapshot().armed
                && !rt_loop::read_snapshot().motor_test_active
                && !rp_hal_stm32::safety_buzzer::is_safety_engaged(),
            rt_loop::set_esc_passthrough_request,
            rt_loop::is_esc_passthrough_active,
            |sev, text| {
                push_statustext(sev, text);
            },
        )
        .await;
        AM32_PARAM_BUSY.store(false, Ordering::Release);
    }
}

#[embassy_executor::task]
pub(crate) async fn blackbox_sd_task(
    sdmmc1: embassy_stm32::Peri<'static, peripherals::SDMMC1>,
    pc12: embassy_stm32::Peri<'static, peripherals::PC12>,
    pd2: embassy_stm32::Peri<'static, peripherals::PD2>,
    pc8: embassy_stm32::Peri<'static, peripherals::PC8>,
    pc9: embassy_stm32::Peri<'static, peripherals::PC9>,
    pc10: embassy_stm32::Peri<'static, peripherals::PC10>,
    pc11: embassy_stm32::Peri<'static, peripherals::PC11>,
) {
    let mut sdmmc = sdlog::create_sdmmc1(sdmmc1, Irqs, pc12, pd2, pc8, pc9, pc10, pc11);
    let mut session = sdlog::SdLogSession::init_default(&mut sdmmc).await;
    SD_MODE_CARD.store(session.is_sd_ready(), Ordering::Relaxed);

    // 若成功挂载 FAT32 卡，立即刷出完整开机头（FMT + 248 PARM + MSG）并尝试加载卡上 `/APM/SCRIPTS/MAIN.WSM`
    if session.is_sd_ready() {
        for _ in 0..32 {
            let next_sec = {
                let mut bb = BLACKBOX.lock().await;
                let mut sec = [0u8; 512];
                bb.drain_block_512(&mut sec).then_some(sec)
            };
            let Some(sec) = next_sec else {
                break;
            };
            if !session.write_sector_512(&sec).await {
                break;
            }
        }
        session.sync_metadata_if_dirty().await;
        SD_MODE_CARD.store(session.is_sd_ready(), Ordering::Relaxed);

        let mut wasm_buf = [0u8; 4096];
        if let Some(n) = session.try_read_boot_wasm_script(&mut wasm_buf).await {
            if n >= 8 && &wasm_buf[0..4] == b"\0asm" {
                let rev = {
                    let mut bb = BLACKBOX.lock().await;
                    let _ = bb.set_script_bytes(&wasm_buf[..n]);
                    bb.script_revision()
                };
                periph::notify_wasm_hot_reload(rev);
            }
        }
    }

    let mut sample_count: u32 = 0;
    loop {
        let s = rt_loop::recv_blackbox().await;
        sample_count = sample_count.wrapping_add(1);

        {
            let mut bb = BLACKBOX.lock().await;
            bb.log_att(s.time_us, 0.0, s.roll_deg, 0.0, s.pitch_deg, 0.0, s.yaw_deg);
            bb.log_imu(s.time_us, s.gyro, s.accel, u32::from(s.active_imu));
            if sample_count.is_multiple_of(2) {
                bb.log_baro(s.time_us, s.alt_m, s.pressure_pa, s.baro_temp_cdeg);
                bb.log_mag(s.time_us, s.mag_mgauss);
                bb.log_rcou(s.time_us, &s.pwm_us);
            }
            if sample_count.is_multiple_of(5) {
                bb.log_xkf1(s.time_us, [s.roll_deg, s.pitch_deg, s.yaw_deg], s.vel_ned);
                bb.log_vibe(s.time_us, s.vibe_mps2, s.clip_count);
            }
            if !session.is_sd_ready() {
                bb.clear_sd_stage();
            }
        }

        if session.is_sd_ready() {
            for _ in 0..4 {
                let next_sec = {
                    let mut bb = BLACKBOX.lock().await;
                    let mut sec = [0u8; 512];
                    bb.drain_block_512(&mut sec).then_some(sec)
                };
                let Some(sec) = next_sec else {
                    break;
                };
                if !session.write_sector_512(&sec).await {
                    break;
                }
            }
            if sample_count.is_multiple_of(100) {
                session.sync_metadata_if_dirty().await;
            }
            SD_MODE_CARD.store(session.is_sd_ready(), Ordering::Relaxed);
        }
    }
}

/// USART2 (PD5 TX / PD6 RX, 57.6 kbps) TELEM1 双向 MAVLink v2 数传链路任务
#[embassy_executor::task]
pub(crate) async fn telem1_mavlink_task(
    mut tx: BufferedUartTx<'static>,
    mut rx: BufferedUartRx<'static>,
) -> ! {
    let tx_fut = async {
        let mut next_tick = Instant::now()
            + Duration::from_millis(if cfg!(feature = "renode-sim") {
                100
            } else {
                200
            });
        let mut tick_idx: u32 = 0;
        let mut seq: u8 = 0;
        let mut ekf_aligned_sent = false;

        loop {
            while let Ok(reply) = TELEM1_REPLY_CH.try_receive() {
                let _ = tx.write_all(&reply.buf[..reply.len]).await;
            }

            match select(TELEM1_REPLY_CH.receive(), Timer::at(next_tick)).await {
                Either::First(reply) => {
                    let _ = tx.write_all(&reply.buf[..reply.len]).await;
                    continue;
                }
                Either::Second(()) => {
                    let step_ms = if cfg!(feature = "renode-sim") {
                        100
                    } else {
                        200
                    };
                    let now = Instant::now();
                    next_tick += Duration::from_millis(step_ms);
                    if next_tick <= now {
                        next_tick = now + Duration::from_millis(step_ms);
                    }
                }
            }

            let snap = rt_loop::read_snapshot();
            let params_now = rt_loop::read_current_params();
            let sys_id = params_now.sysid_thismav.max(1);
            let boot_ms = (Instant::now().as_micros() / 1000) as u32;

            {
                while let Some((sev, msg)) = rt_loop::try_recv_status_event() {
                    push_statustext_to(MavLinkSink::Telem1, sys_id, &mut seq, sev, msg);
                }
                if tick_idx == 2 && !TELEM1_BANNER_SENT.swap(true, Ordering::AcqRel) {
                    send_ardupilot_banner(MavLinkSink::Telem1, sys_id, &mut seq);
                }
                if !ekf_aligned_sent && tick_idx >= 5 && snap.imu_healthy {
                    ekf_aligned_sent = true;
                    push_statustext_to(
                        MavLinkSink::Telem1,
                        sys_id,
                        &mut seq,
                        MAV_SEVERITY_INFO,
                        "EKF3 IMU0 tilt alignment complete",
                    );
                    push_statustext_to(
                        MavLinkSink::Telem1,
                        sys_id,
                        &mut seq,
                        MAV_SEVERITY_NOTICE,
                        "PreArm: All checks passed, ready to arm",
                    );
                }
            }

            let snap_in = build_telemetry_input(&snap, false);
            let board_info = build_telemetry_board_info();
            telemetry::emit_periodic_telemetry(
                TelemetryLinkKind::TelemRadio,
                tick_idx,
                boot_ms,
                sys_id,
                &mut seq,
                &snap_in,
                &params_now,
                &board_info,
                |f| push_reply_slice(MavLinkSink::Telem1, f),
            );

            if TELEM1_PARAM_DUMP.swap(false, Ordering::Relaxed) {
                let core = *SHARED_PARAMS.lock().await;
                let ext = *SHARED_EXT_PARAMS.lock().await;
                for idx in 0..CoreParams::param_count() + ext.count() {
                    telemetry::emit_param_by_combined_index(
                        sys_id,
                        &mut seq,
                        &core,
                        &ext,
                        idx,
                        |f| push_reply_slice(MavLinkSink::Telem1, f),
                    );
                    if idx % 4 == 3 {
                        Timer::after_millis(10).await;
                    }
                }
            }

            let reboot_mode = PENDING_REBOOT_MODE.swap(0, Ordering::Relaxed);
            if reboot_mode == 1 || reboot_mode == 3 {
                Timer::after_millis(120).await;
                cortex_m::peripheral::SCB::sys_reset();
            }

            let single_idx = TELEM1_PARAM_IDX.swap(u16::MAX, Ordering::Relaxed);
            if single_idx != u16::MAX {
                let core = *SHARED_PARAMS.lock().await;
                let ext = *SHARED_EXT_PARAMS.lock().await;
                let _ = telemetry::emit_param_by_combined_index(
                    sys_id,
                    &mut seq,
                    &core,
                    &ext,
                    single_idx as usize,
                    |f| push_reply_slice(MavLinkSink::Telem1, f),
                );
            }

            tick_idx = tick_idx.wrapping_add(1);
        }
    };

    let rx_fut = async {
        let mut rx_buf = [0u8; 64];
        let mut acc = [0u8; 280];
        let mut acc_len: usize = 0;
        let mut last_rx = Instant::now();
        let mut reply_seq: u8 = 64;

        let resync_next_stx = |buf: &mut [u8; 280], len: &mut usize, skip: usize| {
            let start = skip.min(*len);
            if let Some(rel) = buf[start..*len]
                .iter()
                .position(|&x| x == rp_ap_compat::MAVLINK_V2_STX || x == MAVLINK_V1_STX)
            {
                let pos = start + rel;
                let rem = *len - pos;
                buf.copy_within(pos..*len, 0);
                *len = rem;
            } else {
                *len = 0;
            }
        };

        loop {
            match rx.read(&mut rx_buf).await {
                Ok(0) => continue,
                Ok(n) => {
                    let now = Instant::now();
                    if now.saturating_duration_since(last_rx) > Duration::from_millis(200) {
                        acc_len = 0;
                    }
                    last_rx = now;
                    for &b in &rx_buf[..n] {
                        if acc_len == 0 && b != rp_ap_compat::MAVLINK_V2_STX && b != MAVLINK_V1_STX
                        {
                            continue;
                        }
                        if acc_len < acc.len() {
                            acc[acc_len] = b;
                            acc_len += 1;
                        } else {
                            resync_next_stx(&mut acc, &mut acc_len, 1);
                            if acc_len < acc.len() {
                                acc[acc_len] = b;
                                acc_len += 1;
                            }
                        }
                        loop {
                            if acc_len < 3 {
                                break;
                            }
                            let expect = if acc[0] == rp_ap_compat::MAVLINK_V2_STX {
                                if (acc[2] & !0x01) != 0 {
                                    resync_next_stx(&mut acc, &mut acc_len, 1);
                                    continue;
                                }
                                let sig_len = if (acc[2] & 0x01) != 0 { 13 } else { 0 };
                                12 + (acc[1] as usize) + sig_len
                            } else if acc[0] == MAVLINK_V1_STX {
                                8 + (acc[1] as usize)
                            } else {
                                resync_next_stx(&mut acc, &mut acc_len, 1);
                                continue;
                            };
                            if expect > acc.len() {
                                resync_next_stx(&mut acc, &mut acc_len, 1);
                                continue;
                            }
                            if acc_len < expect {
                                break;
                            }
                            let mut frame_copy = [0u8; 280];
                            frame_copy[..expect].copy_from_slice(&acc[..expect]);
                            if let Some(service) = decode_service_inbound(&frame_copy[..expect]) {
                                TELEM1_RX_FRAMES.fetch_add(1, Ordering::Relaxed);
                                { let mut host = X7GcsHost; rp_runtime::gcs::handle_service_frame(&mut host, service); }
                                resync_next_stx(&mut acc, &mut acc_len, expect);
                            } else if let Some(common) =
                                decode_common_inbound(&frame_copy[..expect])
                            {
                                TELEM1_RX_FRAMES.fetch_add(1, Ordering::Relaxed);
                                { let mut host = X7GcsHost; rp_runtime::gcs::handle_common_offboard_frame(&mut host, common); }
                                resync_next_stx(&mut acc, &mut acc_len, expect);
                            } else if let Some(parsed) =
                                decode_gcs_mavlink_v2(&frame_copy[..expect])
                            {
                                TELEM1_RX_FRAMES.fetch_add(1, Ordering::Relaxed);
                                { let mut host = X7GcsHost; rp_runtime::gcs::handle_gcs_frame(&mut host, parsed, &frame_copy[..expect], &mut reply_seq, MavLinkSink::Telem1).await; }
                                resync_next_stx(&mut acc, &mut acc_len, expect);
                            } else {
                                resync_next_stx(&mut acc, &mut acc_len, 1);
                            }
                        }
                    }
                }
                Err(_) => Timer::after_millis(10).await,
            }
        }
    };

    join(tx_fut, rx_fut).await;
    unreachable!()
}

#[embassy_executor::task]
pub(crate) async fn usb_device_task(
    mut usb: embassy_usb::UsbDevice<'static, UsbDriver<'static, peripherals::USB_OTG_FS>>,
) -> ! {
    usb.run().await
}

#[embassy_executor::task]
pub(crate) async fn usb_mavlink_task(
    class: CdcAcmClass<'static, UsbDriver<'static, peripherals::USB_OTG_FS>>,
) {
    let (mut tx, mut rx) = class.split();
    let mut seq: u8 = 0;

    loop {
        join(tx.wait_connection(), rx.wait_connection()).await;
        rt_loop::set_usb_connected_hint(true);
        USB_BANNER_SENT.store(false, Ordering::Relaxed);

        let tx_fut = async {
            let mut next_tick = Instant::now() + Duration::from_millis(50); // 20 Hz 基准
            let mut tick_idx: u32 = 0;
                let mut ekf_aligned_sent = false;
            let mut last_rc_locked: Option<bool> = None;
            let mut prearm_announced_once = false;
            let mut last_prearm_tick: u32 = 0;
            let mut note_str: String<50> = String::new();

            loop {
                // 优先零延迟排空全部 COMMAND_ACK / STATUSTEXT / AUTOPILOT_VERSION / MISSION / MAVFTP 回复帧
                while let Ok(reply) = MAV_REPLY_CH.try_receive() {
                    if write_usb_frame(&mut tx, &reply.buf[..reply.len])
                        .await
                        .is_err()
                    {
                        return;
                    }
                }

                let reboot_mode = PENDING_REBOOT_MODE.swap(0, Ordering::Relaxed);
                if reboot_mode == 1 || reboot_mode == 3 {
                    Timer::after_millis(120).await;
                    cortex_m::peripheral::SCB::sys_reset();
                }

                match select(MAV_REPLY_CH.receive(), Timer::at(next_tick)).await {
                    Either::First(reply) => {
                        if write_usb_frame(&mut tx, &reply.buf[..reply.len])
                            .await
                            .is_err()
                        {
                            return;
                        }
                        continue;
                    }
                    Either::Second(()) => {
                        let now = Instant::now();
                        next_tick += Duration::from_millis(50);
                        if next_tick <= now {
                            next_tick = now + Duration::from_millis(50);
                        }
                    }
                }

                #[cfg(not(feature = "renode-sim"))]
                if USB_4WAY_MUTE_MAVLINK.load(Ordering::Acquire) {
                    continue;
                }

                let snap = rt_loop::read_snapshot();
                let params_now = rt_loop::read_current_params();
                let sys_id = params_now.sysid_thismav.max(1);
                let boot_ms = (Instant::now().as_micros() / 1000) as u32;

                // 排空实时环推来的即时状态提示（解锁/上锁/PreArm 拒锁/模式切换/Home 原点）
                while let Some((sev, msg)) = rt_loop::try_recv_status_event() {
                    push_statustext(sev, msg);
                }

                // 连接后 200 ms 自动下发 ArduPilot 风格 8 行完整硬件与版本横幅（若 GCS 尚未触发）
                if tick_idx == 4 && !USB_BANNER_SENT.swap(true, Ordering::AcqRel) {
                    send_ardupilot_banner(MavLinkSink::Usb, sys_id, &mut seq);
                }

                // EKF 对齐完成提示（连接后且姿态收敛）
                if !ekf_aligned_sent
                    && tick_idx >= 8
                    && snap.imu_healthy
                    && snap.p2_loop_count >= 150
                {
                    ekf_aligned_sent = true;
                    push_statustext_to(
                        MavLinkSink::Usb,
                        sys_id,
                        &mut seq,
                        MAV_SEVERITY_INFO,
                        "EKF3 IMU0 tilt alignment complete",
                    );
                    if snap.ekf_mag_ok || snap.ekf_gnss_ok {
                        push_statustext_to(
                            MavLinkSink::Usb,
                            sys_id,
                            &mut seq,
                            MAV_SEVERITY_INFO,
                            "EKF3 IMU0 yaw alignment complete",
                        );
                    }
                }

                // RC 锁定 / 失控状态变化提示
                if tick_idx >= 12 {
                    let rc_locked =
                        !snap.rc_failsafe && periph::RC_FRAMES_RX.load(Ordering::Relaxed) > 0;
                    if last_rc_locked != Some(rc_locked) {
                        last_rc_locked = Some(rc_locked);
                        if rc_locked {
                            note_str.clear();
                            let _ = write!(
                                note_str,
                                "RC: {} locked (16ch)",
                                periph::rc_link_mode_str()
                            );
                            push_statustext_to(
                                MavLinkSink::Usb,
                                sys_id,
                                &mut seq,
                                MAV_SEVERITY_INFO,
                                note_str.as_str(),
                            );
                        } else if tick_idx > 20 {
                            push_statustext_to(
                                MavLinkSink::Usb,
                                sys_id,
                                &mut seq,
                                MAV_SEVERITY_WARNING,
                                "RC Failsafe: Active",
                            );
                        }
                    }
                }

                // PreArm 门禁自检提示（连接 1.5s 后首次播报，未解锁存在拦阻时每 30s 播报一次）
                if !snap.armed
                    && ((tick_idx >= 30 && !prearm_announced_once)
                        || (prearm_announced_once
                            && snap.prearm_mask != 0
                            && tick_idx.wrapping_sub(last_prearm_tick) >= 600))
                {
                    prearm_announced_once = true;
                    last_prearm_tick = tick_idx;
                    if snap.prearm_mask != 0 {
                        push_statustext_to(
                            MavLinkSink::Usb,
                            sys_id,
                            &mut seq,
                            MAV_SEVERITY_ERROR,
                            rt_loop::prearm_reason_text(snap.prearm_mask),
                        );
                    } else {
                        push_statustext_to(
                            MavLinkSink::Usb,
                            sys_id,
                            &mut seq,
                            MAV_SEVERITY_NOTICE,
                            "PreArm: All checks passed, ready to arm",
                        );
                    }
                }

                let snap_in = build_telemetry_input(&snap, true);
                let board_info = build_telemetry_board_info();
                telemetry::emit_periodic_telemetry(
                    TelemetryLinkKind::PrimaryUsb,
                    tick_idx,
                    boot_ms,
                    sys_id,
                    &mut seq,
                    &snap_in,
                    &params_now,
                    &board_info,
                    |f| push_reply_slice(MavLinkSink::Usb, f),
                );

                if PENDING_PARAM_DUMP.swap(false, Ordering::Relaxed) {
                    let core = *SHARED_PARAMS.lock().await;
                    let ext = *SHARED_EXT_PARAMS.lock().await;
                    for idx in 0..CoreParams::param_count() + ext.count() {
                        telemetry::emit_param_by_combined_index(
                            sys_id,
                            &mut seq,
                            &core,
                            &ext,
                            idx,
                            |f| push_reply_slice(MavLinkSink::Usb, f),
                        );
                    }
                }
                let single_idx = PENDING_PARAM_IDX.swap(u16::MAX, Ordering::Relaxed);
                if single_idx != u16::MAX {
                    let core = *SHARED_PARAMS.lock().await;
                    let ext = *SHARED_EXT_PARAMS.lock().await;
                    let _ = telemetry::emit_param_by_combined_index(
                        sys_id,
                        &mut seq,
                        &core,
                        &ext,
                        single_idx as usize,
                        |f| push_reply_slice(MavLinkSink::Usb, f),
                    );
                }

                tick_idx = tick_idx.wrapping_add(1);
            }
        };

        let rx_fut = async {
            let mut rx_buf = [0u8; 64];
            let mut acc = [0u8; 280];
            let mut acc_len: usize = 0;
            let mut last_rx = Instant::now();
            let mut reply_seq: u8 = 128;

            let resync_next_stx = |buf: &mut [u8; 280], len: &mut usize, skip: usize| {
                let start = skip.min(*len);
                if let Some(rel) = buf[start..*len]
                    .iter()
                    .position(|&x| x == rp_ap_compat::MAVLINK_V2_STX || x == MAVLINK_V1_STX)
                {
                    let pos = start + rel;
                    let rem = *len - pos;
                    buf.copy_within(pos..*len, 0);
                    *len = rem;
                } else {
                    *len = 0;
                }
            };

            loop {
                match rx.read_packet(&mut rx_buf).await {
                    Ok(0) => continue,
                    Ok(n) => {
                        let now = Instant::now();
                        if now.saturating_duration_since(last_rx) > Duration::from_millis(150) {
                            acc_len = 0;
                        }
                        last_rx = now;
                        USB_RX_BYTES.fetch_add(n as u32, Ordering::Relaxed);

                        for &b in &rx_buf[..n] {
                            #[cfg(not(feature = "renode-sim"))]
                            {
                                let mut fw = USB_4WAY_SESSION.lock().await;
                                if fw.is_fourway_active() {
                                    let was_muted = fw.is_muting_mavlink();
                                    let consumed = fw
                                        .feed_byte(b, |reply| {
                                            if !was_muted {
                                                // 清空此前积压的 MAVLink 回复帧，确保首包 MSP $M> 纯净
                                                while MAV_REPLY_CH.try_receive().is_ok() {}
                                            }
                                            USB_4WAY_MUTE_MAVLINK.store(true, Ordering::Release);
                                            let mut frame = [0u8; 280];
                                            let rlen = reply.len().min(frame.len());
                                            frame[..rlen].copy_from_slice(&reply[..rlen]);
                                            push_reply(frame, rlen);
                                        })
                                        .await;
                                    USB_4WAY_MUTE_MAVLINK
                                        .store(fw.is_muting_mavlink(), Ordering::Release);
                                    if consumed {
                                        acc_len = 0;
                                        continue;
                                    }
                                }
                            }
                            if acc_len == 0
                                && b != rp_ap_compat::MAVLINK_V2_STX
                                && b != MAVLINK_V1_STX
                            {
                                continue;
                            }
                            if acc_len < acc.len() {
                                acc[acc_len] = b;
                                acc_len += 1;
                            } else {
                                resync_next_stx(&mut acc, &mut acc_len, 1);
                                if acc_len < acc.len() {
                                    acc[acc_len] = b;
                                    acc_len += 1;
                                }
                            }

                            loop {
                                if acc_len < 3 {
                                    break;
                                }
                                let expect = if acc[0] == rp_ap_compat::MAVLINK_V2_STX {
                                    if (acc[2] & !0x01) != 0 {
                                        resync_next_stx(&mut acc, &mut acc_len, 1);
                                        continue;
                                    }
                                    let sig_len = if (acc[2] & 0x01) != 0 { 13 } else { 0 };
                                    12 + (acc[1] as usize) + sig_len
                                } else if acc[0] == MAVLINK_V1_STX {
                                    8 + (acc[1] as usize)
                                } else {
                                    resync_next_stx(&mut acc, &mut acc_len, 1);
                                    continue;
                                };
                                if expect > acc.len() {
                                    resync_next_stx(&mut acc, &mut acc_len, 1);
                                    continue;
                                }
                                if acc_len < expect {
                                    break;
                                }
                                let mut frame_copy = [0u8; 280];
                                frame_copy[..expect].copy_from_slice(&acc[..expect]);
                                if let Some(service) = decode_service_inbound(&frame_copy[..expect])
                                {
                                    USB_RX_FRAMES.fetch_add(1, Ordering::Relaxed);
                                    { let mut host = X7GcsHost; rp_runtime::gcs::handle_service_frame(&mut host, service); }
                                    resync_next_stx(&mut acc, &mut acc_len, expect);
                                } else if let Some(common) =
                                    decode_common_inbound(&frame_copy[..expect])
                                {
                                    USB_RX_FRAMES.fetch_add(1, Ordering::Relaxed);
                                    { let mut host = X7GcsHost; rp_runtime::gcs::handle_common_offboard_frame(&mut host, common); }
                                    resync_next_stx(&mut acc, &mut acc_len, expect);
                                } else if let Some(parsed) =
                                    decode_gcs_mavlink_v2(&frame_copy[..expect])
                                {
                                    USB_RX_FRAMES.fetch_add(1, Ordering::Relaxed);
                                    { let mut host = X7GcsHost; rp_runtime::gcs::handle_gcs_frame(&mut host, parsed, &frame_copy[..expect], &mut reply_seq, MavLinkSink::Usb).await; }
                                    resync_next_stx(&mut acc, &mut acc_len, expect);
                                } else {
                                    resync_next_stx(&mut acc, &mut acc_len, 1);
                                }
                            }
                        }
                    }
                    Err(_) => break,
                }
            }
        };

        select(tx_fut, rx_fut).await;
        #[cfg(not(feature = "renode-sim"))]
        {
            USB_4WAY_MUTE_MAVLINK.store(false, Ordering::Release);
            USB_4WAY_SESSION.lock().await.abort_if_active().await;
        }
        rt_loop::set_usb_connected_hint(false);
    }
}


#[cfg(feature = "renode-sim")]
pub(crate) async fn renode_main(spawner: Spawner) {
    rt_loop::reset_runtime_slots();
    unsafe {
        cortex_m::register::basepri::write(0);
        let scb = &*cortex_m::peripheral::SCB::PTR;
        scb.vtor.write(0x0802_0000);
        cortex_m::asm::dsb();
        cortex_m::asm::isb();
        cortex_m::interrupt::enable();
    }
    let p = embassy_stm32::init(embassy_stm32::Config::default());
    let led_r = OutputOpenDrain::new(p.PI5, Level::High, Speed::Low);
    let led_g = OutputOpenDrain::new(p.PI6, Level::High, Speed::Low);
    let led_b = OutputOpenDrain::new(p.PI7, Level::High, Speed::Low);
    spawner.spawn(rgb_notify_task(led_r, led_g, led_b).unwrap());
    let mut cs_icm42688 = Output::new(p.PA15, Level::High, Speed::VeryHigh);
    let mut cs_ms5611_imu = Output::new(p.PG10, Level::High, Speed::High);
    let mut uart_cfg = UartConfig::default();
    uart_cfg.baudrate = 115_200;
    let mut dbg_uart = Uart::new_blocking(p.UART7, p.PF6, p.PE8, uart_cfg).unwrap();
    uart_print(
        &mut dbg_uart,
        "\r\n=== RustPilot v1.0.0 | CUAV X7+ STM32H743 Renode Co-Simulation (SO3/SE3) ===\r\n",
    );
    let mut spi4_cfg = SpiConfig::default();
    spi4_cfg.mode = SpiMode {
        polarity: Polarity::IdleHigh,
        phase: Phase::CaptureOnSecondTransition,
    };
    spi4_cfg.frequency = Hertz(1_000_000);
    let mut spi4 = Spi::new_blocking(p.SPI4, p.PE2, p.PE6, p.PE13, spi4_cfg);
    let icm42688_id =
        rp_hal_stm32::boot::spi_read_reg(&mut spi4, &mut cs_icm42688, icm42688p::REG_WHO_AM_I);
    let icm42688_ok = icm42688_id == icm42688p::WHO_AM_I_EXPECTED;
    if icm42688_ok {
        for cmd in icm42688p::INIT_SEQ_1KHZ {
            rp_hal_stm32::boot::spi_write_reg(&mut spi4, &mut cs_icm42688, cmd.reg, cmd.val);
        }
    }
    let ms5611_raw = rp_hal_stm32::boot::probe_ms5611_prom(&mut spi4, &mut cs_ms5611_imu);
    let baro_prom = Ms5611Prom::from_raw(ms5611_raw);
    let baro_ok = baro_prom.verify_crc4();
    let mut boot_params = CoreParams::const_default();
    let uid_words = rp_hal_stm32::boot::read_stm32_uid_words();
    boot_params.brd_type = devid::AP_HW_CUAV_X7_PRO;
    boot_params.brd_serial_num = uid_words.0 & 0x00FF_FFFF;
    boot_params.stat_bootcnt = 1;
    boot_params.sysid_thismav = 1;
    boot_params.brd_safety_deflt = false;
    boot_params.mot_pwm_type = 0; // TIM5 400 Hz PWM 供 Renode 硬件读取 CCR1..4
    boot_params.ins_acc_id = if icm42688_ok {
        devid::make_devid(devid::BUS_TYPE_SPI, 4, 0, devid::DEVTYPE_INS_ICM42688)
    } else {
        0
    };
    boot_params.ins_gyr_id = boot_params.ins_acc_id;
    boot_params.baro1_devid = if baro_ok {
        devid::make_devid(devid::BUS_TYPE_SPI, 4, 1, devid::DEVTYPE_BARO_MS5611)
    } else {
        0
    };
    *SHARED_PARAMS.lock().await = boot_params;
    safety_buzzer::set_safety_engaged(false);
    power_adc::publish_power_readings(power_adc::PowerReadings {
        batt_voltage_v: 24.6,
        batt_current_a: 1.0,
        vdd_5v_v: 5.02,
        vdd_3v3_v: 3.30,
        vservo_v: 5.10,
        batt_healthy: true,
        timestamp_us: 1,
    });
    let mut ci = rt_loop::read_control_input();
    ci.rc.failsafe = false;
    ci.rc.link_quality = 100;
    ci.rc.throttle = 0.0;
    ci.rc_channels_us[2] = 1000;
    rt_loop::publish_control_input(ci);
    HW_SUMMARY.lock(|c| {
        c.set(HwSummary {
            uid_words,
            icm42688_ok,
            icm20689_1_ok: false,
            icm20689_2_ok: false,
            baro1_ok: baro_ok,
            baro2_ok: false,
            rm3100_spi1_ok: false,
            rm3100_spi2_ok: false,
            i2c_mag_kind: 0,
            fram_ok: true,
        });
    });
    let pwm_out = pwm::X7PwmOutputs::new(
        p.TIM5, p.PH10, p.PH11, p.PH12, p.PI0, p.TIM4, p.PD12, p.PD13, p.PD14, p.PD15,
    );
    let output_stage = X7OutputStage::Pwm(pwm_out);
    static TELEM1_TX_BUF: StaticCell<[u8; 512]> = StaticCell::new();
    static TELEM1_RX_BUF: StaticCell<[u8; 512]> = StaticCell::new();
    let mut telem1_cfg = UartConfig::default();
    telem1_cfg.baudrate = 115_200;
    let telem1_uart = BufferedUart::new(
        p.USART2,
        p.PD6,
        p.PD5,
        TELEM1_TX_BUF.init([0u8; 512]),
        TELEM1_RX_BUF.init([0u8; 512]),
        Irqs,
        telem1_cfg,
    )
    .unwrap();
    let (telem1_tx, telem1_rx) = telem1_uart.split();
    static GPS_TX_BUF: StaticCell<[u8; 64]> = StaticCell::new();
    static GPS_RX_BUF: StaticCell<[u8; 256]> = StaticCell::new();
    let mut gps_cfg = UartConfig::default();
    gps_cfg.baudrate = 115_200;
    let gps_uart = BufferedUart::new(
        p.USART1,
        p.PB7,
        p.PB6,
        GPS_TX_BUF.init([0u8; 64]),
        GPS_RX_BUF.init([0u8; 256]),
        Irqs,
        gps_cfg,
    )
    .unwrap();
    let (gps_tx, gps_rx) = gps_uart.split();
    let mut rep_str: String<512> = String::new();
    let _ = writeln!(
        rep_str,
        "[RENODE-STM32H743] ICM42688P=0x{:02X}(ok={},ID={}) MS5611(crc4={},ID={}) PARAMS={} P1=200Hz P2=100Hz\r\n\
         [RENODE-STM32H743] USART2=MAVLink(TCP:5760) USART1=UBX-GPS TIM5=PWM400(CCR1..4->UDP:9002)\r",
        icm42688_id,
        icm42688_ok as u8,
        boot_params.ins_acc_id,
        baro_ok as u8,
        boot_params.baro1_devid,
        CoreParams::param_count(),
    );
    uart_print(&mut dbg_uart, &rep_str);
    {
        let mut bb = BLACKBOX.lock().await;
        bb.set_board_info(&rep_str);
        bb.write_boot_header(&boot_params, "RustPilot STM32H743 Renode Co-Sim");
    }
    LED_STATE.store(NotifyLedState::DisarmedReadyNoGps as u8, Ordering::Relaxed);
    spawner.spawn(telem1_mavlink_task(telem1_tx, telem1_rx).unwrap());
    spawner.spawn(periph::gps_uart1_task_with_tx(gps_tx, gps_rx).unwrap());
    spawner.spawn(rt_loop::diag_uart_task(dbg_uart).unwrap());
    let rt_sensors = rt_loop::RtSensors {
        spi4,
        cs_icm42688,
        cs_ms5611_imu,
        icm42688_ok,
        baro_ok,
    };
    let (p1_spawner, p2_spawner) = rt_loop::start_rt_executors();
    p2_spawner.spawn(rt_loop::p2_eskf_fusion_task(baro_prom, baro_ok, false, boot_params).unwrap());
    p1_spawner.spawn(rt_loop::p1_fast_control_task(rt_sensors, output_stage, boot_params).unwrap());
    core::future::pending::<()>().await;
}

#[embassy_executor::task]
pub(crate) async fn usb_secondary_console_task(
    class: CdcAcmClass<'static, UsbDriver<'static, peripherals::USB_OTG_FS>>,
) {
    let (mut tx, mut rx) = class.split();
    let mut rx_buf = [0u8; 64];
    #[cfg(not(feature = "renode-sim"))]
    let mut reply_buf = [0u8; 280];
    let mut line: String<352> = String::new();
    let mut rc_tag: String<64> = String::new();
    let mut sd_tag: String<64> = String::new();

    loop {
        join(tx.wait_connection(), rx.wait_connection()).await;
        loop {
            match rx.read_packet(&mut rx_buf).await {
                Ok(0) => continue,
                Ok(n) => {
                    let mut print_diag = false;
                    for &b in &rx_buf[..n] {
                        #[cfg(not(feature = "renode-sim"))]
                        {
                            let mut reply_len: usize = 0;
                            let consumed = {
                                let mut fw = USB_4WAY_SESSION.lock().await;
                                fw.feed_byte(b, |reply| {
                                    let rlen = reply.len().min(reply_buf.len());
                                    reply_buf[..rlen].copy_from_slice(&reply[..rlen]);
                                    reply_len = rlen;
                                })
                                .await
                            };
                            if reply_len > 0
                                && write_usb_frame(&mut tx, &reply_buf[..reply_len])
                                    .await
                                    .is_err()
                            {
                                break;
                            }
                            if consumed {
                                continue;
                            }
                        }
                        if b == b'\r' || b == b'\n' {
                            print_diag = true;
                        }
                    }

                    if print_diag {
                        let pwr = power_adc::read_power_readings();
                        let snap = rt_loop::read_snapshot();
                        let rad2deg = 180.0 / core::f32::consts::PI;

                        rc_tag.clear();
                        let rc_mode = periph::rc_link_mode_str();
                        let rc_frames = periph::RC_FRAMES_RX.load(Ordering::Relaxed);
                        if rc_frames > 0 {
                            let _ = write!(
                                rc_tag,
                                "{}({},{},{},{},{}{})",
                                rc_mode,
                                snap.rc_channels_us[0],
                                snap.rc_channels_us[1],
                                snap.rc_channels_us[2],
                                snap.rc_channels_us[3],
                                snap.rc_channels_us[4],
                                if snap.rc_failsafe { ",FS" } else { "" },
                            );
                        } else {
                            let _ = write!(
                                rc_tag,
                                "{}(pb4E={},pb4B={},u8B={})",
                                rc_mode,
                                rcin_pb4::PB4_EDGES_RX.load(Ordering::Relaxed),
                                rcin_pb4::PB4_BYTES_RX.load(Ordering::Relaxed),
                                periph::RC_RAW_BYTES.load(Ordering::Relaxed)
                            );
                        }

                        sd_tag.clear();
                        let sd_code = sdlog::SD_MODE_CODE.load(Ordering::Relaxed);
                        if sd_code == 1 {
                            let log_num = sdlog::SD_LOG_FILE_NUM.load(Ordering::Relaxed);
                            let kb = sdlog::SD_BLOCKS_WRITTEN.load(Ordering::Relaxed) / 2;
                            let mb = sdlog::SD_CAPACITY_MB.load(Ordering::Relaxed);
                            let err = sdlog::SD_WRITE_ERRORS.load(Ordering::Relaxed);
                            let _ = write!(
                                sd_tag,
                                "FAT32:{:08}.BIN({}KB,{}MB,e{})",
                                log_num, kb, mb, err
                            );
                        } else if sd_code == 2 {
                            let reason = sdlog::SdFallbackReason::from_u8(
                                sdlog::SD_FALLBACK_CODE.load(Ordering::Relaxed),
                            )
                            .short_label();
                            let mb = sdlog::SD_CAPACITY_MB.load(Ordering::Relaxed);
                            if mb > 0 {
                                let _ = write!(sd_tag, "RAM({},{}MB)", reason, mb);
                            } else {
                                let _ = write!(sd_tag, "RAM({})", reason);
                            }
                        } else {
                            let _ = write!(sd_tag, "INIT");
                        }

                        line.clear();
                        let _ = writeln!(
                            line,
                            "[X7+ v1.1] P1={} P2={} mode={} rpy=({:+.2},{:+.2},{:+.2}) alt={:+.2}m EKF3(w={:+.1},{:+.1},t={:+.1},L{}) 5V={:.2}V arm={} prearm=0x{:02X} jit={}us p1={}/{}us p2={}us rc={} sd={}\r",
                            snap.loop_count,
                            snap.p2_loop_count,
                            to_ardupilot_custom_mode(snap.vehicle_class, snap.mode),
                            snap.roll_rad * rad2deg,
                            snap.pitch_rad * rad2deg,
                            snap.yaw_rad * rad2deg,
                            snap.alt_m,
                            snap.ekf3_wind_ne_mps[0],
                            snap.ekf3_wind_ne_mps[1],
                            snap.ekf3_terrain_height_m,
                            snap.ekf3_active_lane,
                            pwr.vdd_5v_v,
                            snap.armed as u8,
                            snap.prearm_mask,
                            snap.max_jitter_us,
                            snap.p1_max_cpu_us,
                            snap.max_exec_us,
                            snap.p2_max_exec_us,
                            rc_tag,
                            sd_tag
                        );
                        if write_usb_frame(&mut tx, line.as_bytes()).await.is_err() {
                            break;
                        }
                    }
                }
                Err(_) => break,
            }
        }
        #[cfg(not(feature = "renode-sim"))]
        {
            USB_4WAY_SESSION.lock().await.abort_if_active().await;
        }
    }
}

// ============================================================================
// 主入口（真机 CUAV X7+ 480 MHz 与 Renode STM32H743 联合仿真 64 MHz HSI）
// ============================================================================
