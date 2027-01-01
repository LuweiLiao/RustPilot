//! 标定结果求解与持久化任务：陀螺 / 加计结果落盘，以及 3D 磁罗盘标定。

use core::sync::atomic::Ordering;

use embassy_futures::select::{select, Either};
use embassy_time::Timer;
use rp_ap_compat::mavlink_ext::{
    encode_command_long, MAV_SEVERITY_ERROR, MAV_SEVERITY_INFO, MAV_SEVERITY_WARNING,
};
use rp_ap_compat::mavlink_gcs::{
    encode_mag_cal_progress, encode_mag_cal_report, MagCalProgress as MavMagCalProgress,
    MagCalReport as MavMagCalReport, MAG_CAL_FAILED, MAG_CAL_RUNNING_STEP_ONE, MAG_CAL_SUCCESS,
    MAV_CMD_ACCELCAL_VEHICLE_POS,
};
use rp_estimator::{AccelCalibrator, AccelFace, MagCalibrator};
use rp_params::CoreParams;

use crate::board_state::*;
use crate::rt_loop::{self, face_prompt_text, CalEvent};
use crate::safety_buzzer::{self, TonePattern as BuzzerTonePattern};

/// 后台标定结果求解、FRAM 持久化与 3D 磁罗盘标定任务（Thread Mode，绝不阻塞 1 kHz 实时环）
#[embassy_executor::task]
pub(crate) async fn cal_commit_task() -> ! {
    let mut mag_cal = MagCalibrator::new();
    let mut mag_autosave = true;
    let mut last_mag_ts: u64 = 0;
    let mut mag_prog_tick: u8 = 0;

    loop {
        let wait_rt = rt_loop::recv_cal_event();
        let wait_mag_cmd = CAL.mag_cmd.wait();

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

async fn commit_params_update(mutate: impl FnOnce(&mut CoreParams)) {
    let new_params = {
        let mut p = PARAMS.core.lock().await;
        mutate(&mut p);
        *p
    };
    rt_loop::notify_param_update(new_params);
    STORAGE.fram_save.signal(new_params);
}

async fn handle_rt_cal_event(ev: CalEvent) {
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
            CAL.pending_accel_face
                .store(face.mavlink_pos(), Ordering::Relaxed);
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
                let _ = REPLY.telem1.try_send(MavReplyFrame { buf, len: n });
            }
            push_statustext(MAV_SEVERITY_INFO, face_prompt_text(face));
        }
        CalEvent::AccelSolveFaces(faces) => {
            CAL.pending_accel_face.store(0, Ordering::Relaxed);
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
            CAL.pending_accel_face.store(0, Ordering::Relaxed);
            safety_buzzer::play_tone(BuzzerTonePattern::CalFail);
            push_statustext(MAV_SEVERITY_WARNING, msg);
        }
    }
}

async fn handle_mag_cal_cmd(cmd: MagCalCmd, mag_cal: &mut MagCalibrator, autosave: &mut bool) {
    match cmd {
        MagCalCmd::Start { autosave: save } => {
            *autosave = save;
            mag_cal.start();
            CAL.mag_active.store(true, Ordering::Relaxed);
            push_statustext(MAV_SEVERITY_INFO, "Mag 3D cal started: rotate in all axes");
        }
        MagCalCmd::Accept => {
            finish_mag_cal(mag_cal, true).await;
        }
        MagCalCmd::Cancel => {
            mag_cal.stop();
            CAL.mag_active.store(false, Ordering::Relaxed);
            push_statustext(MAV_SEVERITY_INFO, "Mag cal cancelled");
        }
    }
}

async fn finish_mag_cal(mag_cal: &mut MagCalibrator, save: bool) {
    mag_cal.stop();
    CAL.mag_active.store(false, Ordering::Relaxed);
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
