//! `ArduSitl` 实例构造：硬件 ID 参数、估计器初值与黑匣子启动头。

use std::collections::VecDeque;

use rp_ap_compat::mavftp::MavFtpServer;
use rp_bus::{BatteryStatus, FlightBus, RcInput, TimestampUs};
use rp_control::{AllocationStatus, AttitudeRateSetpoint, CascadedPidController, DynamicAllocator};
use rp_estimator::{EskfConfig, EskfCore, ImuFrontend};
use rp_flight_core::{
    CameraTriggerScheduler, FailsafeArbiter, FlightModeManager, MotorTestController,
    SafetyOutputStage,
};
use rp_logger::BlackboxStore;
use rp_math::{EulerRpy, Vec3};
use rp_params::{devid, CoreParams, ExtendedParams};
use rp_vehicles::{FlightMode, VehicleClass};

use super::physics_step::isa_pressure_pa;
use super::{ArduSitl, LogDownloadJob, PhysicsBackend, SitlHome, SITL_STEP_HZ};

impl ArduSitl {
    pub fn new(frame_class: u8, home: SitlHome, backend: PhysicsBackend) -> Self {
        let mut params = CoreParams::default();
        params.frame_class = frame_class;
        params.brd_type = devid::AP_HW_CUAV_X7_PRO;
        params.brd_serial_num = 0x5171_0001;
        params.stat_bootcnt = 1;
        params.sysid_thismav = 1;
        params.brd_safety_deflt = false;
        // 填充 ArduPilot 标准 24-bit SITL HWID（BUS_TYPE_SITL = 4）
        params.ins_acc_id =
            devid::make_devid(devid::BUS_TYPE_SITL, 0, 0, devid::DEVTYPE_INS_ICM42688);
        params.ins_gyr_id = params.ins_acc_id;
        params.ins_acc2_id =
            devid::make_devid(devid::BUS_TYPE_SITL, 0, 1, devid::DEVTYPE_INS_ICM20689);
        params.ins_gyr2_id = params.ins_acc2_id;
        params.ins_acc3_id =
            devid::make_devid(devid::BUS_TYPE_SITL, 0, 2, devid::DEVTYPE_INS_ICM20689);
        params.ins_gyr3_id = params.ins_acc3_id;
        params.baro1_devid =
            devid::make_devid(devid::BUS_TYPE_SITL, 0, 0, devid::DEVTYPE_BARO_MS5611);
        params.baro2_devid =
            devid::make_devid(devid::BUS_TYPE_SITL, 0, 1, devid::DEVTYPE_BARO_MS5611);
        params.compass_dev_id =
            devid::make_devid(devid::BUS_TYPE_SITL, 0, 0, devid::DEVTYPE_RM3100);
        params.compass_prio1_id = params.compass_dev_id;
        params.log_backend_type = 1;

        let vehicle = VehicleClass::from_frame_class(frame_class);
        let allocator = DynamicAllocator::from_frame_class(frame_class);
        let mut eskf = EskfCore::new(EskfConfig::default());
        let init_yaw = home.heading_deg.to_radians();
        eskf.set_initial_euler(EulerRpy {
            roll: 0.0,
            pitch: 0.0,
            yaw: init_yaw,
        });
        eskf.set_initial_pos_vel(Vec3::zero(), Vec3::zero());
        // 初始立即融合一次地面气压与 GNSS，使 EKF 开机即具备位置健康态（与 ArduPilot SITL 一致）
        let _ = eskf.fuse_baro(0.0, 0.25);
        let _ = eskf.fuse_gnss_pos_vel(Vec3::zero(), Vec3::zero(), 0.5, 0.2);

        let mut mode_mgr = FlightModeManager::new(FlightMode::Stabilize);
        mode_mgr.rtl_altitude_m = params.rtl_alt_m;
        mode_mgr.land_descent_mps = params.land_speed_mps;
        mode_mgr.set_home(rp_flight_core::HomePosition {
            lat_1e7: home.lat_e7(),
            lon_1e7: home.lon_e7(),
            alt_m: home.alt_m,
            ned_origin: [0.0; 3],
            valid: true,
        });

        let mut blackbox: BlackboxStore<65536> = BlackboxStore::new();
        blackbox.set_board_info(
            "RustPilot SITL v1.0.0 (Euler-Free SO3/SE3)\nBoard: CUAV-X7Plus-SITL (248 Params)\nLogFormat: ArduPilot DataFlash .bin\n",
        );
        blackbox.write_boot_header(&params, "RustPilot SITL v1.0.0 Boot");

        let mut rc_channels_us = [1500u16; 16];
        rc_channels_us[2] = 1000; // 油门最低，安全可解锁

        let bus = FlightBus {
            battery: BatteryStatus {
                timestamp: TimestampUs(0),
                voltage_v: 24.6,
                current_a: 0.8,
                remaining_pct: 98,
                healthy: true,
            },
            rc: RcInput {
                timestamp: TimestampUs(0),
                roll: 0.0,
                pitch: 0.0,
                yaw: 0.0,
                throttle: 0.0,
                aux: [0.0; 12],
                failsafe: false,
                link_quality: 100,
            },
            state: eskf.vehicle_state(),
            ..FlightBus::default()
        };

        Self {
            vehicle,
            home,
            params,
            extended_params: ExtendedParams::default(),
            bus,
            backend,
            imu_front: ImuFrontend::new(SITL_STEP_HZ as f32, params.gyro_lpf_hz, 20.0),
            eskf,
            mode_mgr,
            failsafe: FailsafeArbiter::default(),
            controller: CascadedPidController::new(),
            allocator,
            motor_test: MotorTestController::new(),
            blackbox,
            mavftp: MavFtpServer::new(),
            camera: CameraTriggerScheduler::default(),
            armed_stage: None,
            disarmed_stage: Some(SafetyOutputStage::new_disarmed()),
            prev_sat: AllocationStatus::default(),
            last_target: AttitudeRateSetpoint::default(),
            sim_time_us: 0,
            step_count: 0,
            truth_pos_ned: [0.0; 3],
            truth_vel_ned: [0.0; 3],
            truth_att_rpy: [0.0, 0.0, init_yaw],
            baro_press_pa: isa_pressure_pa(home.alt_m),
            mag_mgauss: [250, 0, 400],
            rc_channels_us,
            aux_servo_override: [None; 8],
            upload_active: false,
            upload_expected: 0,
            upload_next_seq: 0,
            cal_active: false,
            pending_accel_face: 0,
            log_dl: LogDownloadJob::default(),
            tx_seq: 0,
            telem_tick: 0,
            banner_sent: false,
            ekf_announced: false,
            outbound: VecDeque::with_capacity(64),
        }
    }
}
