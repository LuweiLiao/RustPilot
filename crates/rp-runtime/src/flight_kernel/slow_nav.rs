//! Slow loop navigation helpers the board calls between ticks: baro zeroing, home,
//! mission sync, obstacle, precision landing and ADS-B inputs.

use super::SlowLoopKernel;

impl SlowLoopKernel {
    pub fn zero_baro(&mut self) {
        self.baro_alt_ref_m = None;
    }
    pub fn clear_mission(&mut self) {
        self.mode_mgr.mission.clear();
    }
    pub fn set_mission_item(&mut self, item: rp_flight_core::MissionItem) {
        let _ = self.mode_mgr.mission.set_item(item);
    }
    pub fn set_home(&mut self, lat: i32, lon: i32, alt: f32) {
        let s = self.eskf.vehicle_state();
        self.mode_mgr.set_home_from_state(&s, lat, lon, alt);
    }
    pub fn update_obstacle_sector(&mut self, n: usize, d: f32) {
        let _ = self.mode_mgr.update_obstacle_sector(n, d);
    }
    pub fn update_landing_target(&mut self, x: rp_flight_core::LandingTargetObservation) {
        self.mode_mgr.update_landing_target(x);
    }
    pub fn update_adsb_target(&mut self, x: rp_flight_core::TrafficTarget) {
        self.mode_mgr.update_adsb_target(x);
    }
}
