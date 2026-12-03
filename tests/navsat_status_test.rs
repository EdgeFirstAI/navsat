// Copyright 2025 Au-Zone Technologies Inc.
// SPDX-License-Identifier: Apache-2.0

//! A GPS outage must publish STATUS_NO_FIX, not a fabricated STATUS_FIX at
//! (0, 0, 0).

use edgefirst_navsat::create_navsat_fix_from_tpv;
use edgefirst_schemas::{builtin_interfaces, sensor_msgs::nav_sat_status};
use gpsd_proto::{Mode, Tpv};

fn make_tpv(mode: Mode, lat: Option<f64>, lon: Option<f64>, alt: Option<f32>) -> Tpv {
    Tpv {
        device: None,
        status: None,
        mode,
        time: None,
        ept: None,
        leapseconds: None,
        alt_msl: None,
        alt_hae: None,
        geoid_sep: None,
        lat,
        lon,
        alt,
        epx: None,
        epy: None,
        epv: None,
        track: None,
        speed: None,
        climb: None,
        epd: None,
        eps: None,
        epc: None,
        eph: None,
    }
}

#[test]
fn no_fix_reports_status_no_fix_not_status_fix() {
    let tpv = make_tpv(Mode::NoFix, None, None, None);
    let stamp = builtin_interfaces::Time { sec: 0, nanosec: 0 };
    let msg = create_navsat_fix_from_tpv(&tpv, stamp).expect("valid NavSatFix");

    assert_ne!(
        msg.status().status,
        nav_sat_status::STATUS_FIX,
        "a GPS outage (mode = NoFix) must not be published as STATUS_FIX at (0, 0, 0)"
    );
    assert_eq!(msg.status().status, nav_sat_status::STATUS_NO_FIX);
}

#[test]
fn fix_3d_still_reports_status_fix() {
    let tpv = make_tpv(Mode::Fix3d, Some(45.4215), Some(-75.6972), Some(100.0));
    let stamp = builtin_interfaces::Time { sec: 0, nanosec: 0 };
    let msg = create_navsat_fix_from_tpv(&tpv, stamp).expect("valid NavSatFix");

    assert_eq!(msg.status().status, nav_sat_status::STATUS_FIX);
    assert_eq!(msg.latitude(), 45.4215);
    assert_eq!(msg.longitude(), -75.6972);
}

#[test]
fn fix_2d_still_reports_status_fix() {
    let tpv = make_tpv(Mode::Fix2d, Some(45.4215), Some(-75.6972), None);
    let stamp = builtin_interfaces::Time { sec: 0, nanosec: 0 };
    let msg = create_navsat_fix_from_tpv(&tpv, stamp).expect("valid NavSatFix");

    assert_eq!(msg.status().status, nav_sat_status::STATUS_FIX);
}
