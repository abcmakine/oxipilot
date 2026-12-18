// SPDX-License-Identifier: BSD-3-Clause
//! A plane's log decodes: its header names the plane vehicle, which a
//! decoder built without the plane class refuses (ADR-0052), with every
//! record after the header.

use core_autopilot::params::Params;
use core_types::{ComplianceConfig, ResetCause};
use core_vehicle::{Airframe, PlaneParams, Vehicle};
use oxi_log::{LogHeader, RECOMMENDED_BUF, write_header_frames};

use super::decode;

fn plane_header(a: &'static Airframe) -> LogHeader {
    LogHeader {
        loop_rate_hz: 1000.0,
        rng_seed: 7,
        vehicle: Vehicle::from_plane(PlaneParams::reference_on(a)).unwrap(),
        compliance: ComplianceConfig::regulated(),
        params: Params::DEFAULT,
        reset_cause: ResetCause::Watchdog,
        board_outputs: 4,
        board_functions: [0; 16],
        platform_fault: false,
    }
}

#[test]
fn a_plane_log_header_decodes_for_every_airframe() {
    for a in &core_vehicle::airframe::AIRFRAMES {
        let h = plane_header(a);
        let mut bytes = Vec::new();
        let mut buf = [0u8; RECOMMENDED_BUF];
        write_header_frames(&h, &mut buf, |f| bytes.extend_from_slice(f)).unwrap();
        let d = decode(&bytes);
        assert_eq!(d.refusal(), None, "{}", a.name);
        assert_eq!(d.headers, vec![h], "{}", a.name);
    }
}
