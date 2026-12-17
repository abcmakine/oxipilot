// SPDX-License-Identifier: BSD-3-Clause
//! Parameters: the autopilot's and the OSD settings' (component 157).

use oxi_mavlink::{
    Endpoint, Frame, MAX_FRAME_LEN, ParamRequestList, ParamRequestRead, ParamSet, encode,
};

use super::VEHICLE;
use crate::target::transport::{Transport, write};
use crate::{osd, params};

/// The OSD settings' MAVLink identity (ADR-0027): same system, component
/// 157. It sends only `PARAM_VALUE` (no heartbeat).
pub(crate) const OSD_ENDPOINT: Endpoint = Endpoint {
    sysid: VEHICLE.sysid,
    compid: osd::COMPONENT,
};

/// PARAM_REQUEST_LIST / PARAM_REQUEST_READ / PARAM_SET, to the autopilot
/// or, addressed exactly to component 157, to the OSD settings (a
/// broadcast is answered by the autopilot alone, ADR-0027).
pub(crate) async fn handle_params(f: &Frame, class: &mut Transport, seq: &mut u8) {
    let (osd, reply) = if let Some(m) = f.parse::<ParamRequestList>() {
        let osd = m.target_component == osd::COMPONENT;
        let n = if osd { osd::count() } else { params::count() };
        for i in 0..n {
            send_param(osd, i, class, seq).await;
        }
        (osd, None)
    } else if let Some(r) = f.parse::<ParamRequestRead>() {
        let osd = r.target_component == osd::COMPONENT;
        let by_name = if osd {
            osd::index_of(r.param_id)
        } else {
            params::index_of(r.param_id)
        };
        (osd, usize::try_from(r.param_index).ok().or(by_name))
    } else if let Some(s) = f.parse::<ParamSet>() {
        if s.target_component == osd::COMPONENT {
            // Applied at once (the OSD task reads the table each frame).
            (true, osd::request_set(s.param_id, s.param_value))
        } else {
            let i = params::request_set(s.param_id, s.param_value);
            // The answer carries the value in effect: let the loop apply it.
            embassy_time::Timer::after_millis(5).await;
            (false, i)
        }
    } else {
        return;
    };
    if let Some(i) = reply {
        send_param(osd, i, class, seq).await;
    }
}

/// `PARAM_VALUE` of index `i`: the autopilot's, or the OSD settings' sent
/// as component 157.
pub(crate) async fn send_param(osd: bool, i: usize, class: &mut Transport, seq: &mut u8) {
    let (m, from) = if osd {
        (osd::value(i), OSD_ENDPOINT)
    } else {
        (params::value(i), VEHICLE)
    };
    let Some(m) = m else { return };
    let mut b = [0u8; MAX_FRAME_LEN];
    let n = encode(&m, *seq, from, &mut b);
    *seq = seq.wrapping_add(1);
    let _ = write(class, &b[..n]).await;
}
