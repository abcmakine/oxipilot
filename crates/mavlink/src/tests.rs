// SPDX-License-Identifier: BSD-3-Clause
//! MAVLink framing and message tests.

use super::*;

const OURS: Endpoint = Endpoint {
    sysid: 1,
    compid: 1,
};

mod crc;
mod info;
mod log;
mod parser;
mod round_trip;
mod semantics;
mod traffic;

fn round_trip<M: Message + PartialEq + core::fmt::Debug + Copy>(m: M) {
    let mut out = [0u8; MAX_FRAME_LEN];
    let n = encode(&m, 7, OURS, &mut out);
    let mut p = Parser::new();
    let mut got = None;
    for &b in &out[..n] {
        if let Some(f) = p.push(b) {
            got = Some(f);
        }
    }
    let f = got.expect("frame was not decoded");
    assert_eq!(f.seq, 7);
    assert_eq!(f.from, OURS);
    assert_eq!(f.parse::<M>(), Some(m));
    assert_eq!(p.dropped(), 0);
}

const RECEIVER: Endpoint = Endpoint {
    sysid: 1,
    compid: 156,
};
