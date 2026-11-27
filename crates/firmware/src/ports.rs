// SPDX-License-Identifier: BSD-3-Clause
//! Serial port assignment at boot (ADR-0014).
//!
//! For every UART of the board image: the role is the user's `SERn_FUNC`
//! (or the role of the board's default when it is -1); the protocol follows
//! from the role (`RC_PROTO` for a receiver) and is checked against what
//! the port physically offers (`oxi_board::ports::check`). A port whose
//! choice does not fit stays off, and the reason is reported; a role
//! claimed by two ports runs on the first one only. What each port could
//! carry is published as `SERn_ALLOW` for the ground station.

use core::sync::atomic::{AtomicU8, AtomicU32, Ordering};

use core_autopilot::params::Params;
use oxi_board::image::{BoardImage, Uart};
use oxi_board::ports::{Incompatible, Role, UartFunction, allowed, check};

/// UART instances 1..=8 (index 0 = UART 1): `SER1_FUNC` .. `SER8_FUNC`.
pub const PORTS: usize = 8;

/// Bitmask of functions each UART can carry (0: no such port).
pub static ALLOW: [AtomicU32; PORTS] = [const { AtomicU32::new(0) }; PORTS];
/// Per UART: the function code in the low nibble, the state above.
static STATE: [AtomicU8; PORTS] = [const { AtomicU8::new(0) }; PORTS];
/// Per UART: an `Incompatible` reason (1..) when the choice does not fit.
static WHY: [AtomicU8; PORTS] = [const { AtomicU8::new(0) }; PORTS];

const ABSENT: u8 = 0;
const RUNNING: u8 = 1;
const UNFIT: u8 = 2;
const DUPLICATE: u8 = 3;
const NO_TASK: u8 = 4;

/// The ports the I/O tasks get.
#[derive(Clone, Copy, Default)]
pub struct Assignment {
    /// CRSF receiver.
    pub rc: Option<Uart>,
    /// Video transmitter port and its protocol (SmartAudio or Tramp).
    pub vtx: Option<(Uart, UartFunction)>,
    /// GNSS receiver (UBX).
    pub gnss: Option<Uart>,
    /// Syslink to a radio co-processor (ADR-0024).
    pub syslink: Option<Uart>,
    /// ADS-B traffic receiver (MAVLink in).
    #[cfg(oxi_traffic)]
    pub traffic: Option<Uart>,
}

fn choice(table: &Params, u: &Uart) -> Option<Role> {
    usize::from(u.instance).checked_sub(1)?;
    match table.ports.ser_func(usize::from(u.instance)) {
        Some(-1) | None => UartFunction::from_name(u.function.as_str()).map(UartFunction::role),
        Some(c) => Role::from_user_code(c),
    }
}

/// The receiver protocol: the user's `RC_PROTO`, else the one the board
/// file names on its receiver port, else CRSF.
fn rc_protocol(b: &BoardImage, table: &Params) -> UartFunction {
    match table.ports.rc_proto {
        1 => UartFunction::Crsf,
        2 => UartFunction::Sbus,
        _ => b
            .uarts
            .iter()
            .flatten()
            .filter_map(|u| UartFunction::from_name(u.function.as_str()))
            .find(|f| f.role() == Role::Rc)
            .unwrap_or(UartFunction::Crsf),
    }
}

/// The video transmitter protocol: the user's `VTX_PROTO`, else the one
/// the board file names on its VTX port, else SmartAudio.
fn vtx_protocol(b: &BoardImage, table: &Params) -> UartFunction {
    match table.vtx.proto {
        1 => UartFunction::SmartAudio,
        2 => UartFunction::Tramp,
        _ => b
            .uarts
            .iter()
            .flatten()
            .filter_map(|u| UartFunction::from_name(u.function.as_str()))
            .find(|f| f.role() == Role::Vtx)
            .unwrap_or(UartFunction::SmartAudio),
    }
}

/// What a port can carry in this build: the traffic receiver only where
/// its task is built (`oxi_traffic`), so the ground station does not offer
/// it elsewhere.
fn offered(caps: oxi_board::ports::PortCaps) -> u32 {
    let all = allowed(caps);
    if cfg!(oxi_traffic) {
        all
    } else {
        all & !(1 << UartFunction::Traffic as u32)
    }
}

/// Resolves every port of `b`; call once at boot.
pub fn assign(b: &BoardImage, table: &Params) -> Assignment {
    let mut a = Assignment::default();
    let mut taken = 0u32;
    let rc = rc_protocol(b, table);
    let vtx = vtx_protocol(b, table);
    for u in b.uarts.iter().flatten() {
        let Some(slot) = usize::from(u.instance)
            .checked_sub(1)
            .filter(|&i| i < PORTS)
        else {
            continue;
        };
        ALLOW[slot].store(offered(u.caps()), Ordering::Relaxed);
        let Some(role) = choice(table, u) else {
            continue;
        };
        let f = role.protocol(rc, vtx);
        let code = f as u8;
        let claim = 1 << role as u32;
        let state = if let Err(why) = check(f, u.caps()) {
            WHY[slot].store(why as u8 + 1, Ordering::Relaxed);
            UNFIT
        } else if role != Role::None && taken & claim != 0 {
            DUPLICATE
        } else {
            taken |= claim;
            match f {
                UartFunction::Crsf => {
                    a.rc = Some(*u);
                    RUNNING
                }
                UartFunction::SmartAudio | UartFunction::Tramp => {
                    a.vtx = Some((*u, f));
                    RUNNING
                }
                UartFunction::Ubx => {
                    a.gnss = Some(*u);
                    RUNNING
                }
                UartFunction::Syslink => {
                    a.syslink = Some(*u);
                    RUNNING
                }
                #[cfg(oxi_traffic)]
                UartFunction::Traffic => {
                    a.traffic = Some(*u);
                    RUNNING
                }
                UartFunction::None => RUNNING,
                // MAVLink on a UART and SBUS have no task yet; the traffic
                // receiver has none in a build without `oxi_traffic`.
                _ => NO_TASK,
            }
        };
        STATE[slot].store((state << 4) | code, Ordering::Relaxed);
    }
    a
}

const fn short(code: u8) -> &'static str {
    match code {
        0 => "off",
        1 => "mav",
        2 => "crsf",
        3 => "sbus",
        4 => "ubx",
        5 => "sa",
        6 => "tramp",
        7 => "syslink",
        8 => "traffic",
        _ => "?",
    }
}

fn reason(code: u8) -> &'static str {
    [
        Incompatible::NeedsRx,
        Incompatible::NeedsTx,
        Incompatible::NeedsInvertedRx,
        Incompatible::RxBehindInverter,
    ]
    .into_iter()
    .find(|w| *w as u8 + 1 == code)
    .map_or("unfit", Incompatible::text)
}

/// `ports 1:sa 2:crsf 6:ubx-` (`-`: no task yet), or the first problem.
pub fn text(t: &mut impl core::fmt::Write) {
    for (i, st) in STATE.iter().enumerate() {
        let s = st.load(Ordering::Relaxed);
        let (state, code) = (s >> 4, s & 0x0F);
        if state == UNFIT {
            let _ = write!(
                t,
                "port {}: {} {}",
                i + 1,
                short(code),
                reason(WHY[i].load(Ordering::Relaxed))
            );
            return;
        }
        if state == DUPLICATE {
            let _ = write!(t, "port {}: {} already on another port", i + 1, short(code));
            return;
        }
    }
    let _ = write!(t, "ports");
    for (i, st) in STATE.iter().enumerate() {
        let s = st.load(Ordering::Relaxed);
        let (state, code) = (s >> 4, s & 0x0F);
        if state != ABSENT {
            let _ = write!(
                t,
                " {}:{}{}",
                i + 1,
                short(code),
                if state == NO_TASK { "-" } else { "" }
            );
        }
    }
}
