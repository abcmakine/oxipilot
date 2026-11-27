// SPDX-License-Identifier: BSD-3-Clause
//! Which UART function a port can carry (ADR-0014).
//!
//! The user assigns a [`Role`] to a port (receiver, GNSS, ...); the
//! protocol is a setting of the device, and [`UartFunction`] is that
//! protocol. A board file states what each UART physically is (which pins reach a
//! pad, whether the RX pin goes through a hardware inverter); the MCU table
//! states whether the MCU's UART can invert by itself (STM32F4: no;
//! F7/H7: yes). From that, [`check`] says whether a function fits the port
//! and, when it does not, why. The same rule serves `boardlint` (the
//! board's default), the firmware (the user's choice, at boot) and the
//! ground station (the list it offers, from [`allowed`]).

/// A protocol a UART can carry. The numbers are stable: they are bits of
/// [`allowed`] (`SERn_ALLOW`) and, for receivers, values of `RC_PROTO`.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[repr(u8)]
pub enum UartFunction {
    /// Nothing.
    None = 0,
    /// MAVLink 2 telemetry.
    Mavlink2 = 1,
    /// CRSF / ExpressLRS receiver.
    Crsf = 2,
    /// SBUS receiver (inverted signal).
    Sbus = 3,
    /// u-blox GNSS (UBX).
    Ubx = 4,
    /// SmartAudio video transmitter control (one wire, TX pin).
    SmartAudio = 5,
    /// IRC Tramp video transmitter control (one wire, TX pin).
    Tramp = 6,
    /// Syslink to a radio co-processor that owns the radio link, the
    /// battery and the power button (Bitcraze's protocol, `oxi-crtp`).
    /// Needs both pins and the port's flow-control input.
    Syslink = 7,
    /// MAVLink in from an ADS-B traffic receiver (`ADSB_VEHICLE`, MAVLink 1
    /// or 2). Receive only: needs the RX pin, not the TX pin.
    Traffic = 8,
}

impl UartFunction {
    /// Every function, in code order.
    pub const ALL: [Self; 9] = [
        Self::None,
        Self::Mavlink2,
        Self::Crsf,
        Self::Sbus,
        Self::Ubx,
        Self::SmartAudio,
        Self::Tramp,
        Self::Syslink,
        Self::Traffic,
    ];

    /// The name used in board files and the driver manifest.
    #[must_use]
    pub const fn name(self) -> &'static str {
        match self {
            Self::None => "none",
            Self::Mavlink2 => "mavlink2",
            Self::Crsf => "crsf",
            Self::Sbus => "sbus",
            Self::Ubx => "ubx",
            Self::SmartAudio => "smartaudio",
            Self::Tramp => "tramp",
            Self::Syslink => "syslink",
            Self::Traffic => "traffic",
        }
    }

    /// From a board-file name (an empty name is `None`).
    #[must_use]
    pub fn from_name(s: &str) -> Option<Self> {
        if s.is_empty() {
            return Some(Self::None);
        }
        Self::ALL.into_iter().find(|f| f.name() == s)
    }

    /// From a parameter value.
    #[must_use]
    pub fn from_code(c: i32) -> Option<Self> {
        Self::ALL.into_iter().find(|f| *f as i32 == c)
    }
}

/// What a port is for, as the user sees it (`SERn_FUNC`). The user picks a
/// role per port; which protocol the device speaks is a setting of that
/// device (`RC_PROTO`), not of the port. The numbers are stable.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[repr(u8)]
pub enum Role {
    /// Nothing.
    None = 0,
    /// Telemetry to a ground station or companion.
    Telemetry = 1,
    /// Radio control receiver.
    Rc = 2,
    /// GNSS receiver.
    Gps = 3,
    /// Video transmitter control.
    Vtx = 4,
    /// Link to a radio co-processor wired to the port (pilot input,
    /// telemetry and battery in one). Comes only from the board file: the
    /// port is hard-wired, so `SERn_FUNC` does not offer it (its range
    /// stops at 4); the user can still turn the port off with 0.
    Syslink = 5,
    /// ADS-B traffic receiver: its reports are passed on to the ground
    /// station.
    Traffic = 6,
}

impl Role {
    /// Every role, in code order.
    pub const ALL: [Self; 7] = [
        Self::None,
        Self::Telemetry,
        Self::Rc,
        Self::Gps,
        Self::Vtx,
        Self::Syslink,
        Self::Traffic,
    ];

    /// From a role code.
    #[must_use]
    pub fn from_code(c: i32) -> Option<Self> {
        Self::ALL.into_iter().find(|r| *r as i32 == c)
    }

    /// From a `SERn_FUNC` value: every role but [`Role::Syslink`], which
    /// only a board file gives (its range reaches 6 for the traffic
    /// receiver, so 5 is in it and is refused here).
    #[must_use]
    pub fn from_user_code(c: i32) -> Option<Self> {
        Self::from_code(c).filter(|r| *r != Self::Syslink)
    }

    /// The protocol this role speaks on the wire; `rc` and `vtx` are the
    /// receiver and video transmitter protocols the user chose. Roles with
    /// one protocol so far have no choice.
    #[must_use]
    pub const fn protocol(self, rc: UartFunction, vtx: UartFunction) -> UartFunction {
        match self {
            Self::None => UartFunction::None,
            Self::Telemetry => UartFunction::Mavlink2,
            Self::Rc => rc,
            Self::Gps => UartFunction::Ubx,
            Self::Vtx => vtx,
            Self::Syslink => UartFunction::Syslink,
            Self::Traffic => UartFunction::Traffic,
        }
    }
}

impl UartFunction {
    /// The role a protocol belongs to.
    #[must_use]
    pub const fn role(self) -> Role {
        match self {
            Self::None => Role::None,
            Self::Mavlink2 => Role::Telemetry,
            Self::Crsf | Self::Sbus => Role::Rc,
            Self::Ubx => Role::Gps,
            Self::SmartAudio | Self::Tramp => Role::Vtx,
            Self::Syslink => Role::Syslink,
            Self::Traffic => Role::Traffic,
        }
    }
}

/// What a UART physically offers.
#[derive(Clone, Copy, PartialEq, Eq, Debug, Default)]
pub struct PortCaps {
    /// A TX pin reaches a pad.
    pub tx: bool,
    /// An RX pin reaches a pad.
    pub rx: bool,
    /// The RX pad goes through a hardware inverter on the board.
    pub rx_inverted: bool,
    /// The MCU's UART can invert its signals by itself.
    pub mcu_invert: bool,
    /// The port has a flow-control input (`flow` in the board file).
    pub flow: bool,
}

/// Why a function does not fit a port.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Incompatible {
    /// The function needs an RX pin and the port has none.
    NeedsRx,
    /// The function needs a TX pin and the port has none.
    NeedsTx,
    /// The function needs an inverted RX (SBUS): no inverter on the board
    /// and the MCU cannot invert.
    NeedsInvertedRx,
    /// The RX pin is behind an inverter, which breaks a normal UART signal.
    RxBehindInverter,
    /// The function needs a flow-control input and the port has none.
    NeedsFlow,
}

impl Incompatible {
    /// A short reason for logs and the ground station.
    #[must_use]
    pub const fn text(self) -> &'static str {
        match self {
            Self::NeedsRx => "needs an RX pin",
            Self::NeedsTx => "needs a TX pin",
            Self::NeedsInvertedRx => "needs an inverted RX",
            Self::RxBehindInverter => "RX is behind an inverter",
            Self::NeedsFlow => "needs a flow-control pin",
        }
    }
}

/// Whether `f` fits a port with `caps`.
///
/// # Errors
/// The first reason it does not.
pub const fn check(f: UartFunction, caps: PortCaps) -> Result<(), Incompatible> {
    // A normal (non-inverted) RX signal works on a plain RX pin, or on an
    // inverter pin only when the MCU can invert it back.
    let normal_rx = !caps.rx_inverted || caps.mcu_invert;
    let inverted_rx = caps.rx_inverted || caps.mcu_invert;
    match f {
        UartFunction::None => Ok(()),
        UartFunction::SmartAudio | UartFunction::Tramp => {
            if caps.tx {
                Ok(())
            } else {
                Err(Incompatible::NeedsTx)
            }
        }
        UartFunction::Sbus => {
            if !caps.rx {
                Err(Incompatible::NeedsRx)
            } else if !inverted_rx {
                Err(Incompatible::NeedsInvertedRx)
            } else {
                Ok(())
            }
        }
        UartFunction::Crsf | UartFunction::Traffic => {
            if !caps.rx {
                Err(Incompatible::NeedsRx)
            } else if !normal_rx {
                Err(Incompatible::RxBehindInverter)
            } else {
                Ok(())
            }
        }
        UartFunction::Mavlink2 | UartFunction::Ubx => {
            if !caps.rx {
                Err(Incompatible::NeedsRx)
            } else if !caps.tx {
                Err(Incompatible::NeedsTx)
            } else if !normal_rx {
                Err(Incompatible::RxBehindInverter)
            } else {
                Ok(())
            }
        }
        UartFunction::Syslink => {
            if !caps.rx {
                Err(Incompatible::NeedsRx)
            } else if !caps.tx {
                Err(Incompatible::NeedsTx)
            } else if !normal_rx {
                Err(Incompatible::RxBehindInverter)
            } else if !caps.flow {
                Err(Incompatible::NeedsFlow)
            } else {
                Ok(())
            }
        }
    }
}

/// Bit `code` set for every function that fits (bit 0, `None`, always).
#[must_use]
pub fn allowed(caps: PortCaps) -> u32 {
    UartFunction::ALL
        .into_iter()
        .filter(|f| check(*f, caps).is_ok())
        .fold(0, |m, f| m | (1 << f as u32))
}

#[cfg(test)]
mod tests {
    use super::*;

    const FULL: PortCaps = PortCaps {
        tx: true,
        rx: true,
        rx_inverted: false,
        mcu_invert: false,
        flow: false,
    };

    #[test]
    fn a_plain_full_port_takes_everything_but_sbus_and_syslink_on_an_f4() {
        for f in UartFunction::ALL {
            let ok = check(f, FULL).is_ok();
            assert_eq!(
                ok,
                f != UartFunction::Sbus && f != UartFunction::Syslink,
                "{f:?}"
            );
        }
        assert_eq!(
            check(UartFunction::Sbus, FULL),
            Err(Incompatible::NeedsInvertedRx)
        );
    }

    #[test]
    fn an_inverter_pin_takes_sbus_and_refuses_normal_receivers() {
        let inv = PortCaps {
            rx_inverted: true,
            ..FULL
        };
        assert_eq!(check(UartFunction::Sbus, inv), Ok(()));
        assert_eq!(
            check(UartFunction::Crsf, inv),
            Err(Incompatible::RxBehindInverter)
        );
        assert_eq!(
            check(UartFunction::SmartAudio, inv),
            Ok(()),
            "TX is unaffected"
        );
    }

    #[test]
    fn an_mcu_that_inverts_takes_both_signals() {
        let f7 = PortCaps {
            mcu_invert: true,
            ..FULL
        };
        assert_eq!(check(UartFunction::Sbus, f7), Ok(()));
        assert_eq!(check(UartFunction::Crsf, f7), Ok(()));
    }

    #[test]
    fn a_tx_only_pad_is_only_for_smartaudio() {
        let tx_only = PortCaps { rx: false, ..FULL };
        assert_eq!(check(UartFunction::SmartAudio, tx_only), Ok(()));
        assert_eq!(
            check(UartFunction::Mavlink2, tx_only),
            Err(Incompatible::NeedsRx)
        );
        assert_eq!(allowed(tx_only), (1 << 0) | (1 << 5) | (1 << 6));
    }

    #[test]
    fn every_protocol_has_a_role_and_the_role_leads_back() {
        for f in UartFunction::ALL {
            let r = f.role();
            assert_eq!(Role::from_code(r as i32), Some(r));
            // The receiver protocol is the user's; the others are fixed.
            assert_eq!(r.protocol(f, f), f, "{f:?}");
        }
        assert_eq!(
            Role::Rc.protocol(UartFunction::Sbus, UartFunction::Tramp),
            UartFunction::Sbus
        );
        assert_eq!(
            Role::Vtx.protocol(UartFunction::Sbus, UartFunction::Tramp),
            UartFunction::Tramp
        );
        assert_eq!(Role::from_code(5), Some(Role::Syslink));
        assert_eq!(Role::from_code(6), Some(Role::Traffic));
        assert_eq!(Role::from_code(7), None);
    }

    #[test]
    fn the_user_cannot_pick_syslink_but_can_pick_the_traffic_receiver() {
        assert_eq!(Role::from_user_code(5), None);
        assert_eq!(Role::from_user_code(6), Some(Role::Traffic));
        assert_eq!(Role::from_user_code(1), Some(Role::Telemetry));
        assert_eq!(Role::from_user_code(-1), None);
    }

    #[test]
    fn a_traffic_receiver_needs_only_a_plain_rx_pin() {
        let rx_only = PortCaps { tx: false, ..FULL };
        assert_eq!(check(UartFunction::Traffic, rx_only), Ok(()));
        assert_eq!(
            check(UartFunction::Traffic, PortCaps { rx: false, ..FULL }),
            Err(Incompatible::NeedsRx)
        );
        assert_eq!(
            check(
                UartFunction::Traffic,
                PortCaps {
                    rx_inverted: true,
                    ..FULL
                }
            ),
            Err(Incompatible::RxBehindInverter)
        );
    }

    #[test]
    fn syslink_needs_the_flow_control_pin() {
        assert_eq!(
            check(UartFunction::Syslink, FULL),
            Err(Incompatible::NeedsFlow)
        );
        let with_flow = PortCaps { flow: true, ..FULL };
        assert_eq!(check(UartFunction::Syslink, with_flow), Ok(()));
        assert_eq!(
            check(
                UartFunction::Syslink,
                PortCaps {
                    rx: false,
                    ..with_flow
                }
            ),
            Err(Incompatible::NeedsRx)
        );
    }

    #[test]
    fn a_port_without_flow_control_allows_what_it_did_before_syslink() {
        // The GEPRC's ports have no flow pin: `SERn_ALLOW` keeps its old
        // bits, plus the traffic receiver (bit 8).
        assert_eq!(allowed(FULL), 0b1_0111_0111);
        assert_eq!(allowed(PortCaps { flow: true, ..FULL }), 0b1_1111_0111);
    }

    #[test]
    fn names_and_codes_round_trip() {
        for f in UartFunction::ALL {
            assert_eq!(UartFunction::from_name(f.name()), Some(f));
            assert_eq!(UartFunction::from_code(f as i32), Some(f));
        }
        assert_eq!(UartFunction::from_name(""), Some(UartFunction::None));
        assert_eq!(UartFunction::from_name("frsky"), None);
    }
}
