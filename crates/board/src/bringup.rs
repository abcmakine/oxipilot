// SPDX-License-Identifier: BSD-3-Clause
//! What a board needs before its sensors are probed, and in which order
//! they are probed (ADR-0033 BC7f), from the board image alone.
//!
//! - [`plan`]: the sensor rails switched on in the board file's order,
//!   every chip select of the board driven high (deselected), and the
//!   settle times. The selects go high right after the last rail is on and
//!   before its settle wait: never before (a select driven high into an
//!   unpowered chip feeds it through its input protection), and never
//!   while the bus is probed (two chips selected at once on one bus both
//!   answer). A board without schema-S1 data has no rails and gets only
//!   the selects of its SPI sensors.
//! - [`order`]: the sensors of one family in image order (`imu0`,
//!   `imu1`, ...); the firmware takes the first that answers.
//! - [`baro_order`]: the barometers on another bus than the IMU's first.
//!   The IMU is read from the control interrupt; a barometer on the same
//!   SPI bus would be read between its transfers, so one elsewhere is
//!   preferred (the firmware holds the interrupt off around a same-bus
//!   transaction when it has no choice).
//! - [`spin_until`]: the bounded wait every polled bus flag uses, so a
//!   probe of a bus whose clock or chip is dead returns instead of
//!   hanging the start before the watchdog runs.
//!
//! No board name, no pin: everything comes from the image.

use crate::image::{
    BoardImage, BoardSetup, BusKind, MAX_BUSES, MAX_IDLE_CS, MAX_POWER, MAX_SENSORS, MAX_STORAGE,
    NONE,
};

/// One bring-up action.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Step {
    /// Drive a rail switch's pin to its on level.
    RailOn {
        /// Pin code.
        pin: u8,
        /// The on level is high.
        high: bool,
    },
    /// Drive a chip select high (no chip selected).
    Deselect {
        /// Pin code.
        pin: u8,
    },
    /// Wait for the rail switched before it.
    Settle {
        /// Milliseconds.
        ms: u16,
    },
}

/// Most steps a plan holds: two per rail, one per select.
pub const MAX_STEPS: usize = 2 * MAX_POWER + MAX_SENSORS + MAX_BUSES * MAX_IDLE_CS + MAX_STORAGE;

/// The bring-up actions in order (fixed capacity, `Copy`).
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct Plan {
    steps: [Option<Step>; MAX_STEPS],
}

impl Plan {
    /// The steps in the order to run them.
    pub fn steps(&self) -> impl Iterator<Item = Step> + '_ {
        self.steps.iter().flatten().copied()
    }

    fn push(&mut self, s: Step) {
        if let Some(slot) = self.steps.iter_mut().find(|x| x.is_none()) {
            *slot = Some(s);
        }
    }

    fn deselect(&mut self, pin: u8) {
        let known = self
            .steps
            .iter()
            .flatten()
            .any(|s| *s == Step::Deselect { pin });
        if pin != NONE && !known {
            self.push(Step::Deselect { pin });
        }
    }
}

/// Rails, selects and settle times for `img` with its S1 block `setup`
/// (see the module text for the order).
#[must_use]
pub fn plan(img: &BoardImage, setup: &BoardSetup) -> Plan {
    let mut p = Plan {
        steps: [None; MAX_STEPS],
    };
    let rails = setup.power.iter().flatten().count();
    let selects = |p: &mut Plan| {
        for s in img.sensors() {
            if img.bus_of(s).is_some_and(|b| b.kind == BusKind::Spi) {
                p.deselect(s.cs);
            }
        }
        for i in setup.idle_cs.iter().flatten() {
            for &pin in &i.pins {
                p.deselect(pin);
            }
        }
        for s in setup.storage.iter().flatten() {
            p.deselect(s.cs);
        }
    };
    if rails == 0 {
        selects(&mut p);
    }
    for (n, r) in setup.power.iter().flatten().enumerate() {
        p.push(Step::RailOn {
            pin: r.pin,
            high: !r.active_low,
        });
        if n + 1 == rails {
            selects(&mut p);
        }
        if r.settle_ms > 0 {
            p.push(Step::Settle { ms: r.settle_ms });
        }
    }
    p
}

/// Sensor indices in probe order, `NONE` after the last.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct Order {
    idx: [u8; MAX_SENSORS],
}

impl Order {
    /// Indices into [`BoardImage::sensors`] (the array, not the iterator).
    pub fn iter(&self) -> impl Iterator<Item = u8> + '_ {
        self.idx.iter().copied().take_while(|&i| i != NONE)
    }
}

fn collect(img: &BoardImage, keep: impl Fn(&crate::image::Sensor) -> bool) -> Order {
    let mut o = Order {
        idx: [NONE; MAX_SENSORS],
    };
    let mut n = 0;
    for (i, s) in img.sensors.iter().enumerate() {
        if let Some(s) = s
            && keep(s)
            && let (Some(slot), Ok(i)) = (o.idx.get_mut(n), u8::try_from(i))
        {
            *slot = i;
            n += 1;
        }
    }
    o
}

/// The sensors of `family` (`"imu"`, `"baro"`) in image order.
#[must_use]
pub fn order(img: &BoardImage, family: &str) -> Order {
    collect(img, |s| s.family.as_str() == family)
}

/// The barometers, those not on bus `imu_bus` (an index into
/// [`BoardImage::buses`]; `NONE`: no IMU) first, each group in image order.
#[must_use]
pub fn baro_order(img: &BoardImage, imu_bus: u8) -> Order {
    let other = collect(img, |s| s.family.as_str() == "baro" && s.bus != imu_bus);
    let same = collect(img, |s| s.family.as_str() == "baro" && s.bus == imu_bus);
    let mut o = other;
    let n = other.iter().count();
    for (slot, i) in o.idx.iter_mut().skip(n).zip(same.iter()) {
        *slot = i;
    }
    o
}

/// Polls `ready` until it returns `true`, at most `limit` times. `false`:
/// it never did (a stopped clock, a dead bus); the caller gives up the
/// transfer instead of waiting for ever.
#[inline(always)]
pub fn spin_until(limit: u32, mut ready: impl FnMut() -> bool) -> bool {
    for _ in 0..limit {
        if ready() {
            return true;
        }
    }
    false
}

#[cfg(all(test, feature = "std"))]
mod tests {
    use super::*;
    use crate::image::{PowerSwitch, pin_code};

    const MANIFEST: &str = include_str!("../../drivers/manifest.toml");

    fn image_of_board(uid: &str) -> std::vec::Vec<u8> {
        let root = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../..");
        let text = std::fs::read_to_string(root.join(std::format!("boards/{uid}.toml"))).unwrap();
        let b = crate::board::parse(&text).unwrap();
        let mcu = crate::mcu::load(&root.join(std::format!("mcu/{}.toml", b.board.mcu))).unwrap();
        let d = crate::drivers::DriverCatalog::parse(MANIFEST).unwrap();
        let r = crate::lint::lint(&b, &mcu, &d);
        crate::image::build(&b, &mcu, &r).unwrap()
    }

    fn code(p: &str) -> u8 {
        pin_code(crate::Pin::parse(p))
    }

    fn cube() -> (BoardImage, BoardSetup) {
        let img = image_of_board("cube-orange");
        (
            BoardImage::decode(&img).unwrap(),
            BoardSetup::decode(&img).unwrap(),
        )
    }

    #[test]
    fn the_cube_switches_its_rails_then_deselects_every_chip_then_waits() {
        let (b, s) = cube();
        let steps: std::vec::Vec<Step> = plan(&b, &s).steps().collect();
        let d = |p: &str| Step::Deselect { pin: code(p) };
        assert_eq!(
            steps,
            [
                Step::RailOn {
                    pin: code("PA8"),
                    high: false
                },
                Step::RailOn {
                    pin: code("PE3"),
                    high: true
                },
                // The sensors in image order (baro0, baro1, imu0..2),
                // then the idle selects (spi1, spi4), then the FRAM.
                d("PC14"),
                d("PD7"),
                d("PC13"),
                d("PE4"),
                d("PC2"),
                d("PC1"),
                d("PC15"),
                d("PD10"),
                Step::Settle { ms: 20 },
            ]
        );
    }

    #[test]
    fn no_select_goes_high_before_the_last_rail_is_on() {
        let (b, mut s) = cube();
        // A board whose first rail waits too.
        s.power[0] = Some(PowerSwitch {
            pin: code("PA8"),
            active_low: true,
            settle_ms: 5,
        });
        let steps: std::vec::Vec<Step> = plan(&b, &s).steps().collect();
        let last_rail = steps
            .iter()
            .rposition(|x| matches!(x, Step::RailOn { .. }))
            .unwrap();
        let first_select = steps
            .iter()
            .position(|x| matches!(x, Step::Deselect { .. }))
            .unwrap();
        assert!(first_select > last_rail, "{steps:?}");
        assert_eq!(steps[1], Step::Settle { ms: 5 });
        assert_eq!(steps.last(), Some(&Step::Settle { ms: 20 }));
    }

    #[test]
    fn a_board_without_rails_only_deselects_its_spi_sensors() {
        let img = image_of_board("geprc-f405-hd");
        let b = BoardImage::decode(&img).unwrap();
        let s = BoardSetup::decode(&img).unwrap();
        // Its only S1 record: the barometer's alternatives (ADR-0047 DM2).
        assert_eq!(
            BoardSetup {
                alternatives: BoardSetup::EMPTY.alternatives,
                ..s
            },
            BoardSetup::EMPTY
        );
        let steps: std::vec::Vec<Step> = plan(&b, &s).steps().collect();
        let spi_cs: std::vec::Vec<Step> = b
            .sensors()
            .filter(|x| b.bus_of(x).is_some_and(|bus| bus.kind == BusKind::Spi))
            .map(|x| Step::Deselect { pin: x.cs })
            .collect();
        assert!(!spi_cs.is_empty());
        assert_eq!(steps, spi_cs);
    }

    #[test]
    fn a_select_listed_twice_is_driven_once() {
        let (b, mut s) = cube();
        s.idle_cs[0].as_mut().unwrap().pins[1] = code("PC13");
        let n = plan(&b, &s)
            .steps()
            .filter(|x| *x == Step::Deselect { pin: code("PC13") })
            .count();
        assert_eq!(n, 1);
    }

    #[test]
    fn the_imus_are_probed_in_image_order() {
        let (b, _) = cube();
        let names: std::vec::Vec<&str> = order(&b, "imu")
            .iter()
            .map(|i| b.sensors[usize::from(i)].as_ref().unwrap().driver.as_str())
            .collect();
        assert_eq!(names, ["icm20602", "icm20948", "icm20649"]);
        assert_eq!(order(&b, "gnss").iter().count(), 0);
    }

    #[test]
    fn a_barometer_off_the_imus_bus_comes_first() {
        let (b, _) = cube();
        let imu_bus = b.sensors[usize::from(order(&b, "imu").iter().next().unwrap())]
            .unwrap()
            .bus;
        let buses: std::vec::Vec<u8> = baro_order(&b, imu_bus)
            .iter()
            .map(|i| b.sensors[usize::from(i)].unwrap().bus)
            .collect();
        // spi1 (index 2) before spi4 (index 4, the IMU's).
        assert_eq!(buses, [2, 4]);
        // Without an IMU: image order.
        let all: std::vec::Vec<u8> = baro_order(&b, NONE)
            .iter()
            .map(|i| b.sensors[usize::from(i)].unwrap().bus)
            .collect();
        assert_eq!(all, [4, 2]);
    }

    #[test]
    fn a_flag_that_never_comes_ends_the_wait_after_its_limit() {
        let mut polls = 0u32;
        assert!(!spin_until(1000, || {
            polls += 1;
            false
        }));
        assert_eq!(polls, 1000);
        let mut n = 0u32;
        assert!(spin_until(1000, || {
            n += 1;
            n == 3
        }));
        assert_eq!(n, 3);
        assert!(!spin_until(0, || true), "a zero limit polls nothing");
    }
}
