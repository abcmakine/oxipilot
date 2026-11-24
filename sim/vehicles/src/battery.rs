// SPDX-License-Identifier: BSD-3-Clause
//! A simple LiPo pack: the voltage follows the charge drawn and sags with
//! the current through the pack's resistance.
//!
//! The model (an assumption, not a measured pack): the open-circuit cell
//! voltage is piecewise linear in the state of charge through
//! (0, 3.0 V), (0.1, 3.45 V), (0.5, 3.75 V), (0.9, 4.05 V), (1, 4.2 V);
//! the current is an idle draw plus a share per motor that grows with the
//! cube of its speed (power at the shaft); the terminal voltage is the
//! open-circuit voltage minus current times resistance.

/// Pack parameters.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct BatteryParams {
    /// Cells in series.
    pub cells: u8,
    /// Capacity, ampere-hours.
    pub capacity_ah: f32,
    /// State of charge at the start, `[0, 1]`.
    pub charge: f32,
    /// Whole-pack resistance, ohm.
    pub resistance_ohm: f32,
    /// Current with the motors stopped (electronics), A.
    pub idle_current_a: f32,
    /// Current of all motors at full speed together, A.
    pub full_current_a: f32,
}

impl BatteryParams {
    /// A charged 4S 5 Ah pack for the 2 kg reference quad: 100 A with all
    /// motors at full speed (about 26 A in a hover), 0.03 ohm (0.8 V of
    /// sag in a hover, 3 V at full throttle).
    #[must_use]
    pub const fn lipo_4s_5ah() -> Self {
        Self {
            cells: 4,
            capacity_ah: 5.0,
            charge: 1.0,
            resistance_ohm: 0.03,
            idle_current_a: 0.5,
            full_current_a: 100.0,
        }
    }
}

/// Open-circuit voltage of one cell at state of charge `soc`, V.
#[must_use]
pub fn cell_open_v(soc: f32) -> f32 {
    const PTS: [(f32, f32); 5] = [
        (0.0, 3.0),
        (0.1, 3.45),
        (0.5, 3.75),
        (0.9, 4.05),
        (1.0, 4.2),
    ];
    let s = if soc.is_finite() {
        soc.clamp(0.0, 1.0)
    } else {
        0.0
    };
    let mut v = PTS[0].1;
    for w in PTS.windows(2) {
        let ((s0, v0), (s1, v1)) = (w[0], w[1]);
        if s >= s0 {
            v = v0 + (v1 - v0) * ((s - s0) / (s1 - s0)).min(1.0);
        }
    }
    v
}

/// The pack.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct Battery {
    /// Parameters.
    pub params: BatteryParams,
    used_ah: f32,
    current_a: f32,
}

impl Battery {
    /// A pack at its starting charge.
    #[must_use]
    pub const fn new(params: BatteryParams) -> Self {
        Self {
            params,
            used_ah: 0.0,
            current_a: 0.0,
        }
    }

    /// Draws for `dt` seconds with the motors at normalised `speeds`.
    pub fn update(&mut self, speeds: &[f32], dt: f32) {
        let n = speeds.len().max(1);
        #[allow(clippy::cast_precision_loss, reason = "a few motors")]
        let per_motor = self.params.full_current_a / n as f32;
        let motors: f32 = speeds
            .iter()
            .map(|s| {
                let s = if s.is_finite() {
                    s.clamp(0.0, 1.0)
                } else {
                    0.0
                };
                per_motor * s * s * s
            })
            .sum();
        self.current_a = self.params.idle_current_a + motors;
        if dt > 0.0 {
            self.used_ah += self.current_a * dt / 3600.0;
        }
    }

    /// State of charge now, `[0, 1]`.
    #[must_use]
    pub fn charge(&self) -> f32 {
        if self.params.capacity_ah > 0.0 {
            (self.params.charge - self.used_ah / self.params.capacity_ah).clamp(0.0, 1.0)
        } else {
            0.0
        }
    }

    /// Sets the state of charge (tests): the charge drawn so far is
    /// forgotten.
    pub fn set_charge(&mut self, charge: f32) {
        self.params.charge = charge;
        self.used_ah = 0.0;
    }

    /// Current drawn in the last update, A.
    #[must_use]
    pub const fn current_a(&self) -> f32 {
        self.current_a
    }

    /// Terminal voltage, V (never below 0).
    #[must_use]
    pub fn voltage_v(&self) -> f32 {
        let open = f32::from(self.params.cells) * cell_open_v(self.charge());
        (open - self.current_a * self.params.resistance_ohm).max(0.0)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_charged_pack_at_rest_reads_4_2_v_a_cell() {
        let mut b = Battery::new(BatteryParams::lipo_4s_5ah());
        b.update(&[0.0; 4], 1e-3);
        assert!((b.voltage_v() - (16.8 - 0.5 * 0.03)).abs() < 1e-4);
    }

    #[test]
    fn the_voltage_falls_with_the_charge_drawn() {
        let mut b = Battery::new(BatteryParams::lipo_4s_5ah());
        let mut last = b.voltage_v();
        // A hover-like draw for 10 minutes, in 1 s steps.
        for _ in 0..600 {
            b.update(&[0.64; 4], 1.0);
            let v = b.voltage_v();
            assert!(v <= last + 1e-4, "{v} after {last}");
            last = v;
        }
        // About 26 A for 10 minutes: 4.4 Ah of 5.
        assert!((0.08..0.16).contains(&b.charge()), "{}", b.charge());
    }

    #[test]
    fn full_throttle_sags_the_pack() {
        let mut b = Battery::new(BatteryParams::lipo_4s_5ah());
        b.update(&[0.0; 4], 1e-3);
        let rest = b.voltage_v();
        b.update(&[1.0; 4], 1e-3);
        assert!((rest - b.voltage_v() - 100.0 * 0.03).abs() < 0.01);
    }

    #[test]
    fn the_cell_curve_is_monotonic_and_bounded() {
        let mut last = 0.0;
        for k in 0..=100 {
            #[allow(clippy::cast_precision_loss, reason = "test")]
            let v = cell_open_v(k as f32 / 100.0);
            assert!(v >= last);
            last = v;
        }
        assert_eq!(cell_open_v(-1.0), 3.0);
        assert_eq!(cell_open_v(2.0), 4.2);
        assert_eq!(cell_open_v(f32::NAN), 3.0);
    }
}
