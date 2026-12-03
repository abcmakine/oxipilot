// SPDX-License-Identifier: BSD-3-Clause
//! The observation vector's signal table (ADR-0054 section 4): the one
//! declaration of what each index of `NnSnapshot::x` holds.
//!
//! **Append only.** A line is never moved, renamed or reused; a signal that
//! goes away keeps its line and is filled with `NaN`. A new line names the
//! schema it was added in, one above the newest before it, so the schema
//! number ([`NN_SCHEMA`]) follows from the table as a parameter follows
//! from its `group!` line (ADR-0043). The guide's index table
//! (`docs/book/src/guides/add-neural-network.md`) is checked against this
//! one by a test.
//!
//! Each line: the schema it came in, its name (also the index constant),
//! its unit, and its validity group: one bit of `NnSnapshot::flags` per
//! group says whether the group's values are known this step.

/// A signal's validity group: one bit of `NnSnapshot::flags` each
/// (`snapshot_flags::GROUP_VALID_SHIFT` + the number). Groups are only
/// appended, like signals.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[repr(u8)]
pub enum Group {
    /// The estimated attitude.
    Attitude = 0,
    /// The body rates (the estimator's gyro).
    Rates = 1,
    /// The rate loop's target and its error (armed, a rate loop ran).
    RateSetpoint = 2,
    /// The attitude loop's target (an attitude loop ran).
    AttitudeSetpoint = 3,
    /// The IMU's specific force, body frame.
    Acceleration = 4,
    /// The horizontal position error (position control with a position).
    PositionError = 5,
    /// The collective and torque commands (armed).
    Commands = 6,
    /// The motor commands.
    Motors = 7,
    /// The battery voltage (a battery sample arrived).
    BatteryVoltage = 8,
    /// The battery current (the battery reports one).
    BatteryCurrent = 9,
    /// The hover-thrust estimate.
    Hover = 10,
}

impl Group {
    /// The group's bit in `NnSnapshot::flags`.
    #[must_use]
    pub const fn bit(self) -> u32 {
        1 << (core_types::nn::snapshot_flags::GROUP_VALID_SHIFT + self as u32)
    }
}

/// One line of the table.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct Signal {
    /// The schema the line was added in.
    pub schema: u16,
    /// The name, as in the guide.
    pub name: &'static str,
    /// The unit of the raw value.
    pub unit: &'static str,
    /// Its validity group.
    pub group: Group,
}

macro_rules! signals {
    ($( $schema:literal $name:ident $unit:literal $group:ident; )*) => {
        #[allow(non_camel_case_types, clippy::upper_case_acronyms, dead_code)]
        #[repr(usize)]
        enum Index { $( $name, )* Len }
        $(
            #[doc = concat!("Index of `", stringify!($name), "` (", $unit, ").")]
            pub const $name: usize = Index::$name as usize;
        )*
        /// Signals in the table: `NnSnapshot::len`.
        pub const NN_OBS_LEN: usize = Index::Len as usize;
        /// The table, in index order.
        pub const SIGNALS: [Signal; NN_OBS_LEN] = [
            $( Signal { schema: $schema, name: stringify!($name), unit: $unit, group: Group::$group }, )*
        ];
    };
}

signals! {
    1 ATT_QW "1" Attitude;
    1 ATT_QX "1" Attitude;
    1 ATT_QY "1" Attitude;
    1 ATT_QZ "1" Attitude;
    1 RATE_X "rad/s" Rates;
    1 RATE_Y "rad/s" Rates;
    1 RATE_Z "rad/s" Rates;
    1 RATE_SP_X "rad/s" RateSetpoint;
    1 RATE_SP_Y "rad/s" RateSetpoint;
    1 RATE_SP_Z "rad/s" RateSetpoint;
    1 RATE_ERR_X "rad/s" RateSetpoint;
    1 RATE_ERR_Y "rad/s" RateSetpoint;
    1 RATE_ERR_Z "rad/s" RateSetpoint;
    1 ATT_SP_QW "1" AttitudeSetpoint;
    1 ATT_SP_QX "1" AttitudeSetpoint;
    1 ATT_SP_QY "1" AttitudeSetpoint;
    1 ATT_SP_QZ "1" AttitudeSetpoint;
    1 ACC_X "m/s2" Acceleration;
    1 ACC_Y "m/s2" Acceleration;
    1 ACC_Z "m/s2" Acceleration;
    1 POS_ERR_N "m" PositionError;
    1 POS_ERR_E "m" PositionError;
    1 COLLECTIVE "1" Commands;
    1 TORQUE_X "1" Commands;
    1 TORQUE_Y "1" Commands;
    1 TORQUE_Z "1" Commands;
    1 MOTOR_0 "1" Motors;
    1 MOTOR_1 "1" Motors;
    1 MOTOR_2 "1" Motors;
    1 MOTOR_3 "1" Motors;
    1 MOTOR_4 "1" Motors;
    1 MOTOR_5 "1" Motors;
    1 MOTOR_6 "1" Motors;
    1 MOTOR_7 "1" Motors;
    1 BAT_V "V" BatteryVoltage;
    1 BAT_A "A" BatteryCurrent;
    1 HOVER_THRUST "1" Hover;
}

/// The schema of the table: the newest line's.
pub const NN_SCHEMA: u16 = {
    let mut s = 0;
    let mut i = 0;
    while i < NN_OBS_LEN {
        // Append only: a line never names an older schema than the one
        // before it (checked when the crate compiles).
        assert!(
            SIGNALS[i].schema >= s,
            "a signal line was inserted, not appended"
        );
        s = SIGNALS[i].schema;
        i += 1;
    }
    s
};

const _: () = assert!(NN_OBS_LEN <= core_types::nn::NN_OBS_MAX);
const _: () = assert!(NN_OBS_LEN <= u8::MAX as usize);
const _: () = assert!(
    Group::Hover as u32 + core_types::nn::snapshot_flags::GROUP_VALID_SHIFT
        < core_types::nn::snapshot_flags::MODE_SHIFT
);

#[cfg(test)]
mod tests {
    extern crate std;
    use super::*;
    use std::vec::Vec;

    #[test]
    fn the_schema_is_the_newest_line_and_the_table_fits_the_vector() {
        assert_eq!(NN_SCHEMA, 1);
        assert_eq!(SIGNALS[ATT_QW].name, "ATT_QW");
        assert_eq!(SIGNALS[HOVER_THRUST].name, "HOVER_THRUST");
    }

    #[test]
    fn names_are_unique() {
        for (i, a) in SIGNALS.iter().enumerate() {
            for b in &SIGNALS[i + 1..] {
                assert_ne!(a.name, b.name);
            }
        }
    }

    /// The guide's index table is this table: every row `| index | NAME |
    /// unit | schema |` in order, and no other.
    #[test]
    fn the_guide_lists_the_table() {
        let guide = include_str!("../../../../docs/book/src/guides/add-neural-network.md");
        let rows: Vec<(usize, &str, &str, u16)> = guide
            .lines()
            .filter_map(|l| {
                let c: Vec<&str> = l.split('|').map(str::trim).collect();
                if c.len() != 7 {
                    return None;
                }
                let i = c[1].parse().ok()?;
                let name = c[2].trim_matches('`');
                let s = c[5].parse().ok()?;
                Some((i, name, c[3], s))
            })
            .collect();
        let want: Vec<(usize, &str, &str, u16)> = SIGNALS
            .iter()
            .enumerate()
            .map(|(i, s)| (i, s.name, s.unit, s.schema))
            .collect();
        assert_eq!(rows, want, "update the guide's observation table");
    }
}
