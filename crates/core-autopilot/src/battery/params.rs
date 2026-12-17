// SPDX-License-Identifier: BSD-3-Clause
//! The battery monitor's parameters (ADR-0043), a group of the core's table
//! ([`crate::params::Params`]).

oxi_params::group! {
    /// Battery.
    pub struct BatteryParams in "Battery" {
        /// Battery cells in series (PX4 BAT1_N_CELLS; PX4's 0 means unknown). 0 counts them from the
        /// voltage once it has stood still for 0.5 s (one more than the voltage over BAT_DET_V; raised
        /// later if the voltage is more than the counted cells can hold, never lowered; 7, 9, 11 taken
        /// for 8, 10, 12): a pack plugged in under about 3.2 V a cell is counted one short, set the
        /// count then
        pub cells: i32 = 0 as "BAT_CELLS", range 0..=12, flags [DISARMED_ONLY];
        /// Battery warning voltage per cell (PX4 sets its BAT_LOW_THR as a state of charge instead):
        /// arming is refused under it, and in flight the filtered voltage held under it for 2 s raises
        /// one warning
        pub warn_cell_v: f32 = 3.5 as "BAT_WARN_V", range 2.8..=4.2, unit "V";
        /// Battery critical voltage per cell (PX4 BAT_CRIT_THR, as a state of charge): the filtered
        /// voltage held under it for 2 s raises one critical event, and in the air BAT_CRIT_ACT acts.
        /// Taken as at most BAT_WARN_V
        pub crit_cell_v: f32 = 3.3 as "BAT_CRIT_V", range 2.5..=4.2, unit "V";
        /// What the critical battery level does in the air (PX4 COM_LOW_BAT_ACT): 0 warn only, 1 Land
        /// where it is (default), 2 Return home (Land when Return is not possible). A landing already
        /// under way is kept; the pilot can take over with a mode change
        pub crit_act: i32 = 1 as "BAT_CRIT_ACT", range 0..=2;
        /// Highest voltage of a charged cell for the automatic cell count with BAT_CELLS 0: the count
        /// is one more than the pack voltage over it, taken once the voltage has stood still. Raise it
        /// for high-voltage cells (4.35 V)
        pub detect_cell_v: f32 = 4.25 as "BAT_DET_V", range 3.6..=4.5, unit "V", flags [DISARMED_ONLY];
        /// Battery emergency voltage per cell (PX4 BAT_EMERGEN_THR, as a state of charge): the
        /// filtered voltage held under it for 2 s raises the emergency level once per pack; in the air
        /// it lands where it is, replacing Return (BAT_CRIT_ACT 0 only warns), and arming is refused on
        /// that pack. Taken as at most BAT_CRIT_V
        pub emerg_cell_v: f32 = 3.2 as "BAT_EMERG_V", range 2.5..=4.2, unit "V";
    }
}
