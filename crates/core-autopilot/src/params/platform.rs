// SPDX-License-Identifier: BSD-3-Clause
//! Parameters only the platform reads (ADR-0043): they sit in the core's
//! table until PM3 moves them into the platform's own table
//! (`crates/platform-params`). The core reads `FRAME_TYPE`, `OUTn_FUNC`
//! and `MOT_BIDIR` from here as well; those stay in the core's table.

oxi_params::group! {
    /// Video transmitter.
    pub struct VtxParams in "Video transmitter" {
        /// VTX power when armed, rounded down to a level the VTX has (PX4's VTX driver has VTX_POWER);
        /// 25 mW is the 5.8 GHz limit in TR/EU
        pub power_mw: i32 = 25 as "VTX_POWER", range 0..=1000, unit "mW";
        /// VTX at its lowest power while disarmed
        pub low_disarm: bool = true as "VTX_LOW_DISARM";
        /// VTX band: 0 leave the transmitter as it is, 1 A, 2 B, 3 E, 4 F (Fatshark), 5 R (Raceband)
        pub band: i32 = 0 as "VTX_BAND", range 0..=5;
        /// VTX channel in VTX_BAND, 1..8 (used when VTX_BAND is not 0)
        pub channel: i32 = 1 as "VTX_CHANNEL", range 1..=8;
        /// VTX protocol on the VTX port, from the next boot: 0 board default, 1 SmartAudio, 2 IRC Tramp
        pub proto: i32 = 0 as "VTX_PROTO", range 0..=2, flags [DISARMED_ONLY];
        /// VTX frequency set directly (custom band tables); 0: use VTX_BAND and VTX_CHANNEL
        pub freq_mhz: i32 = 0 as "VTX_FREQ", range 0..=6000, unit "MHz";
        /// VTX power level by number (1 = the transmitter's lowest); 0: choose by VTX_POWER
        pub level: i32 = 0 as "VTX_LEVEL", range 0..=8;
        /// VTX pit mode while disarmed where the transmitter supports it (SmartAudio 2.1, Tramp);
        /// otherwise VTX_LOW_DISARM applies
        pub pit: bool = false as "VTX_PIT";
    }
}

oxi_params::group! {
    /// Ports.
    pub struct PortParams in "Ports" {
        /// UART1 role from the next boot: -1 board default, 0 none, 1 telemetry (MAVLink 2), 2 RC
        /// receiver, 3 GPS, 4 VTX, 6 ADS-B traffic receiver (its reports go to the ground station;
        /// 5 is a board-file role and is refused)
        pub ser1_func: i32 = -1 as "SER1_FUNC", range -1..=6, flags [DISARMED_ONLY];
        /// UART2 role from the next boot: -1 board default, 0 none, 1 telemetry (MAVLink 2), 2 RC
        /// receiver, 3 GPS, 4 VTX, 6 ADS-B traffic receiver (its reports go to the ground station;
        /// 5 is a board-file role and is refused)
        pub ser2_func: i32 = -1 as "SER2_FUNC", range -1..=6, flags [DISARMED_ONLY];
        /// UART3 role from the next boot: -1 board default, 0 none, 1 telemetry (MAVLink 2), 2 RC
        /// receiver, 3 GPS, 4 VTX, 6 ADS-B traffic receiver (its reports go to the ground station;
        /// 5 is a board-file role and is refused)
        pub ser3_func: i32 = -1 as "SER3_FUNC", range -1..=6, flags [DISARMED_ONLY];
        /// UART4 role from the next boot: -1 board default, 0 none, 1 telemetry (MAVLink 2), 2 RC
        /// receiver, 3 GPS, 4 VTX, 6 ADS-B traffic receiver (its reports go to the ground station;
        /// 5 is a board-file role and is refused)
        pub ser4_func: i32 = -1 as "SER4_FUNC", range -1..=6, flags [DISARMED_ONLY];
        /// UART5 role from the next boot: -1 board default, 0 none, 1 telemetry (MAVLink 2), 2 RC
        /// receiver, 3 GPS, 4 VTX, 6 ADS-B traffic receiver (its reports go to the ground station;
        /// 5 is a board-file role and is refused)
        pub ser5_func: i32 = -1 as "SER5_FUNC", range -1..=6, flags [DISARMED_ONLY];
        /// UART6 role from the next boot: -1 board default, 0 none, 1 telemetry (MAVLink 2), 2 RC
        /// receiver, 3 GPS, 4 VTX, 6 ADS-B traffic receiver (its reports go to the ground station;
        /// 5 is a board-file role and is refused)
        pub ser6_func: i32 = -1 as "SER6_FUNC", range -1..=6, flags [DISARMED_ONLY];
        /// UART7 role from the next boot: -1 board default, 0 none, 1 telemetry (MAVLink 2), 2 RC
        /// receiver, 3 GPS, 4 VTX, 6 ADS-B traffic receiver (its reports go to the ground station;
        /// 5 is a board-file role and is refused)
        pub ser7_func: i32 = -1 as "SER7_FUNC", range -1..=6, flags [DISARMED_ONLY];
        /// UART8 role from the next boot: -1 board default, 0 none, 1 telemetry (MAVLink 2), 2 RC
        /// receiver, 3 GPS, 4 VTX, 6 ADS-B traffic receiver (its reports go to the ground station;
        /// 5 is a board-file role and is refused)
        pub ser8_func: i32 = -1 as "SER8_FUNC", range -1..=6, flags [DISARMED_ONLY];
        /// Receiver protocol on the RC port, from the next boot: 0 board default, 1 CRSF / ExpressLRS,
        /// 2 SBUS
        pub rc_proto: i32 = 0 as "RC_PROTO", range 0..=2, flags [DISARMED_ONLY];
    }
}

oxi_params::group! {
    /// Frame and outputs.
    pub struct OutputParams in "Frame and outputs" {
        /// Multirotor frame from the next boot: 0 quad X, 1 quad +, 2 hexa X, 3 hexa +, 4 octo X, 5
        /// octo +
        pub frame_type: i32 = 0 as "FRAME_TYPE", range 0..=5, flags [DISARMED_ONLY, MULTIROTOR];
        /// Output OUT1 function from the next boot: -1 board default, 0 none, 1..12 motor at that
        /// position of the frame (quad X: 1 front right, 2 rear left, 3 front left, 4 rear right)
        pub out1_func: i32 = -1 as "OUT1_FUNC", range -1..=12, flags [DISARMED_ONLY];
        /// Output OUT2 function from the next boot: -1 board default, 0 none, 1..12 motor at that
        /// position of the frame (quad X: 1 front right, 2 rear left, 3 front left, 4 rear right)
        pub out2_func: i32 = -1 as "OUT2_FUNC", range -1..=12, flags [DISARMED_ONLY];
        /// Output OUT3 function from the next boot: -1 board default, 0 none, 1..12 motor at that
        /// position of the frame (quad X: 1 front right, 2 rear left, 3 front left, 4 rear right)
        pub out3_func: i32 = -1 as "OUT3_FUNC", range -1..=12, flags [DISARMED_ONLY];
        /// Output OUT4 function from the next boot: -1 board default, 0 none, 1..12 motor at that
        /// position of the frame (quad X: 1 front right, 2 rear left, 3 front left, 4 rear right)
        pub out4_func: i32 = -1 as "OUT4_FUNC", range -1..=12, flags [DISARMED_ONLY];
        /// Output OUT5 function from the next boot: -1 board default, 0 none, 1..12 motor at that
        /// position of the frame (quad X: 1 front right, 2 rear left, 3 front left, 4 rear right)
        pub out5_func: i32 = -1 as "OUT5_FUNC", range -1..=12, flags [DISARMED_ONLY];
        /// Output OUT6 function from the next boot: -1 board default, 0 none, 1..12 motor at that
        /// position of the frame (quad X: 1 front right, 2 rear left, 3 front left, 4 rear right)
        pub out6_func: i32 = -1 as "OUT6_FUNC", range -1..=12, flags [DISARMED_ONLY];
        /// Output OUT7 function from the next boot: -1 board default, 0 none, 1..12 motor at that
        /// position of the frame (quad X: 1 front right, 2 rear left, 3 front left, 4 rear right)
        pub out7_func: i32 = -1 as "OUT7_FUNC", range -1..=12, flags [DISARMED_ONLY];
        /// Output OUT8 function from the next boot: -1 board default, 0 none, 1..12 motor at that
        /// position of the frame (quad X: 1 front right, 2 rear left, 3 front left, 4 rear right)
        pub out8_func: i32 = -1 as "OUT8_FUNC", range -1..=12, flags [DISARMED_ONLY];
        /// Output OUT9 function from the next boot: -1 board default, 0 none, 1..12 motor at that
        /// position of the frame (quad X: 1 front right, 2 rear left, 3 front left, 4 rear right)
        pub out9_func: i32 = -1 as "OUT9_FUNC", range -1..=12, flags [DISARMED_ONLY];
        /// Output OUT10 function from the next boot: -1 board default, 0 none, 1..12 motor at that
        /// position of the frame (quad X: 1 front right, 2 rear left, 3 front left, 4 rear right)
        pub out10_func: i32 = -1 as "OUT10_FUNC", range -1..=12, flags [DISARMED_ONLY];
        /// Output OUT11 function from the next boot: -1 board default, 0 none, 1..12 motor at that
        /// position of the frame (quad X: 1 front right, 2 rear left, 3 front left, 4 rear right)
        pub out11_func: i32 = -1 as "OUT11_FUNC", range -1..=12, flags [DISARMED_ONLY];
        /// Output OUT12 function from the next boot: -1 board default, 0 none, 1..12 motor at that
        /// position of the frame (quad X: 1 front right, 2 rear left, 3 front left, 4 rear right)
        pub out12_func: i32 = -1 as "OUT12_FUNC", range -1..=12, flags [DISARMED_ONLY];
        /// Output OUT13 function from the next boot: -1 board default, 0 none, 1..12 motor at that
        /// position of the frame (quad X: 1 front right, 2 rear left, 3 front left, 4 rear right)
        pub out13_func: i32 = -1 as "OUT13_FUNC", range -1..=12, flags [DISARMED_ONLY];
        /// Output OUT14 function from the next boot: -1 board default, 0 none, 1..12 motor at that
        /// position of the frame (quad X: 1 front right, 2 rear left, 3 front left, 4 rear right)
        pub out14_func: i32 = -1 as "OUT14_FUNC", range -1..=12, flags [DISARMED_ONLY];
        /// Output OUT15 function from the next boot: -1 board default, 0 none, 1..12 motor at that
        /// position of the frame (quad X: 1 front right, 2 rear left, 3 front left, 4 rear right)
        pub out15_func: i32 = -1 as "OUT15_FUNC", range -1..=12, flags [DISARMED_ONLY];
        /// Output OUT16 function from the next boot: -1 board default, 0 none, 1..12 motor at that
        /// position of the frame (quad X: 1 front right, 2 rear left, 3 front left, 4 rear right)
        pub out16_func: i32 = -1 as "OUT16_FUNC", range -1..=12, flags [DISARMED_ONLY];
        /// Timer group 1 protocol from the next boot (ADR-0048; PX4 PWM_MAIN_TIM0): 0 the board file's,
        /// -5 DShot150, -4 DShot300, -3 DShot600, -1 OneShot125, 50..490 PWM at that rate (Hz). Groups
        /// are the output timers in order of their first output; a value the group cannot run keeps
        /// the board's protocol and is named in a status text
        pub out_tim1: i32 = 0 as "OUT_TIM1", range -5..=490, flags [DISARMED_ONLY];
        /// Timer group 2 protocol from the next boot, values as OUT_TIM1
        pub out_tim2: i32 = 0 as "OUT_TIM2", range -5..=490, flags [DISARMED_ONLY];
        /// Timer group 3 protocol from the next boot, values as OUT_TIM1
        pub out_tim3: i32 = 0 as "OUT_TIM3", range -5..=490, flags [DISARMED_ONLY];
        /// Timer group 4 protocol from the next boot, values as OUT_TIM1
        pub out_tim4: i32 = 0 as "OUT_TIM4", range -5..=490, flags [DISARMED_ONLY];
        /// Timer group 5 protocol from the next boot, values as OUT_TIM1
        pub out_tim5: i32 = 0 as "OUT_TIM5", range -5..=490, flags [DISARMED_ONLY];
        /// Timer group 6 protocol from the next boot, values as OUT_TIM1
        pub out_tim6: i32 = 0 as "OUT_TIM6", range -5..=490, flags [DISARMED_ONLY];
        /// Timer group 7 protocol from the next boot, values as OUT_TIM1
        pub out_tim7: i32 = 0 as "OUT_TIM7", range -5..=490, flags [DISARMED_ONLY];
        /// Timer group 8 protocol from the next boot, values as OUT_TIM1
        pub out_tim8: i32 = 0 as "OUT_TIM8", range -5..=490, flags [DISARMED_ONLY];
        /// Motor spin reversed, a bit per output (bit 0 = OUT1 .. bit 15 = OUT16); sent to the ESCs as
        /// DShot commands while disarmed
        pub mot_rev: i32 = 0 as "MOT_REV", range 0..=65535, flags [DISARMED_ONLY];
        /// Bidirectional DShot from the next boot (ADR-0025): 0 (default) normal DShot; 1 inverted
        /// frames, and the ESCs answer each frame with their motor speed (Bluejay, BLHeli_32, AM32). An
        /// ESC without it does not spin on inverted frames, so with 1 arming is refused until every ESC
        /// has answered; a board that cannot read the replies says so at boot and keeps normal DShot
        pub mot_bidir: i32 = 0 as "MOT_BIDIR", range 0..=1, flags [DISARMED_ONLY];
        /// Magnet poles of the motors (count the magnets on the bell; 14 on most 5-inch motors), to
        /// turn the ESCs' electrical rpm into motor rpm for display; does not affect flight
        pub mot_poles: i32 = 14 as "MOT_POLES", range 2..=48;
    }
}

oxi_params::group! {
    /// System.
    pub struct SystemParams in "System" {
        /// Bench profile from the next boot: no Remote ID, motors capped at 50 %, arm timed to 60 s,
        /// arming allowed on USB power
        pub bench_profile: bool = false as "BENCH_PROFILE", flags [DISARMED_ONLY];
        /// Whether arming needs a confirmed Remote ID broadcast, from the next boot. true (default):
        /// arming is refused without one. false: arming does not look at Remote ID, and nothing else
        /// changes (geofence, checks and failsafes as in normal flight, no motor cap, no time limit);
        /// the vehicle says so every other second and the log header records it. Turning it off is the
        /// operator's declaration that the flight needs no Remote ID. BENCH_PROFILE, when on, decides
        /// instead
        pub rid_required: bool = true as "RID_REQUIRED", flags [DISARMED_ONLY];
        /// Flight log from the next boot: 0 off, 1 normal (IMU 250 Hz, state 25 Hz, every other input;
        /// PX4's default profile), 2 replay (every input of every step, for exact replay; PX4
        /// SDLOG_PROFILE replay)
        pub log_mode: i32 = 1 as "LOG_MODE", range 0..=2, flags [DISARMED_ONLY];
        /// Where the flight log goes from the next boot (ADR-0028), among the destinations the board
        /// file declares: 0 (default) the board's own default, 1 the board's SPI log flash, 2 a live
        /// stream over the USB cable (MAVLink LOGGING_DATA; logget --stream saves it), 3 a region of
        /// the MCU's flash (reserved, no firmware writes it yet). A destination the board does not
        /// offer is refused at boot with a warning and the board's default is used; a LOG_MODE above
        /// the destination's limit is lowered to it, also with a warning
        pub log_dest: i32 = 0 as "LOG_DEST", range 0..=3, flags [DISARMED_ONLY];
    }
}

oxi_params::group! {
    /// Sensors (platform).
    pub struct SensorParams in "Sensors (platform)" {
        /// Compass mounting: -1 the compass is fixed to the board (the board file's rotation, then
        /// the board's mounting BRD_ROT and BRD_*_OFF, as the IMU); else the module's own mounting in
        /// the vehicle, applied alone: 0 cw0, 1 cw90, 2 cw180, 3 cw270, 4 cw0_flip, 5 cw90_flip, 6
        /// cw180_flip, 7 cw270_flip, the names meaning what Betaflight's align_mag does (PX4
        /// CAL_MAG0_ROT for the same job, with its own table). A compass in a GNSS module needs the
        /// module's own mounting. Read by the platform; takes effect at once while disarmed
        pub mag_rot: i32 = -1 as "MAG_ROT", range -1..=7, flags [DISARMED_ONLY];
        /// Battery voltage divider: pack volts per volt at the ADC pin (PX4 BAT1_V_DIV). Read by the
        /// board; check against a multimeter
        pub bat_v_scale: f32 = 11.0 as "BAT_V_SCALE", range 1.0..=100.0, flags [DISARMED_ONLY];
        /// Board mounting in the vehicle from the next boot (ADR-0045; PX4 SENS_BOARD_ROT): 0 cw0, 1
        /// cw90, 2 cw180, 3 cw270, 4 cw0_flip, 5 cw90_flip, 6 cw180_flip (upside down, arrow forward),
        /// 7 cw270_flip, turned in the vehicle's frame. 0 for a board mounted as its maker intends;
        /// after a change, repeat the accelerometer and compass calibrations
        pub brd_rot: i32 = 0 as "BRD_ROT", range 0..=7, flags [DISARMED_ONLY];
        /// Board roll in the vehicle after BRD_ROT, from the next boot (ADR-0045; PX4
        /// SENS_BOARD_X_OFF); set by the ground station's alignment tool or by hand
        pub brd_roll_deg: f32 = 0.0 as "BRD_ROLL_OFF", range -180.0..=180.0, unit "deg", flags [DISARMED_ONLY];
        /// Board pitch in the vehicle after BRD_ROT, from the next boot (ADR-0045; PX4
        /// SENS_BOARD_Y_OFF); set by the ground station's alignment tool or by hand
        pub brd_pitch_deg: f32 = 0.0 as "BRD_PITCH_OFF", range -180.0..=180.0, unit "deg", flags [DISARMED_ONLY];
        /// Board yaw in the vehicle after BRD_ROT, from the next boot (ADR-0045; PX4
        /// SENS_BOARD_Z_OFF); set by the ground station's two-pose alignment or by hand
        pub brd_yaw_deg: f32 = 0.0 as "BRD_YAW_OFF", range -180.0..=180.0, unit "deg", flags [DISARMED_ONLY];
    }
}

impl PortParams {
    /// `SERn_FUNC` of UART `n` (1-based); `None` for a UART past the eighth.
    #[must_use]
    pub const fn ser_func(&self, n: usize) -> Option<i32> {
        match n {
            1 => Some(self.ser1_func),
            2 => Some(self.ser2_func),
            3 => Some(self.ser3_func),
            4 => Some(self.ser4_func),
            5 => Some(self.ser5_func),
            6 => Some(self.ser6_func),
            7 => Some(self.ser7_func),
            8 => Some(self.ser8_func),
            _ => None,
        }
    }
}

impl OutputParams {
    /// `OUT1_FUNC` .. `OUT16_FUNC` in output order.
    #[must_use]
    pub const fn out_func(&self) -> [i32; super::OUTPUTS] {
        [
            self.out1_func,
            self.out2_func,
            self.out3_func,
            self.out4_func,
            self.out5_func,
            self.out6_func,
            self.out7_func,
            self.out8_func,
            self.out9_func,
            self.out10_func,
            self.out11_func,
            self.out12_func,
            self.out13_func,
            self.out14_func,
            self.out15_func,
            self.out16_func,
        ]
    }
    /// `OUT_TIM1` .. `OUT_TIM8`, timer group order.
    #[must_use]
    pub const fn out_tim(&self) -> [i32; 8] {
        [
            self.out_tim1,
            self.out_tim2,
            self.out_tim3,
            self.out_tim4,
            self.out_tim5,
            self.out_tim6,
            self.out_tim7,
            self.out_tim8,
        ]
    }
}
