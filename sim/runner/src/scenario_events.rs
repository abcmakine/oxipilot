// SPDX-License-Identifier: BSD-3-Clause
//! `[[events]]`: faults, commands and the other things a scenario does to
//! a run, their validation and how they are applied.

use core_types::Command;
use serde::Deserialize;
use sim_sensors::GeoOrigin;

use crate::Sim;

use super::*;

/// `[[events]]` entry.
#[derive(Clone, Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct FaultEvent {
    /// Time of application, s. Applied before the first step at or after
    /// this time.
    pub t_s: f32,
    /// Event kind.
    pub kind: EventKind,
    /// Target sensor (sensor events only).
    #[serde(default)]
    pub target: Option<Target>,
    /// Fault mode (required for `sensor_fault`).
    #[serde(default)]
    pub mode: Option<FaultMode>,
    /// Probability that a sample is lost, `[0, 1]` (`dropout` only).
    #[serde(default)]
    pub prob: Option<f32>,
    /// The step in the reported GNSS position, north and east, m (`offset`
    /// only).
    #[serde(default)]
    pub offset_m: Option<[f32; 2]>,
    /// The offset's walk after its step, north and east, m/s (`offset` of
    /// `gnss0` only, optional).
    #[serde(default)]
    pub rate_mps: Option<[f32; 2]>,
    /// The turn of the field the compass sees, degrees (`offset` of `mag0`
    /// only).
    #[serde(default)]
    pub heading_deg: Option<f32>,
    /// The command (`command` only).
    #[serde(default)]
    pub command: Option<CommandName>,
    /// Height, m: the take-off's (`command = "takeoff"`), a change of
    /// altitude's (`change_altitude`), a reposition's (optional), above
    /// home.
    #[serde(default)]
    pub alt_m: Option<f32>,
    /// A reposition's point north of the simulation origin, m.
    #[serde(default)]
    pub north_m: Option<f32>,
    /// A reposition's point east of the simulation origin, m.
    #[serde(default)]
    pub east_m: Option<f32>,
    /// A reposition's ground speed, m/s (optional).
    #[serde(default)]
    pub ground_speed_mps: Option<f32>,
    /// Thrust hop ceiling, level motor command (`command = "thrust_hop"`).
    #[serde(default)]
    pub ceiling: Option<f32>,
    /// Thrust hop ramp time, s (`command = "thrust_hop"`).
    #[serde(default)]
    pub ramp_s: Option<f32>,
    /// Thrust hop hold time, s (`command = "thrust_hop"`).
    #[serde(default)]
    pub hold_s: Option<f32>,
    /// Plant motor index, 0-based (`motor_fault` only).
    #[serde(default)]
    pub motor: Option<usize>,
    /// Share of its thrust the motor still gives, `[0, 1]` (`motor_fault`).
    #[serde(default)]
    pub scale: Option<f32>,
    /// The mode to select (`command = "set_mode"` only).
    #[serde(default)]
    pub flight_mode: Option<ModeName>,
    /// Stick positions, µs, AETR `[roll, pitch, throttle, yaw]` (`rc` only).
    #[serde(default)]
    pub sticks: Option<[u16; 4]>,
    /// Throw speed along the nose, m/s (`launch` only).
    #[serde(default)]
    pub speed_mps: Option<f32>,
    /// The mission's items, in order (`mission` only).
    #[serde(default)]
    pub items: Option<Vec<MissionEntry>>,
    /// The fence plan's zones, in order (`fence` only).
    #[serde(default)]
    pub zones: Option<Vec<FenceEntry>>,
    /// The parameter's name (`param` only; `scenario_inputs.rs`).
    #[serde(default)]
    pub param: Option<String>,
    /// The value it is set to, taken as the parameter's type (`param`).
    #[serde(default)]
    pub value: Option<f32>,
    /// What the Remote ID transmitter reports (`remote_id` only).
    #[serde(default)]
    pub healthy: Option<bool>,
    /// How far ahead the next step is stamped, s (`clock_jump` only).
    #[serde(default)]
    pub jump_s: Option<f32>,
}

/// A ground-station command a scenario can send.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum CommandName {
    /// `Command::Arm`.
    Arm,
    /// `Command::Disarm`.
    Disarm,
    /// `Command::Takeoff` (needs `alt_m`).
    Takeoff,
    /// `Command::Land`.
    Land,
    /// `Command::ThrustHop` (needs `ceiling`, `ramp_s`, `hold_s`).
    ThrustHop,
    /// `Command::SetMode` (needs `flight_mode`).
    SetMode,
    /// `Command::ReturnToLaunch`.
    Return,
    /// `Command::MissionStart` from the first item.
    MissionStart,
    /// `Command::Reposition` ("go here", ADR-0057 NP4): needs `north_m`
    /// and `east_m` (of the simulation origin); `alt_m` (above home) and
    /// `ground_speed_mps` optional.
    Reposition,
    /// `Command::ChangeAltitude` (needs `alt_m`, above home).
    ChangeAltitude,
    /// `Command::ChangeSpeed` (needs `ground_speed_mps`; not positive: no
    /// change).
    ChangeSpeed,
}

/// Event kind.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum EventKind {
    /// Apply a fault to the sensor.
    SensorFault,
    /// Return the sensor to a healthy state (on, lossless, uncorrupted).
    SensorRestore,
    /// Send a ground-station command (`command`, `alt_m`).
    Command,
    /// The ground station's heartbeat starts (1 Hz, the first at once).
    GcsLinkUp,
    /// The ground station's heartbeat stops (the link is gone).
    GcsLinkDown,
    /// A motor of the simulated vehicle loses thrust (`motor`, `scale`):
    /// the plant's own thrust scale, nothing the core is told.
    MotorFault,
    /// The RC transmitter sends `sticks` from now on (50 Hz).
    Rc,
    /// The RC transmitter goes silent (the link is lost).
    RcOff,
    /// A held plane is thrown at `speed_mps` along its nose.
    Launch,
    /// The ground station uploads `items` as the mission.
    Mission,
    /// The ground station uploads `zones` as the fence plan.
    Fence,
    /// The ground station sets the parameter `param` to `value`.
    Param,
    /// The Remote ID transmitter reports `healthy` every step from now.
    RemoteId,
    /// The Remote ID transmitter goes silent.
    RemoteIdOff,
    /// The next step is stamped `jump_s` ahead, the ones after it on time
    /// again (a clock that jumped forward once).
    ClockJump,
}

/// Target sensor. For now there is one instance of each kind.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Target {
    /// IMU.
    Imu0,
    /// Barometer.
    Baro0,
    /// GNSS.
    Gnss0,
    /// Magnetometer.
    Mag0,
}

impl Target {
    pub(super) const fn index(self) -> usize {
        match self {
            Self::Imu0 => 0,
            Self::Baro0 => 1,
            Self::Gnss0 => 2,
            Self::Mag0 => 3,
        }
    }

    pub(super) const fn name(self) -> &'static str {
        match self {
            Self::Imu0 => "imu0",
            Self::Baro0 => "baro0",
            Self::Gnss0 => "gnss0",
            Self::Mag0 => "mag0",
        }
    }
}

/// Fault mode.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum FaultMode {
    /// The sensor produces no measurements.
    Off,
    /// Each sample is lost with probability `prob`.
    Dropout,
    /// Samples go to the core as NaN (`imu0` only).
    Corrupt,
    /// `gnss0`: the reported position jumps by `offset_m`; `mag0`: the
    /// field turns by `heading_deg`. A restore takes it back.
    Offset,
}

impl FaultEvent {
    pub(super) fn validate(&self, duration_s: f32) -> Result<(), String> {
        // The last step is one period before `duration_s`: an event at the
        // end would never be applied (DL256).
        if !(finite_in(self.t_s, 0.0, duration_s) && self.t_s < duration_s) {
            return Err(format!(
                "t_s must be in [0, {duration_s}) (an event at the end of the run is never applied): {}",
                self.t_s
            ));
        }
        inputs::validate(self)?;
        let sensor = matches!(self.kind, EventKind::SensorFault | EventKind::SensorRestore);
        if sensor != self.target.is_some() {
            return Err(if sensor {
                "a sensor event requires target".into()
            } else {
                "target is only used with sensor events".into()
            });
        }
        if (self.kind == EventKind::Command) != self.command.is_some() {
            return Err("command goes with kind = \"command\" (and it requires one)".into());
        }
        let height_needed = matches!(
            self.command,
            Some(CommandName::Takeoff | CommandName::ChangeAltitude)
        );
        let reposition = self.command == Some(CommandName::Reposition);
        if (self.alt_m.is_some() && !(height_needed || reposition))
            || (height_needed && self.alt_m.is_none())
        {
            return Err(
                "alt_m goes with command = \"takeoff\" or \"change_altitude\" (which \
                 require one) or \"reposition\""
                    .into(),
            );
        }
        if self.north_m.is_some() != reposition || self.east_m.is_some() != reposition {
            return Err(
                "north_m and east_m go with command = \"reposition\" (and it requires both)".into(),
            );
        }
        let speed = self.command == Some(CommandName::ChangeSpeed);
        if (self.ground_speed_mps.is_some() && !(reposition || speed))
            || (speed && self.ground_speed_mps.is_none())
        {
            return Err(
                "ground_speed_mps goes with command = \"reposition\" or \"change_speed\" \
                 (which requires one)"
                    .into(),
            );
        }
        if speed
            && !self
                .ground_speed_mps
                .is_some_and(|v| finite_in(v, -1.0, 100.0))
        {
            return Err("change_speed: ground_speed_mps finite, -1..=100".into());
        }
        if reposition
            && ![self.north_m, self.east_m, self.alt_m, self.ground_speed_mps]
                .into_iter()
                .flatten()
                .all(|v| finite_in(v, -10_000.0, 10_000.0))
        {
            return Err("reposition: north_m, east_m, alt_m, ground_speed_mps finite".into());
        }
        let hop = self.command == Some(CommandName::ThrustHop);
        for (name, v) in [
            ("ceiling", self.ceiling),
            ("ramp_s", self.ramp_s),
            ("hold_s", self.hold_s),
        ] {
            if v.is_some() != hop {
                return Err(format!(
                    "{name} goes with command = \"thrust_hop\" (and it requires one)"
                ));
            }
        }
        let fault = self.kind == EventKind::MotorFault;
        if self.motor.is_some() != fault || self.scale.is_some() != fault {
            return Err(
                "motor and scale go with kind = \"motor_fault\" (and it requires both)".into(),
            );
        }
        if fault
            && !(self.motor.is_some_and(|m| m < sim_vehicles::MAX_MOTORS)
                && self.scale.is_some_and(|x| finite_in(x, 0.0, 1.0)))
        {
            return Err("motor_fault: motor 0..7, scale [0, 1]".into());
        }
        if self.flight_mode.is_some() != (self.command == Some(CommandName::SetMode)) {
            return Err(
                "flight_mode goes with command = \"set_mode\" (and it requires one)".into(),
            );
        }
        let launch = self.kind == EventKind::Launch;
        if self.speed_mps.is_some() != launch {
            return Err("speed_mps goes with kind = \"launch\" (and it requires one)".into());
        }
        if launch && !self.speed_mps.is_some_and(|v| finite_in(v, 0.0, 50.0)) {
            return Err("launch: speed_mps within 0..50".into());
        }
        let mission = self.kind == EventKind::Mission;
        if self.items.is_some() != mission {
            return Err("items go with kind = \"mission\" (and it requires them)".into());
        }
        if let Some(items) = &self.items
            && (items.is_empty() || !items.iter().all(|i| i.valid()))
        {
            return Err("mission: at least one item, every value finite and in range".into());
        }
        let fence = self.kind == EventKind::Fence;
        if self.zones.is_some() != fence {
            return Err("zones go with kind = \"fence\" (and it requires them)".into());
        }
        if let Some(zones) = &self.zones
            && !zones.iter().all(FenceEntry::valid)
        {
            return Err("fence: every zone finite and in range, polygons of 3..64 vertices".into());
        }
        let rc = self.kind == EventKind::Rc;
        if self.sticks.is_some() != rc {
            return Err("sticks go with kind = \"rc\" (and it requires them)".into());
        }
        if rc
            && self
                .sticks
                .is_some_and(|s| s.iter().any(|v| !(800..=2200).contains(v)))
        {
            return Err("rc: sticks must be within 800..2200 µs".into());
        }
        if !sensor && (self.mode.is_some() || self.prob.is_some()) {
            return Err("mode/prob are only used with sensor events".into());
        }
        if !sensor {
            return Ok(());
        }
        let offset = self.mode == Some(FaultMode::Offset);
        let gnss = self.target == Some(Target::Gnss0);
        let mag = self.target == Some(Target::Mag0);
        if (offset && gnss) != self.offset_m.is_some()
            || (offset && mag) != self.heading_deg.is_some()
        {
            return Err("offset_m goes with an offset of gnss0, heading_deg with one of mag0 (and each requires it)".into());
        }
        if self.rate_mps.is_some()
            && !(offset
                && gnss
                && self
                    .rate_mps
                    .is_some_and(|r| r.iter().all(|v| finite_in(*v, -50.0, 50.0))))
        {
            return Err("rate_mps goes with an offset of gnss0, within 50 m/s".into());
        }
        if offset
            && !(self
                .offset_m
                .is_some_and(|o| o.iter().all(|v| finite_in(*v, -10_000.0, 10_000.0)))
                || self
                    .heading_deg
                    .is_some_and(|d| finite_in(d, -180.0, 180.0)))
        {
            return Err("offset: gnss0 offset_m within 10 km, mag0 heading_deg within 180".into());
        }
        match (self.kind, self.mode, self.prob) {
            (EventKind::SensorRestore, None, None) => Ok(()),
            (EventKind::SensorRestore, ..) => Err("sensor_restore takes no mode/prob".into()),
            (EventKind::SensorFault, None, _) => Err("sensor_fault requires mode".into()),
            (EventKind::SensorFault, Some(FaultMode::Dropout), Some(p)) => {
                if finite_in(p, 0.0, 1.0) {
                    Ok(())
                } else {
                    Err(format!("prob must be in [0, 1]: {p}"))
                }
            }
            (EventKind::SensorFault, Some(FaultMode::Dropout), None) => {
                Err("dropout requires prob".into())
            }
            (EventKind::SensorFault, Some(_), Some(_)) => {
                Err("prob is only used with dropout".into())
            }
            (EventKind::SensorFault, Some(FaultMode::Corrupt), None)
                if self.target != Some(Target::Imu0) =>
            {
                Err("corrupt is only modelled for imu0 for now".into())
            }
            (EventKind::SensorFault, Some(_), None) => Ok(()),
            (
                EventKind::Command
                | EventKind::GcsLinkUp
                | EventKind::GcsLinkDown
                | EventKind::MotorFault
                | EventKind::Rc
                | EventKind::RcOff
                | EventKind::Launch
                | EventKind::Mission
                | EventKind::Fence
                | EventKind::Param
                | EventKind::RemoteId
                | EventKind::RemoteIdOff
                | EventKind::ClockJump,
                ..,
            ) => Ok(()),
        }
    }

    pub(super) fn apply(&self, sim: &mut Sim, origin: &GeoOrigin) {
        if inputs::apply(self, sim) {
            return;
        }
        let target = match (self.kind, self.target) {
            (EventKind::Command, _) => {
                let c = match self.command {
                    Some(CommandName::Arm) => Command::Arm,
                    Some(CommandName::Disarm) => Command::Disarm,
                    Some(CommandName::Takeoff) => Command::Takeoff {
                        alt_m: self.alt_m.unwrap_or(f32::NAN),
                    },
                    Some(CommandName::Land) => Command::Land,
                    Some(CommandName::ThrustHop) => Command::ThrustHop {
                        ceiling: self.ceiling.unwrap_or(f32::NAN),
                        ramp_s: self.ramp_s.unwrap_or(f32::NAN),
                        hold_s: self.hold_s.unwrap_or(f32::NAN),
                    },
                    Some(CommandName::SetMode) => match self.flight_mode {
                        Some(m) => Command::SetMode(m.mode()),
                        // Validation rejects this.
                        None => return,
                    },
                    Some(CommandName::Return) => Command::ReturnToLaunch,
                    Some(CommandName::MissionStart) => Command::MissionStart { from_item: 0 },
                    Some(CommandName::Reposition) => {
                        let (lat_1e7, lon_1e7) = ne_to_global(
                            origin,
                            self.north_m.unwrap_or(0.0),
                            self.east_m.unwrap_or(0.0),
                        );
                        Command::Reposition {
                            lat_1e7,
                            lon_1e7,
                            alt_m: self.alt_m.unwrap_or(f32::NAN),
                            amsl: false,
                            speed_mps: self.ground_speed_mps.unwrap_or(f32::NAN),
                            yaw_rad: f32::NAN,
                        }
                    }
                    Some(CommandName::ChangeAltitude) => Command::ChangeAltitude {
                        alt_m: self.alt_m.unwrap_or(f32::NAN),
                        amsl: false,
                    },
                    Some(CommandName::ChangeSpeed) => Command::ChangeSpeed {
                        speed_mps: self.ground_speed_mps.unwrap_or(f32::NAN),
                    },
                    // Validation rejects this.
                    None => return,
                };
                sim.send_command(c);
                return;
            }
            (EventKind::Rc, _) => {
                sim.set_rc(self.sticks);
                return;
            }
            (EventKind::RcOff, _) => {
                sim.set_rc(None);
                return;
            }
            (EventKind::Launch, _) => {
                sim.launch(self.speed_mps.unwrap_or(0.0));
                return;
            }
            (EventKind::Mission, _) => {
                let items = self.items.as_deref().unwrap_or(&[]);
                sim.upload_mission(items.iter().map(|i| i.item(origin)).collect());
                return;
            }
            (EventKind::Fence, _) => {
                let mut items = Vec::new();
                for z in self.zones.as_deref().unwrap_or(&[]) {
                    z.push_items(origin, &mut items);
                }
                sim.upload_fence(items);
                return;
            }
            (EventKind::GcsLinkUp, _) => {
                sim.set_gcs_link(true);
                return;
            }
            (EventKind::GcsLinkDown, _) => {
                sim.set_gcs_link(false);
                return;
            }
            (EventKind::MotorFault, _) => {
                if let (Some(m), Some(x)) = (self.motor, self.scale)
                    && let Some(k) = sim.vehicle_mut().params.thrust_scale.get_mut(m)
                {
                    *k = x;
                }
                return;
            }
            (_, Some(t)) => t,
            // Validation rejects this.
            (_, None) => return,
        };
        let s = sim.sensors_mut();
        let c = match target {
            Target::Imu0 => &mut s.imu.cfg.common,
            Target::Baro0 => &mut s.baro.cfg.common,
            Target::Gnss0 => &mut s.gnss.cfg.common,
            Target::Mag0 => &mut s.mag.cfg.common,
        };
        match (self.kind, self.mode) {
            (EventKind::SensorRestore, _) => {
                c.enabled = true;
                c.dropout_prob = 0.0;
                if target == Target::Imu0 {
                    sim.set_imu_corrupt(false);
                }
                if target == Target::Gnss0 {
                    sim.sensors_mut().gnss.cfg.offset_m = [0.0; 2];
                    sim.sensors_mut().gnss.cfg.offset_rate_mps = [0.0; 2];
                }
                if target == Target::Mag0 {
                    sim.sensors_mut().mag.cfg.heading_offset_rad = 0.0;
                }
            }
            (EventKind::SensorFault, Some(FaultMode::Offset)) => {
                let s = sim.sensors_mut();
                if let Some(o) = self.offset_m {
                    s.gnss.cfg.offset_m = o;
                    s.gnss.cfg.offset_rate_mps = self.rate_mps.unwrap_or([0.0; 2]);
                }
                if let Some(d) = self.heading_deg {
                    s.mag.cfg.heading_offset_rad = d.to_radians();
                }
            }
            (EventKind::SensorFault, Some(FaultMode::Off)) => c.enabled = false,
            (EventKind::SensorFault, Some(FaultMode::Dropout)) => {
                c.dropout_prob = self.prob.unwrap_or(0.0);
            }
            (EventKind::SensorFault, Some(FaultMode::Corrupt)) => sim.set_imu_corrupt(true),
            // Validation rejects these; the others returned above.
            (EventKind::SensorFault, None)
            | (
                EventKind::Command
                | EventKind::GcsLinkUp
                | EventKind::GcsLinkDown
                | EventKind::MotorFault
                | EventKind::Rc
                | EventKind::RcOff
                | EventKind::Launch
                | EventKind::Mission
                | EventKind::Fence
                | EventKind::Param
                | EventKind::RemoteId
                | EventKind::RemoteIdOff
                | EventKind::ClockJump,
                _,
            ) => {}
        }
    }
}
