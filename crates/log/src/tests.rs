// SPDX-License-Identifier: BSD-3-Clause
//! Log schema tests.

use super::*;
use alloc::vec::Vec;
use core_types::{
    AirspeedSample, BaroSample, Command, CommandSource, Event, FlightMode, GeofenceVerdict,
    GnssFix, GnssFixType, ImuSample, LinkQuality, MagSample, ParamId, ParamUpdate, ParamValue,
    RangeSample, RcInput, RejectReason, SensorId, SensorKind, StampedCommand, Vec3,
};

mod block;
mod download;
mod frames;
mod step;
mod store;

fn ts(us: u64) -> Timestamp {
    Timestamp::from_micros(us)
}

fn imu(us: u64) -> ImuSample {
    ImuSample {
        t: ts(us),
        id: SensorId(1),
        gyro_rps: Vec3::new(0.1, -0.2, 0.3),
        accel_mps2: Vec3::new(0.0, 0.0, -9.81),
        temp_c: 31.5,
        gyro_clipped: false,
        accel_clipped: false,
    }
}

/// A step that contains a sample from every sensor kind, from RC, a command and a parameter.
fn full_step() -> LoggedStep {
    let mut channels = [0u16; core_types::MAX_RC_CHANNELS];
    channels[..4].copy_from_slice(&[1500, 1000, 2000, 1234]);
    LoggedStep {
        t: ts(12_345),
        imu: alloc::vec![imu(12_000), imu(12_125)],
        mag: alloc::vec![MagSample {
            t: ts(12_000),
            id: SensorId(0),
            field_gauss: Vec3::new(0.2, 0.0, 0.4),
        }],
        baro: alloc::vec![BaroSample {
            t: ts(12_000),
            id: SensorId(0),
            pressure_pa: 101_325.0,
            temp_c: 20.0,
        }],
        gnss: alloc::vec![GnssFix {
            t: ts(11_000),
            id: SensorId(0),
            fix_type: GnssFixType::RtkFixed,
            lat_1e7: 410_000_000,
            lon_1e7: -290_000_000,
            alt_mm: 120_500,
            vel_ned_mps: Vec3::new(1.0, 2.0, -0.5),
            h_acc_m: 0.02,
            v_acc_m: 0.03,
            s_acc_mps: 0.1,
            satellites: 21,
            utc_us: 1_790_000_000_000_000,
        }],
        airspeed: alloc::vec![AirspeedSample {
            t: ts(12_000),
            id: SensorId(0),
            diff_pressure_pa: 55.0,
            temp_c: 18.0,
        }],
        range: alloc::vec![RangeSample {
            t: ts(12_000),
            id: SensorId(0),
            distance_m: 3.2,
            quality: 200,
            direction_body: Vec3::new(0.0, 0.0, 1.0),
        }],
        rc: Some(RcInput {
            t: ts(12_100),
            channels,
            channel_count: 4,
            link: LinkQuality {
                rssi_dbm: Some(-71),
                lq_percent: None,
                failsafe: false,
                lost_frames: 3,
            },
        }),
        commands: alloc::vec![
            StampedCommand {
                t: ts(12_200),
                source: CommandSource::GroundStation,
                command: Command::SetMode(FlightMode::PositionHold),
            },
            StampedCommand {
                t: ts(12_201),
                source: CommandSource::Rc,
                command: Command::EmergencyStop { confirm: true },
            },
            StampedCommand {
                t: ts(12_202),
                source: CommandSource::GroundStation,
                command: Command::CalibrateMag,
            },
            StampedCommand {
                t: ts(12_203),
                source: CommandSource::GroundStation,
                command: Command::Takeoff { alt_m: 0.3 },
            },
            StampedCommand {
                t: ts(12_204),
                source: CommandSource::GroundStation,
                command: Command::ThrustHop {
                    ceiling: 0.42,
                    ramp_s: 1.5,
                    hold_s: 2.0,
                },
            },
        ],
        params: alloc::vec![ParamUpdate {
            t: ts(12_300),
            id: ParamId::from_name("ATC_RAT_RLL_P"),
            value: ParamValue::F32(0.15),
        }],
        remote_id: Some(core_types::RemoteIdReport { healthy: true }),
        mission: Some(alloc::vec![
            core_types::MissionItem::Takeoff { alt_m: 10.0 },
            core_types::MissionItem::Waypoint {
                lat_1e7: 410_000_000,
                lon_1e7: 290_000_000,
                alt_m: 15.0,
                hold_s: 2.0,
                accept_radius_m: 1.5,
            },
            core_types::MissionItem::ReturnToLaunch,
        ]),
        // A block cannot carry one: `a_fence_plan_goes_in_a_step_frame`.
        fence: None,
        motor_outputs_held: true,
        system_overloaded: true,
        battery: alloc::vec![
            core_types::BatterySample {
                t: ts(12_000),
                id: SensorId(0),
                voltage_v: 15.8,
                current_a: Some(12.5),
            },
            core_types::BatterySample {
                t: ts(12_100),
                id: SensorId(0),
                voltage_v: 15.7,
                current_a: None,
            },
        ],
        esc_rpm: alloc::vec![
            core_types::EscRpmSample {
                t: ts(12_200),
                n: 4,
                period_us: [1000, 0, core_types::ESC_PERIOD_STOPPED_US, 214, 0, 0, 0, 0],
            },
            core_types::EscRpmSample {
                t: ts(12_300),
                n: 0,
                period_us: [0; core_types::MAX_ESC_OUTPUTS],
            },
        ],
        gcs_heartbeat: true,
        #[cfg(feature = "nn")]
        nn_result: None,
    }
}

fn write_step_bytes(s: &LoggedStep) -> Vec<u8> {
    let mut buf = [0u8; RECOMMENDED_BUF];
    let n = write_step(s.t, &s.inputs(), &mut buf).unwrap();
    buf[..n].to_vec()
}

fn single_frame(bytes: &[u8]) -> Frame<'_> {
    let mut f = Frames::new(bytes);
    let c = f.next().expect("no frame");
    assert!(f.next().is_none());
    assert_eq!((f.damaged(), f.erased()), (0, 0));
    c
}

use crate::store::{Appended, FlightWriter, flight_units, read_head};
use oxi_hal::mock::MemStorage;
use oxi_hal::storage::{Region, Storage};

/// 16 units of 4 KB.
type Mem = MemStorage<0, 65_536>;

fn new_mem() -> Mem {
    MemStorage::new(4096)
}

fn frame_of(kind_byte: u8, fill: u8, len: usize) -> Vec<u8> {
    // A valid-looking frame: SYNC, kind, length, payload, CRC.
    let mut out = alloc::vec![0u8; len + FRAME_OVERHEAD];
    let n = write_frame(kind_byte, &mut out, |w| w.bytes(&alloc::vec![fill; len])).unwrap();
    out.truncate(n);
    out
}

fn read_flight(s: &mut Mem, flight: u32) -> Vec<u8> {
    let mut units = [(0u32, 0u32); 32];
    let n = flight_units(s, flight, &mut units).unwrap();
    let mut bytes = Vec::new();
    for &(_, u) in &units[..n] {
        let mut b = alloc::vec![0u8; 4096];
        s.read(Region::Log, u * 4096, &mut b).unwrap();
        bytes.extend_from_slice(&b[16..]);
    }
    bytes
}

fn kinds(bytes: &[u8]) -> Vec<u8> {
    Frames::new(bytes).map(|f| f.kind).collect()
}
