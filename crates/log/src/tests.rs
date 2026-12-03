// SPDX-License-Identifier: BSD-3-Clause
//! Log schema tests.

use super::*;
use alloc::vec::Vec;
use core_types::{
    AirspeedSample, BaroSample, Command, CommandSource, Event, FlightMode, GeofenceVerdict,
    GnssFix, GnssFixType, ImuSample, LinkQuality, MagSample, ParamId, ParamUpdate, ParamValue,
    RangeSample, RcInput, RejectReason, SensorId, SensorKind, StampedCommand, Vec3,
};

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

#[test]
fn header_round_trips() {
    let h = LogHeader {
        loop_rate_hz: 1000.0,
        rng_seed: 0xDEAD_BEEF_0042,
        vehicle: core_vehicle::Vehicle::Multirotor(core_vehicle::MultirotorParams::reference_on(
            core_vehicle::Frame::HexX,
        )),
        compliance: core_types::ComplianceConfig::regulated(),
        params: core_autopilot::params::Params::DEFAULT,
        reset_cause: core_types::ResetCause::Watchdog,
        board_outputs: 4,
        board_functions: [1, 4, 2, 3, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 33],
        platform_fault: true,
    };
    let mut buf = [0u8; RECOMMENDED_BUF];
    let n = write_header(&h, &mut buf).unwrap();
    // The firmware writes the header through its frame buffer; a header
    // that does not fit leaves the flight log without one.
    assert!(
        n <= MAX_FIRMWARE_FRAME,
        "header {n} B no longer fits the firmware's frame"
    );
    let c = single_frame(&buf[..n]);
    assert_eq!(c.kind, kind::HEADER);
    assert_eq!(LogHeader::decode(c.payload), Ok(h));
}

#[test]
fn a_plane_header_round_trips_with_its_airframe() {
    for a in &core_vehicle::airframe::AIRFRAMES {
        let h = LogHeader {
            loop_rate_hz: 1000.0,
            rng_seed: 7,
            vehicle: core_vehicle::Vehicle::from_plane(core_vehicle::PlaneParams::reference_on(a))
                .unwrap(),
            compliance: core_types::ComplianceConfig::regulated(),
            params: core_autopilot::params::Params::DEFAULT,
            reset_cause: core_types::ResetCause::PowerOn,
            board_outputs: 5,
            board_functions: [0; 16],
            platform_fault: false,
        };
        let mut buf = [0u8; RECOMMENDED_BUF];
        let n = write_header(&h, &mut buf).unwrap();
        let c = single_frame(&buf[..n]);
        assert_eq!(LogHeader::decode(c.payload), Ok(h), "{}", a.name);
    }
}

#[test]
fn different_schema_version_is_rejected() {
    let h = LogHeader {
        loop_rate_hz: 400.0,
        rng_seed: 1,
        vehicle: core_vehicle::Vehicle::Multirotor(core_vehicle::MultirotorParams::quad_x_2kg()),
        compliance: core_types::ComplianceConfig::regulated(),
        params: core_autopilot::params::Params::DEFAULT,
        reset_cause: core_types::ResetCause::PowerOn,
        board_outputs: 0,
        board_functions: [0; 16],
        platform_fault: false,
    };
    let mut buf = [0u8; RECOMMENDED_BUF];
    let n = write_header(&h, &mut buf).unwrap();
    // The firmware writes the header through its frame buffer; a header
    // that does not fit leaves the flight log without one.
    assert!(
        n <= MAX_FIRMWARE_FRAME,
        "header {n} B no longer fits the firmware's frame"
    );
    let mut payload = single_frame(&buf[..n]).payload.to_vec();
    payload[4] = payload[4].wrapping_add(1); // version field
    assert_eq!(LogHeader::decode(&payload), Err(DecodeError::BadHeader));
}

/// A header payload whose table has a non-default `RATE_RP_P` and the
/// name `STAB_TILT_MAX` replaced by `name`.
fn header_naming(name: &str) -> Vec<u8> {
    let mut params = core_autopilot::params::Params::DEFAULT;
    params.rate.rp_p = 0.25;
    let h = LogHeader {
        loop_rate_hz: 1000.0,
        rng_seed: 7,
        vehicle: core_vehicle::Vehicle::Multirotor(core_vehicle::MultirotorParams::quad_x_2kg()),
        compliance: core_types::ComplianceConfig::regulated(),
        params,
        reset_cause: core_types::ResetCause::PowerOn,
        board_outputs: 0,
        board_functions: [0; 16],
        platform_fault: false,
    };
    let mut buf = [0u8; RECOMMENDED_BUF];
    let n = write_header(&h, &mut buf).unwrap();
    let mut payload = single_frame(&buf[..n]).payload.to_vec();
    let old = core_types::ParamId::from_name("STAB_TILT_MAX");
    let at = payload
        .windows(16)
        .position(|w| w == old.as_bytes())
        .unwrap();
    payload[at..at + 16].copy_from_slice(core_types::ParamId::from_name(name).as_bytes());
    payload
}

#[test]
fn a_log_naming_a_parameter_this_build_lacks_decodes_and_says_so() {
    let payload = header_naming("OLD_TILT_MAX");
    let (h, unknown) = LogHeader::decode_reporting(&payload).unwrap();
    assert_eq!(unknown.count, 1);
    assert_eq!(
        unknown.first[0],
        Some(core_types::ParamId::from_name("OLD_TILT_MAX"))
    );
    assert_eq!(unknown.first[1], None);
    // The known values are the log's; the missing one is this build's default.
    assert_eq!(h.params.rate.rp_p, 0.25);
    assert_eq!(
        h.params.stabilize.tilt_max_deg,
        core_autopilot::params::Params::DEFAULT
            .stabilize
            .tilt_max_deg
    );
    // The plain decoder reads it as well.
    assert_eq!(LogHeader::decode(&payload), Ok(h));
}

#[test]
fn a_log_value_its_parameter_refuses_is_a_decode_error() {
    // RATE_RP_P's name moved onto the entry of STAB_TILT_MAX (35, above
    // RATE_RP_P's maximum 0.6): the name is known, the value is not valid.
    assert_eq!(
        LogHeader::decode(&header_naming("RATE_RP_P")),
        Err(DecodeError::BadParam)
    );
}

#[test]
fn whole_step_input_round_trips() {
    let s = full_step();
    let bytes = write_step_bytes(&s);
    let c = single_frame(&bytes);
    assert_eq!(c.kind, kind::STEP);
    assert_eq!(LoggedStep::decode(c.payload).unwrap(), s);
}

#[test]
fn empty_step_is_valid() {
    let s = LoggedStep {
        t: ts(1),
        ..LoggedStep::default()
    };
    let bytes = write_step_bytes(&s);
    assert_eq!(LoggedStep::decode(single_frame(&bytes).payload).unwrap(), s);
}

#[test]
fn output_round_trips_bit_for_bit() {
    let mut o = Outputs::safe(ts(77));
    o.actuators.set_motor(3, 0.42);
    o.actuators.servos[1] = f32::NAN; // NaN must also be kept with its bit pattern
    o.mode = FlightMode::Stabilize;
    o.compliance.geofence = GeofenceVerdict::Approaching {
        margin_m: 12.5,
        zone: 2,
    };
    o.compliance.max_alt_m = Some(120.0);
    o.events.push(
        ts(77),
        Event::CommandRejected {
            reason: RejectReason::ClockFault,
        },
    );
    o.events.push(
        ts(77),
        Event::SensorRejected {
            id: SensorId(2),
            kind: SensorKind::Gnss,
        },
    );
    o.events
        .push(ts(77), Event::MagCalProgress { done: 0b1011_0110 });
    for outcome in core_types::MagCalOutcome::ALL {
        o.events.push(
            ts(77),
            Event::MagCalibration {
                outcome,
                field_mg: 487,
            },
        );
    }
    o.events.add_dropped(5);
    o.step_duration = Some(core_types::Duration::from_micros(310));
    o.rate_sp_rps = Vec3::new(0.5, -1.25, 3.0);

    let mut buf = [0u8; RECOMMENDED_BUF];
    let n = write_outputs(&o, &mut buf).unwrap();
    let c = single_frame(&buf[..n]);
    assert_eq!(c.kind, kind::OUTPUTS);
    let g = decode_outputs(c.payload).unwrap();

    assert!(g.actuators.servos[1].is_nan());
    assert_eq!(g.actuators.servos[1].to_bits(), f32::NAN.to_bits());
    // Everything other than the NaN must be equal.
    let mut g2 = g;
    let mut o2 = o;
    g2.actuators.servos[1] = 0.0;
    o2.actuators.servos[1] = 0.0;
    assert_eq!(g2, o2);
    assert_eq!(g.events.dropped(), 5);
}

#[test]
fn the_largest_outputs_record_fits_the_firmwares_outputs_buffer() {
    // Every field at its widest: all motors and servos, a full event
    // queue of the longest event (a rejected parameter carries its
    // 16-byte name), a geofence margin and both compliance limits, a step
    // time and the rate setpoint (schema 19).
    let mut o = Outputs::safe(ts(u64::MAX / 2));
    o.actuators.motor_count = u8::try_from(core_types::MAX_MOTORS).unwrap();
    o.actuators.servo_count = u8::try_from(core_types::MAX_SERVOS).unwrap();
    o.compliance.geofence = GeofenceVerdict::Approaching {
        margin_m: 1.0,
        zone: u8::MAX,
    };
    o.compliance.max_alt_m = Some(120.0);
    o.compliance.max_speed_mps = Some(30.0);
    for _ in 0..core_types::MAX_EVENTS_PER_STEP {
        o.events.push(
            ts(u64::MAX / 2),
            Event::ParamRejected {
                id: ParamId::from_name("ABCDEFGHIJKLMNOP"),
            },
        );
    }
    o.events.add_dropped(u16::MAX);
    o.step_duration = Some(core_types::Duration::from_micros(i64::MAX / 2));
    o.rate_sp_rps = Vec3::new(1.0, 2.0, 3.0);
    let mut buf = [0u8; RECOMMENDED_BUF];
    let n = write_outputs(&o, &mut buf).unwrap();
    assert!(
        n <= MAX_OUTPUTS_FRAME,
        "outputs record {n} B no longer fits the firmware's {MAX_OUTPUTS_FRAME} B buffer"
    );
    // The rate setpoint is a fixed 12 bytes of it, zero or not.
    o.rate_sp_rps = Vec3::ZERO;
    assert_eq!(write_outputs(&o, &mut buf).unwrap(), n);
    // Measured 2026-11-18 (schema 19): 486 B, 286 B without the events;
    // the old 300 B buffer held neither a full queue nor much margin.
}

#[test]
fn events_with_a_payload_added_late_round_trip() {
    // Tags added after the first schema: a missing `get` arm shows here.
    for e in [
        Event::GyroCalibration { ok: true },
        Event::AccelCalSide {
            side: 3,
            done: 0b10_1001,
        },
        Event::AccelCalibration { ok: false },
        Event::HoverThrustLearned { hover: 1.234 },
        Event::BatteryDetected {
            cells: 4,
            voltage_v: 16.1,
        },
        Event::BatteryWarning { voltage_v: 13.9 },
        Event::BatteryCritical { voltage_v: 13.1 },
        Event::ArmRejected {
            reason: RejectReason::BatteryLow,
        },
        Event::ArmRejected {
            reason: RejectReason::ArmSwitchHigh,
        },
        Event::GroundStationLost,
        Event::GroundStationRestored,
        Event::ThrustHopStarted {
            ceiling: 0.45,
            ramp_s: 1.5,
            hold_s: 2.0,
        },
        Event::ThrustHopEnded {
            reason: core_types::HopEnd::LinkLost,
        },
        Event::TiltCutoff { tilt_deg: 87 },
        Event::RunawayTakeoff { axis: 2 },
        Event::NoTakeoff,
        Event::Impact {
            jerk_gps: 1234,
            disarmed: true,
        },
        Event::UpsideDown,
        Event::ArmRejected {
            reason: RejectReason::NoGroundStation,
        },
    ] {
        let mut o = Outputs::safe(ts(5));
        o.events.push(ts(5), e);
        let mut buf = [0u8; RECOMMENDED_BUF];
        let n = write_outputs(&o, &mut buf).unwrap();
        let g = decode_outputs(single_frame(&buf[..n]).payload).unwrap();
        assert_eq!(g.events.iter().next(), Some((ts(5), e)), "{e:?}");
    }
}

#[test]
fn extra_bytes_are_a_schema_mismatch() {
    let mut buf = [0u8; RECOMMENDED_BUF];
    let n = write_outputs(&Outputs::safe(ts(1)), &mut buf).unwrap();
    let mut payload = single_frame(&buf[..n]).payload.to_vec();
    payload.push(0);
    // With the neural-network door (schema 31) a byte after the record is
    // the start of the ports' status, which is then cut short.
    assert!(matches!(
        decode_outputs(&payload),
        Err(DecodeError::TrailingBytes | DecodeError::Truncated)
    ));
}

#[test]
fn corrupt_frame_is_skipped_and_later_ones_are_read() {
    let s = full_step();
    let a = write_step_bytes(&s);
    let mut log = Vec::new();
    log.extend_from_slice(&a);
    log.extend_from_slice(&a);
    log.extend_from_slice(&a);
    // Flip a bit in the payload of the middle frame.
    log[a.len() + 20] ^= 0x10;

    let mut f = Frames::new(&log);
    let read: Vec<_> = f.by_ref().collect();
    assert_eq!(read.len(), 2);
    assert_eq!((f.damaged(), f.erased()), (a.len(), 0));
    for c in read {
        assert_eq!(LoggedStep::decode(c.payload).unwrap(), s);
    }
}

#[test]
fn the_unwritten_end_of_a_storage_unit_is_not_damage() {
    // Two units as a download gives them: frames, then the bytes of the
    // unit no frame fitted into, still erased.
    let a = write_step_bytes(&full_step());
    let mut log = Vec::new();
    for padding in [37usize, 3] {
        log.extend_from_slice(&a);
        log.extend_from_slice(&a);
        log.resize(log.len() + padding, 0xFF);
    }
    let mut f = Frames::new(&log);
    assert_eq!(f.by_ref().count(), 4);
    assert_eq!((f.damaged(), f.erased()), (0, 40));
}

#[test]
fn erased_bytes_inside_a_damaged_stretch_are_damage() {
    // A frame whose bytes were lost to a bad page: part reads as 0xFF,
    // part as something else. None of it is the end of a unit.
    let a = write_step_bytes(&full_step());
    let mut log = a.clone();
    log.extend_from_slice(&a);
    log.extend_from_slice(&a);
    for b in &mut log[a.len() + 10..a.len() + 30] {
        *b = 0xFF;
    }
    let mut f = Frames::new(&log);
    assert_eq!(f.by_ref().count(), 2);
    assert_eq!((f.damaged(), f.erased()), (a.len(), 0));

    // Padding, then a broken frame: the padding is still padding, what
    // follows the first byte that is not erased is damage to the end of
    // the gap, erased-looking bytes included.
    let mut log = a.clone();
    log.extend_from_slice(&[0xFF; 8]);
    log.extend_from_slice(&[0x00, 0xFF, 0xFF]);
    log.extend_from_slice(&a);
    let mut f = Frames::new(&log);
    assert_eq!(f.by_ref().count(), 2);
    assert_eq!((f.damaged(), f.erased()), (3, 8));
}

#[test]
fn half_written_last_frame_does_not_panic() {
    let a = write_step_bytes(&full_step());
    let mut log = a.clone();
    log.extend_from_slice(&a[..a.len() / 2]);
    let mut f = Frames::new(&log);
    assert_eq!(f.by_ref().count(), 1);
    assert_eq!((f.damaged(), f.erased()), (a.len() / 2, 0));
}

#[test]
fn small_buffer_returns_an_error_and_does_not_panic() {
    let s = full_step();
    for cap in [0, 5, FRAME_OVERHEAD, 40] {
        let mut buf = alloc::vec![0u8; cap];
        assert_eq!(
            write_step(s.t, &s.inputs(), &mut buf),
            Err(EncodeError::BufferTooSmall),
            "capacity {cap}"
        );
    }
}

#[test]
fn crc32_known_value() {
    // The IEEE CRC-32 check value.
    assert_eq!(crc32(b"123456789"), 0xCBF4_3926);
}

// ------------------------------------------------- step blocks (ADR-0013)

fn imu_only(us: u64) -> LoggedStep {
    LoggedStep {
        t: ts(us),
        imu: alloc::vec![imu(us)],
        ..LoggedStep::default()
    }
}

fn block_of(steps: &[LoggedStep]) -> Vec<u8> {
    let mut b = BlockWriter::<8192>::new();
    for s in steps {
        b.push(s.t, &s.inputs()).unwrap();
    }
    b.finish().to_vec()
}

#[test]
fn a_block_gives_back_every_step_exactly() {
    let mut full = full_step();
    full.t = ts(10_000);
    let steps = [
        imu_only(9_000),
        full,
        LoggedStep {
            t: ts(11_000),
            ..LoggedStep::default()
        },
        imu_only(12_000),
    ];
    let bytes = block_of(&steps);
    let f = single_frame(&bytes);
    assert_eq!(f.kind, kind::BLOCK);
    assert_eq!(decode_block(f.payload).unwrap(), steps.to_vec());
}

#[test]
fn both_clip_flags_survive_a_block_and_a_step_frame() {
    // Schema 25 wrote `gyro_clipped` in STEP frames only; a replay from
    // blocks (the board's normal mode) lost it.
    let clipped = |us: u64, g: bool, a: bool| LoggedStep {
        t: ts(us),
        imu: alloc::vec![ImuSample {
            gyro_clipped: g,
            accel_clipped: a,
            ..imu(us)
        }],
        ..LoggedStep::default()
    };
    let steps = [
        clipped(1000, true, false),
        clipped(2000, false, true),
        clipped(3000, true, true),
        clipped(4000, false, false),
    ];
    let bytes = block_of(&steps);
    assert_eq!(
        decode_block(single_frame(&bytes).payload).unwrap(),
        steps.to_vec()
    );
    for s in &steps {
        let bytes = write_step_bytes(s);
        let f = single_frame(&bytes);
        assert_eq!(LoggedStep::decode(f.payload).unwrap(), *s);
    }
}

#[test]
fn an_imu_flags_byte_with_an_unknown_bit_is_refused() {
    let bytes = block_of(&[imu_only(1000)]);
    let f = single_frame(&bytes);
    let mut payload = f.payload.to_vec();
    // An IMU-only step: the item's flags byte is the payload's last.
    let last = payload.len() - 1;
    assert_eq!(payload[last], 0);
    payload[last] = 0x04;
    assert!(decode_block(&payload).is_err());
}

#[test]
fn a_block_is_smaller_than_one_frame_per_step() {
    let steps: Vec<LoggedStep> = (1..=50).map(|k| imu_only(1000 * k)).collect();
    let framed: usize = steps.iter().map(|s| write_step_bytes(s).len()).sum();
    let block = block_of(&steps).len();
    assert!(
        block * 10 < framed * 6,
        "block {block} B vs frames {framed} B"
    );
}

#[test]
fn a_full_block_refuses_a_step_and_stays_valid() {
    let mut b = BlockWriter::<120>::new();
    let mut k = 1;
    while b.push(ts(1000 * k), &imu_only(1000 * k).inputs()).is_ok() {
        k += 1;
    }
    let pushed = b.steps();
    let frame = b.finish().to_vec();
    let steps = decode_block(single_frame(&frame).payload).unwrap();
    assert_eq!(steps.len(), pushed as usize);
    assert_eq!(b.steps(), 0, "finish starts a new block");
}

#[test]
fn time_going_backwards_is_refused_in_a_block() {
    let mut b = BlockWriter::<512>::new();
    b.push(ts(2000), &imu_only(2000).inputs()).unwrap();
    assert!(b.push(ts(1000), &imu_only(1000).inputs()).is_err());
    assert_eq!(b.steps(), 1);
}

#[test]
fn an_empty_block_writes_nothing() {
    assert!(BlockWriter::<64>::new().finish().is_empty());
}

// ------------------------------------------- flight logs on storage (ADR-0013)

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

#[test]
fn a_new_flight_reads_back_frame_for_frame() {
    let mut w = FlightWriter::open(new_mem(), 2).unwrap().unwrap();
    assert_eq!(w.flight(), 1);
    for k in 0..20u8 {
        let input = k % 2 == 0;
        let f = frame_of(if input { kind::BLOCK } else { kind::OUTPUTS }, k, 600);
        assert_eq!(w.append(&f, input).unwrap(), Appended::Written);
    }
    let mut s = w.into_inner();
    let back = kinds(&read_flight(&mut s, 1));
    assert_eq!(back.len(), 20);
    assert_eq!(back.iter().filter(|&&k| k == kind::BLOCK).count(), 10);
}

#[test]
fn a_long_flight_keeps_its_start_and_its_end_with_inputs_off() {
    let mut w = FlightWriter::open(new_mem(), 2).unwrap().unwrap();
    let block = frame_of(kind::BLOCK, 1, 1000);
    let mut k = 0u8;
    while w.inputs_on() {
        w.append(&block, true).unwrap();
        w.append(&frame_of(kind::OUTPUTS, k, 200), false).unwrap();
        k = k.wrapping_add(1);
    }
    // Long after: outputs only, numbered so the end can be recognised.
    let dropped_at_switch = w.inputs_dropped();
    for i in 0..400u32 {
        assert_eq!(w.append(&block, true).unwrap(), Appended::InputsOff);
        let f = frame_of(kind::OUTPUTS, (i % 251) as u8, 200);
        assert_eq!(w.append(&f, false).unwrap(), Appended::Written);
    }
    assert_eq!(w.inputs_dropped(), dropped_at_switch + 400);
    let mut s = w.into_inner();
    let bytes = read_flight(&mut s, 1);
    let frames: Vec<_> = Frames::new(&bytes).collect();
    // The start is intact: the first frame is the first block.
    assert_eq!(frames[0].kind, kind::BLOCK);
    // The switch is marked, and the last frame is the last output written.
    assert!(frames.iter().any(|f| f.kind == kind::NOTE
        && decode_note(f.payload).unwrap().0 == NoteReason::InputsOff as u8));
    let last = frames.last().unwrap();
    assert_eq!(last.kind, kind::OUTPUTS);
    assert_eq!(last.payload[0], (399 % 251) as u8);
}

#[test]
fn the_next_flight_erases_the_oldest_never_itself() {
    let mut s = new_mem();
    // Each flight: 10 frames of ~1.5 KB, two per unit, 5 units; the ring
    // has 16, so the fourth flight must erase units of the first.
    for expected in 1..=4u32 {
        let mut w = FlightWriter::open(s, 2).unwrap().unwrap();
        assert_eq!(w.flight(), expected, "flight numbers grow across boots");
        for _ in 0..10 {
            assert_eq!(
                w.append(&frame_of(kind::BLOCK, 7, 1500), true).unwrap(),
                Appended::Written
            );
        }
        s = w.into_inner();
    }
    assert_eq!(
        kinds(&read_flight(&mut s, 4)).len(),
        10,
        "the current flight is whole"
    );
    assert_eq!(
        kinds(&read_flight(&mut s, 2)).len(),
        10,
        "a newer old flight is untouched"
    );
    let mut f1 = [(0, 0); 32];
    let n1 = flight_units(&mut s, 1, &mut f1).unwrap();
    let mut f2 = [(0, 0); 32];
    let n2 = flight_units(&mut s, 2, &mut f2).unwrap();
    assert!(
        n1 < n2 || n1 == 0,
        "oldest erased first: f1 {n1} units, f2 {n2}"
    );
}

#[test]
fn a_frame_larger_than_a_unit_is_refused_not_split() {
    let mut w = FlightWriter::open(new_mem(), 2).unwrap().unwrap();
    assert_eq!(
        w.append(&frame_of(kind::BLOCK, 0, 5000), true).unwrap(),
        Appended::TooLarge
    );
}

#[test]
fn unit_heads_name_flight_and_sequence() {
    let w = FlightWriter::open(new_mem(), 2).unwrap().unwrap();
    let mut s = w.into_inner();
    let h = read_head(&mut s, 4096, 0).unwrap().unwrap();
    assert_eq!((h.flight, h.seq, h.tail), (1, 0, false));
    assert!(read_head(&mut s, 4096, 1).unwrap().is_none());
}

// ------------------------------------------------------------ log download

use crate::download::{CHUNK, Catalog, Reply, Request, Server};

/// Boots `flights` flights of `frames` frames of `len` bytes each; the
/// frames written, per flight.
fn flights(s: Mem, sizes: &[(usize, usize)]) -> (Mem, Vec<Vec<Vec<u8>>>) {
    let mut s = s;
    let mut written = Vec::new();
    for (i, &(frames, len)) in sizes.iter().enumerate() {
        let mut w = FlightWriter::open(s, 2).unwrap().unwrap();
        let mut fl = Vec::new();
        for k in 0..frames {
            let f = frame_of(kind::BLOCK, u8::try_from((i * 31 + k) % 251).unwrap(), len);
            assert_eq!(w.append(&f, true).unwrap(), Appended::Written);
            fl.push(f);
        }
        written.push(fl);
        s = w.into_inner();
    }
    (s, written)
}

fn download(c: &Catalog<16>, s: &mut Mem, id: usize) -> Vec<u8> {
    let size = c.entry(id).unwrap().size as usize;
    let mut out = alloc::vec![0u8; size];
    // Odd piece sizes cross unit ends.
    let mut ofs = 0;
    while ofs < size {
        let k = (size - ofs).min(333);
        let n = c
            .read(s, id, u32::try_from(ofs).unwrap(), &mut out[ofs..ofs + k])
            .unwrap();
        assert_eq!(n, k);
        ofs += k;
    }
    out
}

fn frames_in(bytes: &[u8]) -> Vec<Vec<u8>> {
    let base = bytes.as_ptr() as usize;
    Frames::new(bytes)
        .map(|f| {
            let start = f.payload.as_ptr() as usize - base - 5;
            bytes[start..start + f.payload.len() + FRAME_OVERHEAD].to_vec()
        })
        .collect()
}

#[test]
fn the_catalog_lists_flights_oldest_first_and_reads_them_back_exactly() {
    let (mut s, written) = flights(new_mem(), &[(5, 1000), (12, 700), (3, 100)]);
    let mut c: Catalog<16> = Catalog::new();
    c.scan(&mut s).unwrap();
    assert_eq!(c.len(), 3);
    for (id, frames) in written.iter().enumerate() {
        let e = c.entry(id).unwrap();
        assert_eq!(e.flight, u32::try_from(id).unwrap() + 1);
        let bytes = download(&c, &mut s, id);
        assert_eq!(&frames_in(&bytes), frames, "log {id}");
        // Only erased padding between frames; the size ends at the last
        // frame of the last unit.
        assert!(bytes.ends_with(frames.last().unwrap()));
        let mut it = Frames::new(&bytes);
        while it.next().is_some() {}
        let padding = bytes.len() - frames.iter().map(Vec::len).sum::<usize>();
        assert_eq!((it.damaged(), it.erased()), (0, padding));
        if frames.len() > 4 {
            assert!(padding > 0, "log {id} spans units");
        }
    }
    assert!(c.entry(3).is_none());
    let mut b = [0u8; 8];
    assert_eq!(c.read(&mut s, 3, 0, &mut b).unwrap(), 0);
    let size = c.entry(0).unwrap().size;
    assert_eq!(c.read(&mut s, 0, size, &mut b).unwrap(), 0);
}

#[test]
fn a_flight_with_inputs_off_downloads_in_write_order() {
    let mut w = FlightWriter::open(new_mem(), 2).unwrap().unwrap();
    let block = frame_of(kind::BLOCK, 1, 1000);
    while w.inputs_on() {
        w.append(&block, true).unwrap();
    }
    for i in 0..100u32 {
        let f = frame_of(kind::OUTPUTS, u8::try_from(i % 251).unwrap(), 300);
        w.append(&f, false).unwrap();
    }
    let mut s = w.into_inner();
    let mut c: Catalog<16> = Catalog::new();
    c.scan(&mut s).unwrap();
    assert_eq!(c.len(), 1);
    assert_eq!(c.entry(0).unwrap().units, 16);
    let bytes = download(&c, &mut s, 0);
    let frames: Vec<_> = Frames::new(&bytes).collect();
    assert_eq!(frames[0].kind, kind::BLOCK);
    let last = frames.last().unwrap();
    assert_eq!((last.kind, last.payload[0]), (kind::OUTPUTS, 99));
    // The same bytes as the store's own reader, without the unit heads.
    assert_eq!(kinds(&bytes), kinds(&read_flight(&mut s, 1)));
}

#[test]
fn a_damaged_last_frame_is_kept_not_cut() {
    let (mut s, written) = flights(new_mem(), &[(2, 500)]);
    // A frame cut off by a power loss right after the last one.
    let end = 16 + written[0].iter().map(Vec::len).sum::<usize>();
    let cut = &frame_of(kind::BLOCK, 9, 400)[..200];
    s.write(Region::Log, u32::try_from(end).unwrap(), cut)
        .unwrap();
    let mut c: Catalog<16> = Catalog::new();
    c.scan(&mut s).unwrap();
    // Its length field still claims 400 bytes: the size covers the claim
    // (erased bytes after the cut), never less than was written.
    let size = c.entry(0).unwrap().size as usize;
    assert!((end - 16 + 200..=end - 16 + 409).contains(&size), "{size}");
    // Garbage that is no frame start: kept up to its last byte.
    s.write(Region::Log, u32::try_from(end + 409).unwrap(), &[0x11; 7])
        .unwrap();
    c.scan(&mut s).unwrap();
    assert_eq!(c.entry(0).unwrap().size as usize, end - 16 + 409 + 7);
}

#[test]
fn an_empty_storage_answers_with_no_logs() {
    let mut s = new_mem();
    let mut srv: Server<16> = Server::new();
    srv.request(
        Request::List {
            start: 0,
            end: 0xFFFF,
        },
        &mut s,
    )
    .unwrap();
    assert!(srv.active());
    assert_eq!(
        srv.next_reply(&mut s).unwrap(),
        Some(Reply::Entry {
            id: 0,
            num_logs: 0,
            last_log_num: 0,
            size: 0
        })
    );
    assert_eq!(srv.next_reply(&mut s).unwrap(), None);
}

fn collect(srv: &mut Server<16>, s: &mut Mem) -> Vec<Reply> {
    core::iter::from_fn(|| srv.next_reply(s).unwrap()).collect()
}

#[test]
fn the_server_lists_entries_and_streams_data_in_chunks() {
    let (mut s, written) = flights(new_mem(), &[(4, 300), (6, 250)]);
    let mut srv: Server<16> = Server::new();
    srv.request(
        Request::List {
            start: 0,
            end: 0xFFFF,
        },
        &mut s,
    )
    .unwrap();
    let entries = collect(&mut srv, &mut s);
    assert_eq!(entries.len(), 2);
    let Reply::Entry {
        id,
        num_logs,
        last_log_num,
        size,
    } = entries[1]
    else {
        panic!("not an entry")
    };
    assert_eq!((id, num_logs, last_log_num), (1, 2, 1));
    let want: Vec<u8> = written[1].concat();
    assert_eq!(size as usize, want.len());

    srv.request(
        Request::Data {
            id: 1,
            ofs: 0,
            count: u32::MAX,
        },
        &mut s,
    )
    .unwrap();
    let mut got = Vec::new();
    for r in collect(&mut srv, &mut s) {
        let Reply::Data {
            id,
            ofs,
            count,
            data,
        } = r
        else {
            panic!("not data")
        };
        assert_eq!((id, ofs as usize), (1, got.len()));
        got.extend_from_slice(&data[..usize::from(count)]);
    }
    assert_eq!(got, want);
    assert_eq!(want.len().div_ceil(CHUNK), want.len() / CHUNK + 1);

    // A piece in the middle, then the end of the log.
    srv.request(
        Request::Data {
            id: 1,
            ofs: 100,
            count: 50,
        },
        &mut s,
    )
    .unwrap();
    let piece = collect(&mut srv, &mut s);
    assert_eq!(piece.len(), 1);
    assert!(matches!(
        piece[0],
        Reply::Data {
            ofs: 100,
            count: 50,
            ..
        }
    ));
    srv.request(
        Request::Data {
            id: 1,
            ofs: size,
            count: 90,
        },
        &mut s,
    )
    .unwrap();
    assert!(matches!(
        collect(&mut srv, &mut s)[..],
        [Reply::Data { count: 0, .. }]
    ));
    srv.request(Request::End, &mut s).unwrap();
    assert!(!srv.active());
    assert_eq!(srv.next_reply(&mut s).unwrap(), None);
}

#[test]
fn a_new_data_request_replaces_the_one_being_sent() {
    let (mut s, _) = flights(new_mem(), &[(4, 1000)]);
    let mut srv: Server<16> = Server::new();
    let all = Request::Data {
        id: 0,
        ofs: 0,
        count: u32::MAX,
    };
    srv.request(all, &mut s).unwrap();
    let _ = srv.next_reply(&mut s).unwrap();
    srv.request(
        Request::Data {
            id: 0,
            ofs: 900,
            count: 180,
        },
        &mut s,
    )
    .unwrap();
    let rest = collect(&mut srv, &mut s);
    assert_eq!(rest.len(), 2);
    assert!(matches!(rest[0], Reply::Data { ofs: 900, .. }));
}

#[test]
fn ids_and_sizes_stay_fixed_for_the_session() {
    let (s, _) = flights(new_mem(), &[(3, 500)]);
    let mut srv: Server<16> = Server::new();
    let mut s = s;
    srv.request(Request::List { start: 0, end: 0 }, &mut s)
        .unwrap();
    let before = srv.catalog().entry(0).unwrap();
    // A new boot writes another flight behind the session's back (the
    // firmware never does: it pauses the writer); the session keeps its
    // catalog until it ends.
    let (mut s, _) = flights(s, &[(2, 500)]);
    srv.request(
        Request::List {
            start: 0,
            end: 0xFFFF,
        },
        &mut s,
    )
    .unwrap();
    assert_eq!(collect(&mut srv, &mut s).len(), 1);
    assert_eq!(srv.catalog().entry(0).unwrap(), before);
    srv.end();
    srv.request(
        Request::List {
            start: 0,
            end: 0xFFFF,
        },
        &mut s,
    )
    .unwrap();
    assert_eq!(collect(&mut srv, &mut s).len(), 2);
}

#[test]
fn a_catalog_smaller_than_the_storage_keeps_the_newest_flights() {
    let (mut s, _) = flights(new_mem(), &[(4, 1500), (4, 1500), (4, 1500)]);
    let mut c: Catalog<4> = Catalog::new();
    c.scan(&mut s).unwrap();
    assert_eq!(c.len(), 2);
    assert_eq!(c.entry(0).unwrap().flight, 2);
    assert_eq!(c.entry(1).unwrap().flight, 3);
}
