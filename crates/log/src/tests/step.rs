// SPDX-License-Identifier: BSD-3-Clause
//! Step and output records round-trip bit for bit; a schema mismatch is caught.

use super::*;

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
    // With the neural-network door (schema 32) a byte after the record is
    // the start of the ports' status, which is then cut short.
    assert!(matches!(
        decode_outputs(&payload),
        Err(DecodeError::TrailingBytes | DecodeError::Truncated)
    ));
}

#[test]
fn a_fence_plan_goes_in_a_step_frame_and_comes_back_whole() {
    let mut s = full_step();
    s.fence = Some(alloc::vec![
        core_types::FenceItem {
            shape: core_types::FenceShape::PolygonExclusion { vertices: 3 },
            lat_1e7: 410_000_000,
            lon_1e7: 290_000_000,
        },
        core_types::FenceItem {
            shape: core_types::FenceShape::CircleInclusion { radius_m: 80.0 },
            lat_1e7: -1,
            lon_1e7: 2,
        },
        core_types::FenceItem {
            shape: core_types::FenceShape::ReturnPoint { alt_m: 12.5 },
            lat_1e7: 3,
            lon_1e7: -4,
        },
    ]);
    let mut buf = [0u8; RECOMMENDED_BUF];
    let n = write_step(s.t, &s.inputs(), &mut buf).unwrap();
    let back = LoggedStep::decode(single_frame(&buf[..n]).payload).unwrap();
    assert_eq!(back, s);
    // A fence and no mission.
    s.mission = None;
    let n = write_step(s.t, &s.inputs(), &mut buf).unwrap();
    assert_eq!(
        LoggedStep::decode(single_frame(&buf[..n]).payload).unwrap(),
        s
    );
    let mut b = crate::BlockWriter::<{ RECOMMENDED_BUF }>::new();
    assert!(
        b.push(s.t, &s.inputs()).is_err(),
        "a block does not carry it"
    );
}
