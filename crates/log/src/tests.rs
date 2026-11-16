// SPDX-License-Identifier: GPL-3.0-or-later
//! Log şeması testleri.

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
    }
}

/// Her sensör türünden, RC'den, komuttan ve parametreden örnek içeren adım.
fn dolu_adim() -> LoggedStep {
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
    }
}

fn yaz_adim(s: &LoggedStep) -> Vec<u8> {
    let mut buf = [0u8; RECOMMENDED_BUF];
    let n = write_step(s.t, &s.inputs(), &mut buf).unwrap();
    buf[..n].to_vec()
}

fn tek_cerceve(bytes: &[u8]) -> Frame<'_> {
    let mut f = Frames::new(bytes);
    let c = f.next().expect("çerçeve yok");
    assert!(f.next().is_none());
    assert_eq!(f.skipped(), 0);
    c
}

#[test]
fn baslik_gidip_gelir() {
    let h = LogHeader {
        loop_rate_hz: 1000.0,
        rng_seed: 0xDEAD_BEEF_0042,
        vehicle: core_vehicle::Vehicle::Multirotor(core_vehicle::MultirotorParams::reference_on(
            core_vehicle::Frame::HexX,
        )),
        compliance: core_types::ComplianceConfig::regulated(),
        params: core_autopilot::params::Params::new(&core_autopilot::params::DEFS),
        reset_cause: core_types::ResetCause::Watchdog,
        board_outputs: 4,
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
    let c = tek_cerceve(&buf[..n]);
    assert_eq!(c.kind, kind::HEADER);
    assert_eq!(LogHeader::decode(c.payload), Ok(h));
}

#[test]
fn farkli_sema_surumu_reddedilir() {
    let h = LogHeader {
        loop_rate_hz: 400.0,
        rng_seed: 1,
        vehicle: core_vehicle::Vehicle::Multirotor(core_vehicle::MultirotorParams::quad_x_2kg()),
        compliance: core_types::ComplianceConfig::regulated(),
        params: core_autopilot::params::Params::new(&core_autopilot::params::DEFS),
        reset_cause: core_types::ResetCause::PowerOn,
        board_outputs: 0,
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
    let mut payload = tek_cerceve(&buf[..n]).payload.to_vec();
    payload[4] = payload[4].wrapping_add(1); // sürüm alanı
    assert_eq!(LogHeader::decode(&payload), Err(DecodeError::BadHeader));
}

#[test]
fn adim_girdisinin_tamami_gidip_gelir() {
    let s = dolu_adim();
    let bytes = yaz_adim(&s);
    let c = tek_cerceve(&bytes);
    assert_eq!(c.kind, kind::STEP);
    assert_eq!(LoggedStep::decode(c.payload).unwrap(), s);
}

#[test]
fn bos_adim_gecerlidir() {
    let s = LoggedStep {
        t: ts(1),
        ..LoggedStep::default()
    };
    let bytes = yaz_adim(&s);
    assert_eq!(LoggedStep::decode(tek_cerceve(&bytes).payload).unwrap(), s);
}

#[test]
fn cikti_bit_bit_gidip_gelir() {
    let mut o = Outputs::safe(ts(77));
    o.actuators.set_motor(3, 0.42);
    o.actuators.servos[1] = f32::NAN; // NaN da bit deseniyle korunmalı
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
    o.events.add_dropped(5);
    o.step_duration = Some(core_types::Duration::from_micros(310));

    let mut buf = [0u8; RECOMMENDED_BUF];
    let n = write_outputs(&o, &mut buf).unwrap();
    let c = tek_cerceve(&buf[..n]);
    assert_eq!(c.kind, kind::OUTPUTS);
    let g = decode_outputs(c.payload).unwrap();

    assert!(g.actuators.servos[1].is_nan());
    assert_eq!(g.actuators.servos[1].to_bits(), f32::NAN.to_bits());
    // NaN dışındaki her şey eşit olmalı.
    let mut g2 = g;
    let mut o2 = o;
    g2.actuators.servos[1] = 0.0;
    o2.actuators.servos[1] = 0.0;
    assert_eq!(g2, o2);
    assert_eq!(g.events.dropped(), 5);
}

#[test]
fn fazla_bayt_sema_uyusmazligidir() {
    let mut buf = [0u8; RECOMMENDED_BUF];
    let n = write_outputs(&Outputs::safe(ts(1)), &mut buf).unwrap();
    let mut payload = tek_cerceve(&buf[..n]).payload.to_vec();
    payload.push(0);
    assert_eq!(decode_outputs(&payload), Err(DecodeError::TrailingBytes));
}

#[test]
fn bozuk_cerceve_atlanir_sonrakiler_okunur() {
    let s = dolu_adim();
    let a = yaz_adim(&s);
    let mut log = Vec::new();
    log.extend_from_slice(&a);
    log.extend_from_slice(&a);
    log.extend_from_slice(&a);
    // Ortadaki çerçevenin yükünde bir bit çevir.
    log[a.len() + 20] ^= 0x10;

    let mut f = Frames::new(&log);
    let okunan: Vec<_> = f.by_ref().collect();
    assert_eq!(okunan.len(), 2);
    assert_eq!(f.skipped(), a.len());
    for c in okunan {
        assert_eq!(LoggedStep::decode(c.payload).unwrap(), s);
    }
}

#[test]
fn yarim_kalan_son_cerceve_panik_etmez() {
    let a = yaz_adim(&dolu_adim());
    let mut log = a.clone();
    log.extend_from_slice(&a[..a.len() / 2]);
    let mut f = Frames::new(&log);
    assert_eq!(f.by_ref().count(), 1);
    assert_eq!(f.skipped(), a.len() / 2);
}

#[test]
fn kucuk_arabellek_hata_doner_panik_etmez() {
    let s = dolu_adim();
    for cap in [0, 5, FRAME_OVERHEAD, 40] {
        let mut buf = alloc::vec![0u8; cap];
        assert_eq!(
            write_step(s.t, &s.inputs(), &mut buf),
            Err(EncodeError::BufferTooSmall),
            "kapasite {cap}"
        );
    }
}

#[test]
fn crc32_bilinen_deger() {
    // IEEE CRC-32 kontrol değeri.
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
    let mut full = dolu_adim();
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
    let f = tek_cerceve(&bytes);
    assert_eq!(f.kind, kind::BLOCK);
    assert_eq!(decode_block(f.payload).unwrap(), steps.to_vec());
}

#[test]
fn a_block_is_smaller_than_one_frame_per_step() {
    let steps: Vec<LoggedStep> = (1..=50).map(|k| imu_only(1000 * k)).collect();
    let framed: usize = steps.iter().map(|s| yaz_adim(s).len()).sum();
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
    let steps = decode_block(tek_cerceve(&frame).payload).unwrap();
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
