// SPDX-License-Identifier: BSD-3-Clause
//! logdec tests: an SITL replay log, a synthetic normal-mode board log
//! built with the log crate's own encoder, padding and damage; and the
//! whole download path: flights on a simulated flash, the vehicle side
//! (`oxi_log::download`) behind a lossy MAVLink link, `logget` and back
//! into `logdec`.

mod analyses;
mod download;
mod flights;
mod plane;

use super::*;
use core_autopilot::params::Table as _;
use core_types::{
    BaroSample, ImuSample, Inputs, LinkQuality, Outputs, ParamValue, RcInput, SensorId, Timestamp,
    Vec3,
};
use oxi_log::{
    BlockWriter, Frames, LogHeader, NoteReason, write_header_frames, write_note, write_outputs,
};
use std::cell::RefCell;
use std::io::{self, Write};
use std::path::{Path, PathBuf};
use std::rc::Rc;

#[derive(Clone, Default)]
struct Shared(Rc<RefCell<Vec<u8>>>);

impl Write for Shared {
    fn write(&mut self, b: &[u8]) -> io::Result<usize> {
        self.0.borrow_mut().extend_from_slice(b);
        Ok(b.len())
    }
    fn flush(&mut self) -> io::Result<()> {
        Ok(())
    }
}

fn sitl_log(duration_s: f32) -> Vec<u8> {
    let buf = Shared::default();
    let mut sim = sim_runner::Sim::new(sim_runner::SimConfig {
        duration_s,
        initial_alt_m: 10.0,
        seed: 3,
        ..sim_runner::SimConfig::default()
    });
    sim.set_log(Box::new(buf.clone())).unwrap();
    let _ = sim.run();
    sim.finish_log().unwrap();
    buf.0.take()
}

fn temp_dir(name: &str) -> PathBuf {
    let d = std::env::temp_dir().join(format!("logdec-{}-{name}", std::process::id()));
    let _ = std::fs::remove_dir_all(&d);
    d
}

fn lines(p: &Path) -> Vec<String> {
    std::fs::read_to_string(p)
        .unwrap()
        .lines()
        .map(str::to_owned)
        .collect()
}

#[test]
fn an_sitl_replay_log_decodes_completely() {
    let log = sitl_log(2.0);
    let d = decode(&log);
    assert_eq!(d.headers.len(), 1);
    assert_eq!(d.log_mode(), Some(2));
    assert!(d.counts.steps >= 1900, "steps {}", d.counts.steps);
    assert!(!d.imu.is_empty() && !d.baro.is_empty() && !d.outputs.is_empty());
    assert_eq!(d.counts.corrupt_bytes, 0);
    assert_eq!(d.counts.undecodable, 0);

    let dir = temp_dir("sitl");
    let files = write_csv(&d, &dir).unwrap();
    let names: Vec<String> = files
        .iter()
        .map(|f| f.file_name().unwrap().to_string_lossy().into_owned())
        .collect();
    for want in ["imu.csv", "baro.csv", "outputs.csv", "events.csv"] {
        assert!(names.iter().any(|n| n == want), "{want} missing: {names:?}");
    }
    let imu = lines(&dir.join("imu.csv"));
    assert_eq!(imu.len(), d.imu.len() + 1);
    assert!(imu[0].starts_with("t_us,t_s,step_t_us,id,gyro_x_rps"));
    let out = lines(&dir.join("outputs.csv"));
    let cols = out[0].split(',').count();
    assert!(out.iter().all(|l| l.split(',').count() == cols));
    assert!(out[0].contains("motor4") && out[0].contains(",armed,"));
    // Schema 19: the rate loop's target beside the measured rate; schema
    // 21: the height above the ground reference, last.
    assert!(out[0].ends_with(",rate_sp_x_rps,rate_sp_y_rps,rate_sp_z_rps,height_m"));
    assert!(out[0].contains(",rate_x_rps,"));

    let s = summary(&d);
    assert!(s.contains("LOG_MODE      : 2 replay"), "{s}");
    assert!(s.contains("duration      : 1.9"), "{s}");
    let _ = std::fs::remove_dir_all(&dir);
}

fn normal_header() -> LogHeader {
    let mut params = core_autopilot::params::Params::DEFAULT;
    params
        .set(
            &core_types::ParamId::from_name("LOG_MODE"),
            ParamValue::I32(1),
            false,
        )
        .unwrap();
    LogHeader {
        loop_rate_hz: 1000.0,
        rng_seed: 1,
        vehicle: core_vehicle::Vehicle::Multirotor(core_vehicle::MultirotorParams::quad_x_2kg()),
        compliance: core_types::ComplianceConfig::regulated(),
        params,
        reset_cause: core_types::ResetCause::PowerOn,
        board_outputs: 4,
        board_functions: [1, 4, 2, 3, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 33],
        platform_fault: false,
    }
}

fn gyro_at(t_s: f32) -> Vec3 {
    let tau = core::f32::consts::TAU;
    Vec3::new(
        0.2 * (tau * 37.0 * t_s).sin(),
        0.05 * (tau * 80.0 * t_s).sin(),
        0.01,
    )
}

/// A board log as the firmware writes it in `LOG_MODE` 1: the IMU from
/// every 4th 1 kHz step, baro at 50 Hz, RC at 10 Hz, outputs at 25 Hz;
/// a storage unit end (erased padding) and a drop note in the middle; a
/// 100 ms hole in the IMU after 2 s. `raw` puts unit heads in, as a dump
/// of the log region has them.
fn normal_log(seconds: u32, raw: bool) -> Vec<u8> {
    let mut log = Vec::new();
    let mut b = vec![0u8; oxi_log::RECOMMENDED_BUF];
    let unit_head = |log: &mut Vec<u8>| {
        if raw {
            let mut h = [0xFFu8; 16];
            h[..4].copy_from_slice(&oxi_log::store::UNIT_MAGIC);
            log.extend_from_slice(&h);
        }
    };
    unit_head(&mut log);
    write_header_frames(&normal_header(), &mut b, |f| log.extend_from_slice(f)).unwrap();
    let mut block: BlockWriter<512> = BlockWriter::new();
    let mut in_block = 0;
    let mut out = Outputs::default();
    for k in 1..=seconds * 1000 {
        let t = Timestamp::from_micros(u64::from(k) * 1000);
        #[allow(clippy::cast_precision_loss, reason = "test times")]
        let t_s = k as f32 / 1000.0;
        let hole = (2000..2100).contains(&k);
        let imu = (k % 4 == 0 && !hole).then(|| ImuSample {
            t,
            id: SensorId(0),
            gyro_rps: gyro_at(t_s),
            accel_mps2: Vec3::new(0.0, 0.0, -9.81),
            temp_c: 30.0,
            gyro_clipped: false,
            accel_clipped: false,
        });
        let baro = (k % 20 == 0).then_some(BaroSample {
            t,
            id: SensorId(0),
            pressure_pa: 101_000.0,
            temp_c: 25.0,
        });
        let rc = (k % 100 == 0).then_some(RcInput {
            t,
            channels: [1500; core_types::MAX_RC_CHANNELS],
            channel_count: 8,
            link: LinkQuality::default(),
        });
        if imu.is_none() && baro.is_none() && rc.is_none() {
            continue;
        }
        // ESC replies with every other IMU sample: output 2 never answers.
        let rpm = imu
            .filter(|_| k % 8 == 0)
            .map(|_| core_types::EscRpmSample {
                t,
                n: 4,
                period_us: [1000, 0, core_types::ESC_PERIOD_STOPPED_US, 500, 0, 0, 0, 0],
            });
        let inputs = Inputs {
            imu: imu.as_slice(),
            baro: baro.as_slice(),
            rc,
            esc_rpm: rpm.as_slice(),
            ..Inputs::empty()
        };
        if block.push(t, &inputs).is_err() {
            // Full: end the block early, as the firmware does.
            log.extend_from_slice(block.finish());
            in_block = 0;
            block.push(t, &inputs).unwrap();
        }
        in_block += 1;
        if in_block == 10 {
            in_block = 0;
            log.extend_from_slice(block.finish());
        }
        if k % 40 == 0 {
            out.state.t = t;
            let n = write_outputs(&out, &mut b).unwrap();
            log.extend_from_slice(&b[..n]);
        }
        if k == 1500 {
            // The end of a unit: erased bytes, then the next unit.
            log.extend_from_slice(block.finish());
            in_block = 0;
            log.extend(std::iter::repeat_n(0xFF, 300));
            unit_head(&mut log);
            let n = write_note(NoteReason::Dropped, 3, &mut b).unwrap();
            log.extend_from_slice(&b[..n]);
        }
    }
    log.extend_from_slice(block.finish());
    // The rest of the last unit is erased.
    log.extend(std::iter::repeat_n(0xFF, 1000));
    log
}

#[test]
fn a_normal_mode_board_log_decodes_with_its_padding() {
    let d = decode(&normal_log(4, false));
    assert_eq!(d.log_mode(), Some(1));
    assert_eq!(d.counts.corrupt_bytes, 0);
    assert_eq!(d.counts.unit_heads, 0);
    assert_eq!(d.counts.erased_bytes, 1300);
    assert_eq!(d.counts.dropped_frames, 3);
    // 1000 IMU samples in 4 s, minus the 25 of the hole.
    assert_eq!(d.imu.len(), 975);
    assert_eq!(d.rc.len(), 40);
    assert_eq!(d.baro.len(), 200);
    assert_eq!(d.outputs.len(), 100);
    assert!(
        d.events
            .iter()
            .any(|e| e.kind == "note" && e.detail.contains("3 frames dropped"))
    );
    let s = summary(&d);
    assert!(s.contains("LOG_MODE      : 1 normal"), "{s}");
    assert!(
        s.contains("imu           : interval 4000 us (250.0 Hz), 1 gaps"),
        "{s}"
    );
    assert!(s.contains("logger notes  : 3 frames dropped"), "{s}");
}

#[test]
fn esc_rpm_replies_reach_their_csv_with_motor_rpm_from_the_pole_count() {
    let d = decode(&normal_log(1, false));
    assert_eq!(d.esc_rpm.len(), d.imu.len() / 2);
    let dir = temp_dir("esc_rpm");
    let files = write_csv(&d, &dir).unwrap();
    let f = files.iter().find(|f| f.ends_with("esc_rpm.csv")).unwrap();
    let l = lines(f);
    assert!(l[0].starts_with("t_us,t_s,outputs,erpm_1,"), "{}", l[0]);
    let row: Vec<&str> = l[1].split(',').collect();
    // erpm: 60 000, no reply, stopped, 120 000; MOT_POLES 14 (7 pairs).
    assert_eq!(&row[2..7], ["4", "60000", "", "0", "120000"]);
    assert_eq!(&row[11..15], ["8571", "", "0", "17142"]);
}

#[test]
fn a_raw_dump_with_unit_heads_is_read_the_same() {
    let plain = decode(&normal_log(3, false));
    let raw = decode(&normal_log(3, true));
    assert_eq!(raw.counts.unit_heads, 2);
    assert_eq!(raw.counts.corrupt_bytes, 0);
    assert_eq!(raw.imu, plain.imu);
    assert_eq!(raw.outputs.len(), plain.outputs.len());
}

#[test]
fn the_gyro_spectrum_finds_the_dominant_frequency_per_axis() {
    let d = decode(&normal_log(4, false));
    let s = spectrum::gyro_spectrum(&d.imu, d.t0(), Some(0.0), Some(1.9), 3.0).unwrap();
    assert!((s.rate_hz - 250.0).abs() < 0.1);
    assert!((s.nyquist_hz - 125.0).abs() < 0.1);
    let x = s.peaks[0][0];
    assert!((x.freq_hz - 37.0).abs() < 0.3, "{x:?}");
    assert!((x.amplitude_rps - 0.2).abs() < 0.02, "{x:?}");
    let y = s.peaks[1][0];
    assert!((y.freq_hz - 80.0).abs() < 0.3, "{y:?}");
    assert!((y.amplitude_rps - 0.05).abs() < 0.005, "{y:?}");
    // A constant rate is no oscillation.
    assert!(s.rms_rps[2] < 1e-6);
    let text = spectrum::report(&s, d.log_mode());
    assert!(text.contains("Nyquist 125.0 Hz"), "{text}");
    assert!(text.contains("LOG_MODE 1"), "{text}");
}

#[test]
fn the_spectrum_window_spans_a_hole_in_the_log() {
    let d = decode(&normal_log(4, false));
    let s = spectrum::gyro_spectrum(&d.imu, d.t0(), None, None, 3.0).unwrap();
    assert!((s.peaks[0][0].freq_hz - 37.0).abs() < 0.3);
}

#[test]
fn a_vibration_above_nyquist_shows_as_its_alias() {
    // 200 Hz sampled at 250 Hz folds to 50 Hz: what the report warns of.
    let imu: Vec<(Timestamp, ImuSample)> = (0..1000u64)
        .map(|k| {
            let t = Timestamp::from_micros(k * 4000);
            #[allow(clippy::cast_precision_loss, reason = "test times")]
            let t_s = (k * 4000) as f32 * 1e-6;
            let g = 0.1 * (core::f32::consts::TAU * 200.0 * t_s).sin();
            (
                t,
                ImuSample {
                    t,
                    id: SensorId(0),
                    gyro_rps: Vec3::new(g, 0.0, 0.0),
                    accel_mps2: Vec3::ZERO,
                    temp_c: 0.0,
                    gyro_clipped: false,
                    accel_clipped: false,
                },
            )
        })
        .collect();
    let s = spectrum::gyro_spectrum(&imu, Timestamp::ZERO, None, None, 3.0).unwrap();
    assert!(
        (s.peaks[0][0].freq_hz - 50.0).abs() < 0.3,
        "{:?}",
        s.peaks[0]
    );
}

#[test]
fn damage_is_counted_and_the_rest_still_decodes() {
    let mut log = normal_log(2, false);
    let good = decode(&log).imu.len();
    // Garbage in the middle of the log.
    // (By position, not a fixed offset: the header grows with the
    // parameter table.)
    // 400 bytes: wider than an outputs record (schema 19: up to 486 B
    // with events, ~290 without), so a block of IMU samples is hit.
    let mid = log.len() / 2;
    for b in &mut log[mid..mid + 400] {
        *b = 0x11;
    }
    let d = decode(&log);
    assert!(d.counts.corrupt_bytes > 0);
    assert!(d.imu.len() < good && d.imu.len() > good / 2);
}

#[test]
fn a_file_without_frames_decodes_to_nothing() {
    let d = decode(&[0xFF; 100]);
    assert_eq!(d.counts.erased_bytes, 100);
    assert!(d.headers.is_empty() && d.imu.is_empty());
    assert!(summary(&d).contains("header        : none"));
}

/// `log` with its (first) header saying schema `v`, the frame's CRC valid.
fn with_schema(log: &[u8], v: u16) -> Vec<u8> {
    let mut log = log.to_vec();
    let len = Frames::new(&log).next().unwrap().payload.len();
    // Sync 2, kind 1, length 2, then magic 4, schema 2.
    log[9..11].copy_from_slice(&v.to_le_bytes());
    let crc = oxi_log::crc32(&log[2..5 + len]);
    log[5 + len..9 + len].copy_from_slice(&crc.to_le_bytes());
    log
}

#[test]
fn a_log_of_another_schema_has_none_of_its_records_read() {
    let old = oxi_log::SCHEMA_VERSION + 1;
    let log = with_schema(&sitl_log(0.2), old);
    let d = decode(&log);
    assert!(d.refused());
    assert_eq!(d.schemas, [old]);
    assert!(d.counts.refused_frames >= 200);
    assert_eq!(d.counts.steps, 0);
    assert!(d.imu.is_empty() && d.outputs.is_empty() && d.events.is_empty());
    let s = summary(&d);
    assert!(
        s.contains(&format!(
            "schema        : log {old}; this build reads {}",
            oxi_log::SCHEMA_VERSION
        )),
        "{s}"
    );
    assert!(s.contains("refused       : the log is schema"), "{s}");
    // Nothing reaches a CSV file: the event table (always written) has
    // its column line only.
    let dir = temp_dir("other-schema");
    let files = write_csv(&d, &dir).unwrap();
    assert_eq!(files.len(), 1);
    assert_eq!(lines(&files[0]).len(), 1);
    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn records_before_any_header_are_refused_and_those_under_one_are_read() {
    // A file that starts in the middle of one log and holds a whole one
    // after it (a raw dump): the first part has no header to vouch for
    // its schema.
    let whole = sitl_log(0.2);
    let header_len = Frames::new(&whole).next().unwrap().payload.len() + oxi_log::FRAME_OVERHEAD;
    let mut file = whole[header_len..].to_vec();
    let headless = decode(&file);
    assert!(headless.refused());
    assert_eq!(headless.counts.steps, 0);
    assert!(summary(&headless).contains("schema        : log unknown (no header)"));

    file.extend_from_slice(&whole);
    let d = decode(&file);
    let alone = decode(&whole);
    assert!(!alone.refused());
    assert!(d.refused());
    assert_eq!(d.counts.steps, alone.counts.steps);
    assert_eq!(d.outputs.len(), alone.outputs.len());
}

#[test]
fn a_schema_31_log_decodes() {
    // The table inline in the header (the build before schema 33).
    let d = decode(include_bytes!(
        "../../../crates/log/tests/data/schema31.oxl"
    ));
    assert!(!d.refused(), "{:?}", d.refusal());
    assert_eq!(d.schemas, [31]);
    assert_eq!(d.headers.len(), 1);
    assert_eq!(d.headers[0].params.rate.rp_p, 0.25);
    assert_eq!((d.counts.step_frames, d.counts.param_frames), (1, 0));
}

#[test]
fn a_header_whose_table_stops_short_is_no_header() {
    let mut log = normal_log(1, false);
    // Drop the header's last `PARAMS` frame.
    let frames: Vec<(usize, u8)> = {
        let base = log.as_ptr() as usize;
        oxi_log::Frames::new(&log)
            .map(|f| (f.payload.as_ptr() as usize - base - 5, f.kind))
            .collect()
    };
    let last = frames
        .iter()
        .rposition(|&(_, k)| k == oxi_log::kind::PARAMS)
        .unwrap();
    let (start, end) = (frames[last].0, frames[last + 1].0);
    log.drain(start..end);
    let d = decode(&log);
    assert!(d.headers.is_empty());
    assert!(d.refused());
    assert_eq!(d.counts.steps, 0);
}
