// SPDX-License-Identifier: BSD-3-Clause
//! The analyses on known signals: synthetic ones for the spectrum math and
//! the step metrics, simulated flights (replay logs and their normal-mode
//! copies, `thin::thin_to_normal`) for the whole path.

use super::*;
use crate::analysis::{self, Series, Window, WindowSource, oscillation, steps, vibration};
use crate::tests::flights::{self, Flight, Truth};
use core_math::QuatExt;
use core_types::{FlightMode, Inputs, LinkQuality, Quat, SensorId, Vec3};
use oxi_log::{BlockWriter, write_header_frames, write_outputs};

mod logs;
mod motors;
mod oscillating;
mod spectrum;
mod step_response;

const TAU: f64 = core::f64::consts::TAU;

/// A deterministic Gaussian sequence (LCG and Box-Muller).
struct Noise(u64);

impl Noise {
    fn uniform(&mut self) -> f64 {
        self.0 = self
            .0
            .wrapping_mul(6_364_136_223_846_793_005)
            .wrapping_add(1_442_695_040_888_963_407);
        #[allow(clippy::cast_precision_loss, reason = "53-bit mantissa")]
        let u = (self.0 >> 11) as f64 / (1u64 << 53) as f64;
        u.max(1e-300)
    }
    fn gauss(&mut self) -> f64 {
        let (a, b) = (self.uniform(), self.uniform());
        (-2.0 * a.ln()).sqrt() * (TAU * b).cos()
    }
}

#[allow(clippy::cast_precision_loss, reason = "test sample counts")]
fn series(rate_hz: f64, seconds: f64, mut f: impl FnMut(f64) -> [f64; 3]) -> Series {
    #[allow(
        clippy::cast_possible_truncation,
        clippy::cast_sign_loss,
        reason = "test sample counts"
    )]
    let n = (rate_hz * seconds) as usize;
    let t: Vec<f64> = (0..n).map(|k| k as f64 / rate_hz).collect();
    let v = t.iter().map(|t| f(*t)).collect();
    Series { t, v }
}

// ------------------------------------------------------------ spectrum math

fn both(f: &Flight) -> [(&'static str, Decoded); 2] {
    [
        ("replay", decode(&f.log)),
        ("normal", decode(&thin::thin_to_normal(&f.log))),
    ]
}

fn both_logs(log: &[u8]) -> [(&'static str, Decoded); 2] {
    [
        ("replay", decode(log)),
        ("normal", decode(&thin::thin_to_normal(log))),
    ]
}

/// Frequency of the bench yaw cycle in [`bench_yaw_cycle`], Hz: a fast
/// cycle, above the vibration rule's 30 Hz floor, as the props-off bench's
/// were (a stiff yaw loop against the rotors' spin-up reaction).
const CYCLE_HZ: f64 = 40.0;
/// Its amplitude on the yaw rate, rad/s (about 8.6 deg/s).
const CYCLE_RPS: f64 = 0.15;
/// Its yaw split on the motors (spin signs +, +, -, -), at its peak.
const CYCLE_SPLIT: f64 = 0.2;
/// The motors' mean command on the props-off bench.
const BENCH_MOTOR: f64 = 0.3;

/// A props-off bench log with a yaw limit cycle of known frequency and
/// amplitude, written from those numbers rather than flown: 1 kHz replay
/// log, `GYRO_LPF_HZ` 30, sticks centred. The vehicle is disarmed until
/// 5 s, then armed in Stabilize until 11.5 s, then disarmed until 12 s.
/// While it is armed the yaw rate is `CYCLE_RPS` at `CYCLE_HZ`, with a
/// little noise on every axis. The rate loop's target stays at zero, and
/// the motors carry the loop's answer as a yaw split, a quarter period
/// behind the rate (a loop at its stability limit). This is the bench
/// cycle of the GEPRC props-off runs, in the form the analyser sees. The
/// flown fixture no longer cycles since the yaw torque low-pass
/// (DL353).
#[allow(
    clippy::cast_precision_loss,
    clippy::cast_possible_truncation,
    reason = "test signals"
)]
fn bench_yaw_cycle() -> Vec<u8> {
    let mut h = replay_header();
    h.params
        .set(
            &core_types::ParamId::from_name("GYRO_LPF_HZ"),
            ParamValue::F32(30.0),
            false,
        )
        .unwrap();
    let mut log = Vec::new();
    let mut b = vec![0u8; oxi_log::RECOMMENDED_BUF];
    write_header_frames(&h, &mut b, |f| log.extend_from_slice(f)).unwrap();
    let mut block: BlockWriter<512> = BlockWriter::new();
    let mut noise = Noise(11);
    for k in 0..12_000u64 {
        let t = Timestamp::from_micros(k * 1000);
        let ts = k as f64 / 1000.0;
        let armed = (5.0..11.5).contains(&ts);
        let phase = TAU * CYCLE_HZ * ts;
        let mut g = [
            0.002 * noise.gauss(),
            0.002 * noise.gauss(),
            0.002 * noise.gauss(),
        ];
        if armed {
            g[2] += CYCLE_RPS * phase.sin();
        }
        let gyro = Vec3::new(g[0] as f32, g[1] as f32, g[2] as f32);
        let imu = [ImuSample {
            t,
            id: SensorId(0),
            gyro_rps: gyro,
            accel_mps2: Vec3::new(0.0, 0.0, -9.81),
            temp_c: 30.0,
            gyro_clipped: false,
            accel_clipped: false,
        }];
        let rc = k.is_multiple_of(20).then(|| {
            let mut ch = [1500u16; core_types::MAX_RC_CHANNELS];
            ch[2] = 1000;
            RcInput {
                t,
                channels: ch,
                channel_count: 8,
                link: LinkQuality::default(),
            }
        });
        let inputs = Inputs {
            imu: &imu,
            rc,
            ..Inputs::empty()
        };
        block.push(t, &inputs).unwrap();
        log.extend_from_slice(block.finish());
        let mut o = Outputs::default();
        o.state.t = t;
        o.state.gyro_rps = gyro;
        o.mode = if armed {
            FlightMode::Stabilize
        } else {
            FlightMode::Disarmed
        };
        if armed {
            let y = (CYCLE_SPLIT * (-phase).cos()) as f32;
            let m = BENCH_MOTOR as f32;
            o.actuators.motor_count = 4;
            o.actuators.motors[..4].copy_from_slice(&[m + y, m + y, m - y, m - y]);
        }
        let n = write_outputs(&o, &mut b).unwrap();
        log.extend_from_slice(&b[..n]);
    }
    log
}

fn replay_header() -> LogHeader {
    let mut h = normal_header();
    h.params
        .set(
            &core_types::ParamId::from_name("LOG_MODE"),
            ParamValue::I32(2),
            false,
        )
        .unwrap();
    h
}

/// A 1 kHz replay log: RC at 50 Hz with the yaw stick at `stick(t)`,
/// Stabilize, the IMU every step with `gyro(t)`, attitude `att(t)` (roll,
/// pitch), outputs every step.
fn synthetic(
    seconds: u32,
    roll_stick: impl Fn(f64) -> u16,
    yaw_stick: impl Fn(f64) -> u16,
    gyro: impl Fn(f64) -> [f64; 3],
    att: impl Fn(f64) -> [f64; 2],
) -> Vec<u8> {
    synthetic_in(
        FlightMode::Stabilize,
        seconds,
        roll_stick,
        yaw_stick,
        gyro,
        att,
    )
}

/// [`synthetic`] with the vehicle disarmed throughout, the roll stick
/// at `roll_stick(t)`.
fn synthetic_disarmed(seconds: u32, roll_stick: impl Fn(f64) -> u16) -> Vec<u8> {
    synthetic_in(
        FlightMode::Disarmed,
        seconds,
        roll_stick,
        |_| 1500,
        |_| [0.0; 3],
        |_| [0.0; 2],
    )
}

#[allow(
    clippy::cast_precision_loss,
    clippy::cast_possible_truncation,
    reason = "test signals"
)]
fn synthetic_in(
    mode: FlightMode,
    seconds: u32,
    roll_stick: impl Fn(f64) -> u16,
    yaw_stick: impl Fn(f64) -> u16,
    gyro: impl Fn(f64) -> [f64; 3],
    att: impl Fn(f64) -> [f64; 2],
) -> Vec<u8> {
    let mut log = Vec::new();
    let mut b = vec![0u8; oxi_log::RECOMMENDED_BUF];
    write_header_frames(&replay_header(), &mut b, |f| log.extend_from_slice(f)).unwrap();
    let mut block: BlockWriter<512> = BlockWriter::new();
    for k in 0..u64::from(seconds) * 1000 {
        let t = Timestamp::from_micros(k * 1000);
        let ts = k as f64 / 1000.0;
        let g = gyro(ts);
        let imu = [ImuSample {
            t,
            id: SensorId(0),
            gyro_rps: Vec3::new(g[0] as f32, g[1] as f32, g[2] as f32),
            accel_mps2: Vec3::new(0.0, 0.0, -9.81),
            temp_c: 30.0,
            gyro_clipped: false,
            accel_clipped: false,
        }];
        let rc = k.is_multiple_of(20).then(|| {
            let mut ch = [1500u16; core_types::MAX_RC_CHANNELS];
            ch[0] = roll_stick(ts);
            ch[2] = 1500;
            ch[3] = yaw_stick(ts);
            RcInput {
                t,
                channels: ch,
                channel_count: 8,
                link: LinkQuality::default(),
            }
        });
        let inputs = Inputs {
            imu: &imu,
            rc,
            ..Inputs::empty()
        };
        // One step per block, its outputs after it, as SITL writes.
        block.push(t, &inputs).unwrap();
        log.extend_from_slice(block.finish());
        let mut o = Outputs::default();
        o.state.t = t;
        o.mode = mode;
        let a = att(ts);
        o.state.att = Quat::from_euler(a[0] as f32, a[1] as f32, 0.0);
        let n = write_outputs(&o, &mut b).unwrap();
        log.extend_from_slice(&b[..n]);
    }
    log
}
