// SPDX-License-Identifier: BSD-3-Clause
//! Bench tool: a flight controller running Betaflight streams its sensors
//! over MSP (USB), and the Oxipilot core runs on the host with them.
//!
//! ```text
//! msp-bench [--port COM6] [--seconds 20] [--axes +x,-y,-z] [--log FILE.oxl]
//! ```
//!
//! Nothing is written to the board: only MSP read requests are sent
//! (`MSP_RAW_IMU`, `MSP_ATTITUDE`, `MSP_ALTITUDE`). Every few hundred ms one
//! line compares Betaflight's attitude with the Oxipilot estimator's. With
//! `--log` the run is written as an input-complete log for `replay`.
//!
//! `--axes` maps Betaflight's sensor axes to Oxipilot's body frame
//! (forward-right-down): three signed axis names, e.g. `+x,-y,-z` means
//! Oxipilot x = BF x, y = -BF y, z = -BF z (the default, checked on a
//! GEPRC F405 by tilting: nose up gives +x specific force and positive
//! pitch, right side down gives positive roll). Betaflight's pitch is shown
//! with Oxipilot's sign (nose up positive).

mod msp;

use std::fs::{File, OpenOptions};
use std::io::{BufWriter, Read, Write};
use std::process::ExitCode;
use std::time::{Duration, Instant};

use core_autopilot::{Autopilot, Config};
use core_math::{QuatExt, Vec3Ext};
use core_types::{BaroSample, ImuSample, Inputs, SensorId, Timestamp, Vec3};

const G: f32 = 9.806_65;
/// Betaflight 2025 sends raw gyro counts in `MSP_RAW_IMU`: 16.4 per deg/s
/// at the ICM-42688-P's +-2000 deg/s range (measured: a hand tilt read
/// 755..2438).
const GYRO_COUNTS_PER_DPS: f32 = 16.4;
/// Samples averaged at start to find the accelerometer scale (board at rest).
const SCALE_SAMPLES: u32 = 100;

struct Args {
    port: String,
    seconds: f32,
    axes: [(usize, f32); 3],
    log: Option<String>,
}

fn parse_axes(s: &str) -> Option<[(usize, f32); 3]> {
    let mut out = [(0, 1.0); 3];
    let parts: Vec<&str> = s.split(',').collect();
    if parts.len() != 3 {
        return None;
    }
    for (o, p) in out.iter_mut().zip(parts) {
        let (sign, axis) = p.split_at(1);
        let sign = match sign {
            "+" => 1.0,
            "-" => -1.0,
            _ => return None,
        };
        let i = match axis {
            "x" => 0,
            "y" => 1,
            "z" => 2,
            _ => return None,
        };
        *o = (i, sign);
    }
    Some(out)
}

fn args() -> Result<Args, String> {
    let mut a = Args {
        port: "COM6".into(),
        seconds: 20.0,
        axes: parse_axes("+x,-y,-z").ok_or("default axes")?,
        log: None,
    };
    let mut it = std::env::args().skip(1);
    while let Some(k) = it.next() {
        let mut val = || it.next().ok_or(format!("{k} needs a value"));
        match k.as_str() {
            "--port" => a.port = val()?,
            "--seconds" => a.seconds = val()?.parse().map_err(|e| format!("--seconds: {e}"))?,
            "--axes" => a.axes = parse_axes(&val()?).ok_or("--axes: like +x,-y,-z")?,
            "--log" => a.log = Some(val()?),
            _ => return Err(format!("unknown argument {k}")),
        }
    }
    Ok(a)
}

fn map(v: [f32; 3], axes: &[(usize, f32); 3]) -> Vec3 {
    Vec3::new(
        v[axes[0].0] * axes[0].1,
        v[axes[1].0] * axes[1].1,
        v[axes[2].0] * axes[2].1,
    )
}

/// ISA pressure for a height, Pa (Betaflight reports height, the core
/// wants pressure; the inverse of the estimator's own conversion).
fn pressure_at(h_m: f32) -> f32 {
    101_325.0 * (1.0 - 2.255_77e-5 * h_m).powf(5.255_88)
}

/// Reads one reply: the 5-byte header, then payload and checksum in one
/// read (few USB round trips). `None` if the header is not an MSP reply.
fn read_reply(port: &mut File, parser: &mut msp::Parser) -> Result<Option<msp::Reply>, String> {
    let mut head = [0u8; 5];
    port.read_exact(&mut head).map_err(|e| e.to_string())?;
    if &head[..2] != b"$M" {
        return Ok(None);
    }
    let mut rest = vec![0u8; usize::from(head[3]) + 1];
    port.read_exact(&mut rest).map_err(|e| e.to_string())?;
    Ok(head.iter().chain(rest.iter()).find_map(|&b| parser.push(b)))
}

fn main() -> ExitCode {
    match run() {
        Ok(()) => ExitCode::SUCCESS,
        Err(e) => {
            eprintln!("msp-bench: {e}");
            ExitCode::from(2)
        }
    }
}

#[allow(clippy::too_many_lines, reason = "one linear bench loop")]
fn run() -> Result<(), String> {
    let a = args()?;
    let path = format!(r"\\.\{}", a.port);
    let port = OpenOptions::new()
        .read(true)
        .write(true)
        .open(&path)
        .map_err(|e| format!("{path}: {e}"))?;
    // One thread, request then reply: on Windows a pending read on a
    // synchronous handle blocks writes on the same file, so no reader thread.
    let mut port = port;
    let mut parser = msp::Parser::new();
    let mut cfg = Config::sitl();
    cfg.loop_rate_hz = 250.0;
    let mut ap = Autopilot::new(cfg);
    let mut log = match &a.log {
        Some(f) => {
            let mut w = BufWriter::new(File::create(f).map_err(|e| format!("{f}: {e}"))?);
            let c = ap.config();
            let h = oxi_log::LogHeader {
                loop_rate_hz: c.loop_rate_hz,
                rng_seed: c.rng_seed,
                vehicle: c.vehicle,
                compliance: c.compliance,
                params: core_autopilot::params::for_replay_log(&c.params),
                reset_cause: c.reset_cause,
                board_outputs: c.board_outputs,
                board_functions: c.board_functions,
                platform_fault: c.platform_fault,
            };
            let mut b = vec![0u8; oxi_log::RECOMMENDED_BUF];
            // The header frame, then its parameter table's frames.
            let mut io = Ok(());
            oxi_log::write_header_frames(&h, &mut b, |f| {
                if io.is_ok() {
                    io = w.write_all(f);
                }
            })
            .map_err(|e| format!("{e:?}"))?;
            io.map_err(|e| e.to_string())?;
            Some(w)
        }
        None => None,
    };
    let mut frame = vec![0u8; oxi_log::RECOMMENDED_BUF];

    let start = Instant::now();
    let mut last_print = start;
    let mut bf_att: Option<(f32, f32, f32)> = None;
    let mut bf_alt_m: Option<f32> = None;
    let (mut imu_n, mut lost) = (0u32, 0u32);
    let (mut scale_sum, mut scale_n, mut acc_per_g) = (0.0f32, 0u32, 2048.0f32);
    let mut k: u64 = 0;
    println!(
        "time  | BF roll pitch yaw (deg)    | Oxipilot roll pitch yaw (deg) | acc (m/s2)             gyro (deg/s)"
    );
    while start.elapsed().as_secs_f32() < a.seconds {
        let cmd = match k % 10 {
            0 => msp::ATTITUDE,
            5 => msp::ALTITUDE,
            _ => msp::RAW_IMU,
        };
        k += 1;
        port.write_all(&msp::request(cmd))
            .map_err(|e| e.to_string())?;
        let Some(r) = read_reply(&mut port, &mut parser)? else {
            lost += 1;
            continue;
        };
        if r.error {
            return Err(format!("the board refused MSP command {}", r.cmd));
        }
        let t_us = u64::try_from(start.elapsed().as_micros()).unwrap_or(u64::MAX);
        let t = Timestamp::from_micros(t_us);
        let p = &r.payload;
        match r.cmd {
            msp::ATTITUDE => {
                if let (Some(roll), Some(pitch), Some(yaw)) =
                    (msp::i16_at(p, 0), msp::i16_at(p, 2), msp::i16_at(p, 4))
                {
                    // Betaflight's pitch is positive nose down; shown here
                    // nose up positive like Oxipilot (forward-right-down).
                    bf_att = Some((
                        f32::from(roll) / 10.0,
                        -f32::from(pitch) / 10.0,
                        f32::from(yaw),
                    ));
                }
                continue;
            }
            msp::ALTITUDE => {
                #[allow(clippy::cast_precision_loss, reason = "centimetres")]
                {
                    bf_alt_m = msp::i32_at(p, 0).map(|cm| cm as f32 / 100.0);
                }
                continue;
            }
            msp::RAW_IMU => {}
            _ => continue,
        }
        let v = |i: usize| msp::i16_at(p, 2 * i).map_or(0.0, f32::from);
        let raw_acc = map([v(0), v(1), v(2)], &a.axes);
        // Betaflight versions differ in MSP accelerometer scaling (512 or
        // 2048 per g): measure it while the board is still.
        if scale_n < SCALE_SAMPLES {
            scale_sum += raw_acc.norm();
            scale_n += 1;
            if scale_n == SCALE_SAMPLES {
                #[allow(clippy::cast_precision_loss, reason = "small count")]
                let per_g = scale_sum / SCALE_SAMPLES as f32;
                acc_per_g = per_g;
                println!(
                    "accelerometer scale: {per_g:.0} counts per g (keep the board still at start)"
                );
            }
            continue;
        }
        let acc = raw_acc * (G / acc_per_g);
        let gyro_dps = map([v(3), v(4), v(5)], &a.axes) * (1.0 / GYRO_COUNTS_PER_DPS);
        let imu = [ImuSample {
            t,
            id: SensorId(0),
            gyro_rps: gyro_dps * (core::f32::consts::PI / 180.0),
            accel_mps2: acc,
            temp_c: 25.0,
            gyro_clipped: false,
            accel_clipped: false,
        }];
        let baro = bf_alt_m.take().map(|h| BaroSample {
            t,
            id: SensorId(0),
            pressure_pa: pressure_at(h),
            temp_c: 25.0,
        });
        let baro_s: Vec<BaroSample> = baro.into_iter().collect();
        let inputs = Inputs {
            imu: &imu,
            baro: &baro_s,
            ..Inputs::empty()
        };
        let out = ap.step(t, &inputs);
        imu_n += 1;
        if let Some(w) = &mut log {
            // One frame at a time: both writers use the same buffer.
            let n = oxi_log::write_step(t, &inputs, &mut frame).map_err(|e| format!("{e:?}"))?;
            w.write_all(&frame[..n]).map_err(|e| e.to_string())?;
            let n = oxi_log::write_outputs(&out, &mut frame).map_err(|e| format!("{e:?}"))?;
            w.write_all(&frame[..n]).map_err(|e| e.to_string())?;
        }
        if last_print.elapsed() >= Duration::from_millis(250) {
            last_print = Instant::now();
            let e = out.state.att.to_euler();
            let (br, bp, by) = bf_att.unwrap_or((f32::NAN, f32::NAN, f32::NAN));
            println!(
                "{:5.1} | {br:6.1} {bp:6.1} {by:6.1}     | {:6.1} {:6.1} {:6.1}            | {:6.2} {:6.2} {:6.2}  {:6.0} {:6.0} {:6.0}",
                start.elapsed().as_secs_f32(),
                e.x.to_degrees(),
                e.y.to_degrees(),
                e.z.to_degrees(),
                acc.x,
                acc.y,
                acc.z,
                gyro_dps.x,
                gyro_dps.y,
                gyro_dps.z,
            );
        }
    }
    let secs = start.elapsed().as_secs_f32();
    #[allow(clippy::cast_precision_loss, reason = "counts")]
    let rate = imu_n as f32 / secs;
    println!("IMU samples: {imu_n} ({rate:.0} Hz), lost requests: {lost}");
    if let Some(w) = &mut log {
        w.flush().map_err(|e| e.to_string())?;
    }
    Ok(())
}
