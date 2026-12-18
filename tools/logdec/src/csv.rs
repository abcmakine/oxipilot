// SPDX-License-Identifier: BSD-3-Clause
//! The CSV files, one per record kind.

use std::fmt::Write as _;
use std::io::{self, Write};
use std::path::{Path, PathBuf};

use core_math::QuatExt;
use core_types::Outputs;

use crate::Decoded;
use crate::gaps::secs;

fn open(
    dir: &Path,
    name: &str,
    files: &mut Vec<PathBuf>,
) -> io::Result<io::BufWriter<std::fs::File>> {
    let p = dir.join(name);
    let f = std::fs::File::create(&p)?;
    files.push(p);
    Ok(io::BufWriter::new(f))
}

fn opt<T: ToString>(v: Option<T>) -> String {
    v.map(|x| x.to_string()).unwrap_or_default()
}

/// Writes one CSV file per record kind into `dir` (created if missing):
/// `imu.csv`, `baro.csv`, `battery.csv`, `esc_rpm.csv`, `mag.csv`, `gnss.csv`, `rc.csv`,
/// `outputs.csv` (a kind with no records is left out) and always `events.csv`. Every
/// file starts with `t_us` (as logged) and `t_s` (seconds since the first
/// step). Returns the files written.
///
/// # Errors
/// File system errors.
#[allow(clippy::too_many_lines, reason = "one writer per file, in a row")]
pub fn write_csv(d: &Decoded, dir: &Path) -> io::Result<Vec<PathBuf>> {
    std::fs::create_dir_all(dir)?;
    let t0 = d.t0();
    let mut files = Vec::new();
    if !d.imu.is_empty() {
        let mut w = open(dir, "imu.csv", &mut files)?;
        writeln!(
            w,
            "t_us,t_s,step_t_us,id,gyro_x_rps,gyro_y_rps,gyro_z_rps,accel_x_mps2,accel_y_mps2,accel_z_mps2,temp_c,gyro_clipped,accel_clipped"
        )?;
        for (st, i) in &d.imu {
            writeln!(
                w,
                "{},{:.6},{},{},{},{},{},{},{},{},{},{},{}",
                i.t.as_micros(),
                secs(i.t, t0),
                st.as_micros(),
                i.id.0,
                i.gyro_rps.x,
                i.gyro_rps.y,
                i.gyro_rps.z,
                i.accel_mps2.x,
                i.accel_mps2.y,
                i.accel_mps2.z,
                i.temp_c,
                u8::from(i.gyro_clipped),
                u8::from(i.accel_clipped)
            )?;
        }
        w.flush()?;
    }
    if !d.baro.is_empty() {
        let mut w = open(dir, "baro.csv", &mut files)?;
        writeln!(w, "t_us,t_s,id,pressure_pa,temp_c")?;
        for b in &d.baro {
            writeln!(
                w,
                "{},{:.6},{},{},{}",
                b.t.as_micros(),
                secs(b.t, t0),
                b.id.0,
                b.pressure_pa,
                b.temp_c
            )?;
        }
        w.flush()?;
    }
    if !d.battery.is_empty() {
        let mut w = open(dir, "battery.csv", &mut files)?;
        writeln!(w, "t_us,t_s,id,voltage_v,current_a")?;
        for b in &d.battery {
            writeln!(
                w,
                "{},{:.6},{},{},{}",
                b.t.as_micros(),
                secs(b.t, t0),
                b.id.0,
                b.voltage_v,
                b.current_a.map(|a| a.to_string()).unwrap_or_default()
            )?;
        }
        w.flush()?;
    }
    if !d.esc_rpm.is_empty() {
        // Electrical rpm as the ESC reported it and motor rpm with the
        // header's MOT_POLES; empty: no valid reply from that output.
        let poles = d.headers.first().map_or(14, |h| {
            u8::try_from(h.params.outputs.mot_poles).unwrap_or(14)
        });
        let mut w = open(dir, "esc_rpm.csv", &mut files)?;
        write!(w, "t_us,t_s,outputs")?;
        for k in 1..=core_types::MAX_ESC_OUTPUTS {
            write!(w, ",erpm_{k}")?;
        }
        for k in 1..=core_types::MAX_ESC_OUTPUTS {
            write!(w, ",rpm_{k}")?;
        }
        writeln!(w)?;
        for e in &d.esc_rpm {
            write!(w, "{},{:.6},{}", e.t.as_micros(), secs(e.t, t0), e.n)?;
            for k in 0..core_types::MAX_ESC_OUTPUTS {
                write!(w, ",{}", opt(e.erpm(k)))?;
            }
            for k in 0..core_types::MAX_ESC_OUTPUTS {
                write!(
                    w,
                    ",{}",
                    opt(e.erpm(k).map(|r| core_types::mechanical_rpm(r, poles)))
                )?;
            }
            writeln!(w)?;
        }
        w.flush()?;
    }
    if !d.mag.is_empty() {
        let mut w = open(dir, "mag.csv", &mut files)?;
        writeln!(w, "t_us,t_s,id,field_x_gauss,field_y_gauss,field_z_gauss")?;
        for m in &d.mag {
            writeln!(
                w,
                "{},{:.6},{},{},{},{}",
                m.t.as_micros(),
                secs(m.t, t0),
                m.id.0,
                m.field_gauss.x,
                m.field_gauss.y,
                m.field_gauss.z
            )?;
        }
        w.flush()?;
    }
    if !d.gnss.is_empty() {
        let mut w = open(dir, "gnss.csv", &mut files)?;
        writeln!(
            w,
            "t_us,t_s,id,fix,lat_1e7,lon_1e7,alt_mm,vel_n_mps,vel_e_mps,vel_d_mps,h_acc_m,v_acc_m,satellites"
        )?;
        for g in &d.gnss {
            writeln!(
                w,
                "{},{:.6},{},{:?},{},{},{},{},{},{},{},{},{}",
                g.t.as_micros(),
                secs(g.t, t0),
                g.id.0,
                g.fix_type,
                g.lat_1e7,
                g.lon_1e7,
                g.alt_mm,
                g.vel_ned_mps.x,
                g.vel_ned_mps.y,
                g.vel_ned_mps.z,
                g.h_acc_m,
                g.v_acc_m,
                g.satellites
            )?;
        }
        w.flush()?;
    }
    if !d.rc.is_empty() {
        let mut w = open(dir, "rc.csv", &mut files)?;
        let mut head = String::from("t_us,t_s,channel_count");
        for k in 1..=core_types::MAX_RC_CHANNELS {
            let _ = write!(head, ",ch{k}");
        }
        head.push_str(",rssi_dbm,lq_percent,failsafe,lost_frames");
        writeln!(w, "{head}")?;
        for r in &d.rc {
            let mut line = format!(
                "{},{:.6},{}",
                r.t.as_micros(),
                secs(r.t, t0),
                r.channel_count
            );
            for ch in r.channels {
                let _ = write!(line, ",{ch}");
            }
            let _ = write!(
                line,
                ",{},{},{},{}",
                opt(r.link.rssi_dbm),
                opt(r.link.lq_percent),
                u8::from(r.link.failsafe),
                r.link.lost_frames
            );
            writeln!(w, "{line}")?;
        }
        w.flush()?;
    }
    if !d.outputs.is_empty() {
        let motors = d
            .outputs
            .iter()
            .map(|o| usize::from(o.actuators.motor_count))
            .max()
            .unwrap_or(0)
            .min(core_types::MAX_MOTORS);
        let mut w = open(dir, "outputs.csv", &mut files)?;
        let mut head = String::from("t_us,t_s,mode,control_mode,armed,motor_count");
        for k in 1..=motors {
            let _ = write!(head, ",motor{k}");
        }
        head.push_str(
            ",roll_rad,pitch_rad,yaw_rad,rate_x_rps,rate_y_rps,rate_z_rps,\
             pos_n_m,pos_e_m,pos_d_m,vel_n_mps,vel_e_mps,vel_d_mps,\
             torque_x_nm,torque_y_nm,torque_z_nm,force_z_n,saturated,step_us,rate_sp_x_rps,rate_sp_y_rps,rate_sp_z_rps,height_m",
        );
        writeln!(w, "{head}")?;
        for o in &d.outputs {
            let st = &o.state;
            let mut line = format!(
                "{},{:.6},{:?},{:?},{},{}",
                st.t.as_micros(),
                secs(st.t, t0),
                o.mode,
                o.control_mode,
                u8::from(o.is_armed()),
                o.actuators.motor_count
            );
            for m in &o.actuators.motors[..motors] {
                let _ = write!(line, ",{m}");
            }
            let e = st.att.to_euler();
            let _ = write!(
                line,
                ",{},{},{},{},{},{},{},{},{},{},{},{},{},{},{},{},{},{},{},{},{},{}",
                e.x,
                e.y,
                e.z,
                st.gyro_rps.x,
                st.gyro_rps.y,
                st.gyro_rps.z,
                st.pos_ned_m.x,
                st.pos_ned_m.y,
                st.pos_ned_m.z,
                st.vel_ned_mps.x,
                st.vel_ned_mps.y,
                st.vel_ned_mps.z,
                o.demanded_wrench.torque_nm.x,
                o.demanded_wrench.torque_nm.y,
                o.demanded_wrench.torque_nm.z,
                o.demanded_wrench.force_n.z,
                u8::from(o.actuators.saturation.any()),
                opt(o.step_duration.map(|d| d.as_micros())),
                o.rate_sp_rps.x,
                o.rate_sp_rps.y,
                o.rate_sp_rps.z,
                o.height_m
            );
            writeln!(w, "{line}")?;
        }
        w.flush()?;
    }
    write_nn_csv(d, dir, &mut files)?;
    let mut w = open(dir, "events.csv", &mut files)?;
    writeln!(w, "t_us,t_s,kind,detail")?;
    for e in &d.events {
        writeln!(
            w,
            "{},{:.6},{},\"{}\"",
            e.t.as_micros(),
            secs(e.t, t0),
            e.kind,
            e.detail.replace('"', "'")
        )?;
    }
    w.flush()?;
    Ok(files)
}

/// The neural-network door's files (ADR-0054), only when the log has
/// them: `nn_result.csv` (each result a step took) and `nn_ports.csv`
/// (each port's status on every step where one was not off).
fn write_nn_csv(d: &Decoded, dir: &Path, files: &mut Vec<PathBuf>) -> io::Result<()> {
    use core_types::nn::{NN_OUT_MAX, NnPort, NnPortStatus};
    let t0 = d.t0();
    if !d.nn_results.is_empty() {
        let mut w = open(dir, "nn_result.csv", files)?;
        let mut head = String::from("t_us,t_s,port,len,seq,model_hash,ood");
        for k in 0..NN_OUT_MAX {
            let _ = write!(head, ",y{k}");
        }
        writeln!(w, "{head}")?;
        for (t, r) in &d.nn_results {
            let mut line = format!(
                "{},{:.6},{},{},{},{:#010x},{}",
                t.as_micros(),
                secs(*t, t0),
                r.port,
                r.len,
                r.seq,
                r.model_hash,
                r.ood
            );
            for y in r.y {
                let _ = write!(line, ",{y}");
            }
            writeln!(w, "{line}")?;
        }
        w.flush()?;
    }
    let ports: Vec<&Outputs> = d
        .outputs
        .iter()
        .filter(|o| o.nn.iter().any(|p| *p != NnPortStatus::OFF))
        .collect();
    if !ports.is_empty() {
        let mut w = open(dir, "nn_ports.csv", files)?;
        writeln!(w, "t_us,t_s,port,state,events,blend,term0,term1,term2,age")?;
        for o in ports {
            for (p, st) in NnPort::ALL.iter().zip(o.nn.iter()) {
                writeln!(
                    w,
                    "{},{:.6},{:?},{:?},{},{},{},{},{},{}",
                    o.state.t.as_micros(),
                    secs(o.state.t, t0),
                    p,
                    st.state,
                    st.events,
                    st.blend,
                    st.term[0],
                    st.term[1],
                    st.term[2],
                    st.age
                )?;
            }
        }
        w.flush()?;
    }
    Ok(())
}
