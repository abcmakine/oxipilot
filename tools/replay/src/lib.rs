// SPDX-License-Identifier: GPL-3.0-or-later
//! Girdi-tam logu çekirdekte yeniden koşturur (ADR-0006).
//!
//! Başlıktan `Autopilot` aynı yapılandırmayla kurulur, her adım kaydı
//! `step()`'e verilir ve üretilen `Outputs`, logdaki `Outputs` kaydıyla
//! karşılaştırılır. Fark varsa ya çekirdek değişmiştir (regresyon) ya da
//! davranış deterministik değildir; ikisi de raporlanması gereken durumdur.
//!
//! # Karşılaştırma
//!
//! ADR-0006 gereği karşılaştırma **tolerans bantlıdır**: `f32` alanlar mutlak
//! toleransla, diğer her şey (mod, olaylar, bayraklar, tamsayılar) birebir
//! karşılaştırılır. İki tarafın da `NaN` olması eşitliktir.
//!
//! `step_duration` karşılaştırılmaz: onu çekirdek değil platform doldurur ve
//! ölçüm doğası gereği deterministik değildir.

use core_autopilot::{Autopilot, Config};
use core_types::{Outputs, Timestamp, Vec3};
use oxi_log::{DecodeError, Frames, LogHeader, LoggedStep, kind};

/// Ayrıntısı rapora yazılan en fazla fark sayısı (toplam ayrıca sayılır).
pub const MAX_REPORTED: usize = 20;

/// Varsayılan mutlak tolerans.
pub const DEFAULT_TOL: f32 = 1e-5;

/// Replay başlatılamadı.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum ReplayError {
    /// İlk geçerli kayıt başlık değil.
    NoHeader,
    /// Başlık çözülemedi (farklı şema sürümü dahil).
    BadHeader(DecodeError),
    /// The log was written with `LOG_MODE` 1 (normal): inputs are thinned,
    /// the core cannot be run again from it. Set `LOG_MODE` 2 for replay.
    NotReplayable,
}

/// Bir fark.
#[derive(Clone, PartialEq, Debug)]
pub struct Mismatch {
    /// Kaçıncı adım (0 tabanlı).
    pub step: u64,
    /// Adımın zamanı.
    pub t: Timestamp,
    /// Farklı çıkan alan.
    pub field: &'static str,
    /// Log / yeniden koşu değerleri.
    pub detail: String,
}

/// Replay sonucu.
#[derive(Clone, PartialEq, Debug)]
pub struct Report {
    /// Logun başlığı.
    pub header: LogHeader,
    /// Yeniden koşturulan adım sayısı.
    pub steps: u64,
    /// Karşılaştırılan `Outputs` kaydı sayısı.
    pub compared: u64,
    /// Toplam fark sayısı.
    pub mismatch_count: u64,
    /// İlk [`MAX_REPORTED`] farkın ayrıntısı.
    pub mismatches: Vec<Mismatch>,
    /// Bozuk veya yarım olduğu için atlanan bayt.
    pub skipped_bytes: usize,
    /// CRC'si geçerli ama yükü çözülemeyen kayıt.
    pub decode_errors: u64,
    /// Önünde adım kaydı olmayan `Outputs` kaydı.
    pub orphan_outputs: u64,
    /// Bu sürümün tanımadığı kayıt türü (ileri uyumluluk; atlanır).
    pub unknown_frames: u64,
}

impl Report {
    /// Log sağlam ve yeniden koşu birebir (tolerans içinde) aynı mı.
    #[must_use]
    pub const fn is_clean(&self) -> bool {
        self.mismatch_count == 0
            && self.skipped_bytes == 0
            && self.decode_errors == 0
            && self.orphan_outputs == 0
    }
}

/// Logu yeniden koşturur.
///
/// # Errors
///
/// Log geçerli bir başlıkla başlamıyorsa.
pub fn replay(log: &[u8], tol: f32) -> Result<Report, ReplayError> {
    let mut frames = Frames::new(log);
    let first = frames.next().ok_or(ReplayError::NoHeader)?;
    if first.kind != kind::HEADER {
        return Err(ReplayError::NoHeader);
    }
    let header = LogHeader::decode(first.payload).map_err(ReplayError::BadHeader)?;
    // Logs written before LOG_MODE existed have no such parameter: replay.
    if header
        .params
        .get(core_autopilot::params::LOG_MODE)
        .is_some_and(|v| v != core_types::ParamValue::I32(2))
    {
        return Err(ReplayError::NotReplayable);
    }
    let mut ap = Autopilot::new(Config {
        loop_rate_hz: header.loop_rate_hz,
        rng_seed: header.rng_seed,
        vehicle: header.vehicle,
        compliance: header.compliance,
        params: header.params,
        reset_cause: header.reset_cause,
        board_outputs: header.board_outputs,
        platform_fault: header.platform_fault,
    });

    let mut rep = Report {
        header,
        steps: 0,
        compared: 0,
        mismatch_count: 0,
        mismatches: Vec::new(),
        skipped_bytes: 0,
        decode_errors: 0,
        orphan_outputs: 0,
        unknown_frames: 0,
    };
    // Son yeniden koşulan adım: (indeks, zaman, çıktı). Bir `Outputs` kaydı
    // yalnızca hemen önündeki adımla eşleşir.
    let mut last: Option<(u64, Timestamp, Outputs)> = None;

    for f in frames.by_ref() {
        match f.kind {
            kind::STEP => match LoggedStep::decode(f.payload) {
                Ok(s) => {
                    let out = ap.step(s.t, &s.inputs());
                    last = Some((rep.steps, s.t, out));
                    rep.steps += 1;
                }
                Err(_) => {
                    // Atlanan bir adım sonraki her şeyi kaydırabilir; sayılır
                    // ve eşleştirme sıfırlanır.
                    rep.decode_errors += 1;
                    last = None;
                }
            },
            kind::BLOCK => match oxi_log::decode_block(f.payload) {
                Ok(steps) => {
                    for s in &steps {
                        let out = ap.step(s.t, &s.inputs());
                        last = Some((rep.steps, s.t, out));
                        rep.steps += 1;
                    }
                }
                Err(_) => {
                    rep.decode_errors += 1;
                    last = None;
                }
            },
            kind::OUTPUTS => match (decode_outputs(f.payload), last.take()) {
                (Err(_), _) => rep.decode_errors += 1,
                (Ok(_), None) => rep.orphan_outputs += 1,
                (Ok(logged), Some((step, t, actual))) => {
                    rep.compared += 1;
                    for (field, detail) in compare(&logged, &actual, tol) {
                        rep.mismatch_count += 1;
                        if rep.mismatches.len() < MAX_REPORTED {
                            rep.mismatches.push(Mismatch {
                                step,
                                t,
                                field,
                                detail,
                            });
                        }
                    }
                }
            },
            // Logun ortasında ikinci bir başlık veya yeni bir kayıt türü:
            // bu sürüm yorumlamaz, atlar.
            _ => rep.unknown_frames += 1,
        }
    }
    rep.skipped_bytes = frames.skipped();
    Ok(rep)
}

fn decode_outputs(p: &[u8]) -> Result<Outputs, DecodeError> {
    oxi_log::decode_outputs(p)
}

fn close(a: f32, b: f32, tol: f32) -> bool {
    (a.is_nan() && b.is_nan()) || (a - b).abs() <= tol
}

fn vclose(a: Vec3, b: Vec3, tol: f32) -> bool {
    close(a.x, b.x, tol) && close(a.y, b.y, tol) && close(a.z, b.z, tol)
}

/// `logged` (logdaki) ile `actual` (yeniden koşu) arasındaki farklar.
#[must_use]
pub fn compare(logged: &Outputs, actual: &Outputs, tol: f32) -> Vec<(&'static str, String)> {
    let mut d = Vec::new();
    let (l, a) = (logged, actual);

    macro_rules! exact {
        ($name:literal, $($f:tt)+) => {
            if l.$($f)+ != a.$($f)+ {
                d.push(($name, format!("{:?} / {:?}", l.$($f)+, a.$($f)+)));
            }
        };
    }
    macro_rules! vec3 {
        ($name:literal, $($f:tt)+) => {
            if !vclose(l.$($f)+, a.$($f)+, tol) {
                d.push(($name, format!("{:?} / {:?}", l.$($f)+, a.$($f)+)));
            }
        };
    }

    exact!("mode", mode);
    exact!("control_mode", control_mode);
    exact!("events", events);
    exact!("compliance", compliance);
    exact!("actuators.motor_count", actuators.motor_count);
    exact!("actuators.servo_count", actuators.servo_count);
    exact!("actuators.saturation", actuators.saturation);
    let motors_ok = l
        .actuators
        .motors
        .iter()
        .zip(&a.actuators.motors)
        .all(|(x, y)| close(*x, *y, tol));
    if !motors_ok {
        d.push((
            "actuators.motors",
            format!("{:?} / {:?}", l.actuators.motors, a.actuators.motors),
        ));
    }
    let servos_ok = l
        .actuators
        .servos
        .iter()
        .zip(&a.actuators.servos)
        .all(|(x, y)| close(*x, *y, tol));
    if !servos_ok {
        d.push((
            "actuators.servos",
            format!("{:?} / {:?}", l.actuators.servos, a.actuators.servos),
        ));
    }

    exact!("state.t", state.t);
    exact!("state.flags", state.flags);
    exact!("state.origin_lat_1e7", state.origin_lat_1e7);
    exact!("state.origin_lon_1e7", state.origin_lon_1e7);
    exact!("state.origin_alt_mm", state.origin_alt_mm);
    vec3!("state.pos_ned_m", state.pos_ned_m);
    vec3!("state.vel_ned_mps", state.vel_ned_mps);
    vec3!("state.gyro_rps", state.gyro_rps);
    vec3!("state.gyro_bias_rps", state.gyro_bias_rps);
    vec3!("state.accel_bias_mps2", state.accel_bias_mps2);
    vec3!("state.wind_ned_mps", state.wind_ned_mps);
    let (qa, qb) = (l.state.att, a.state.att);
    if !(close(qa.w, qb.w, tol)
        && close(qa.x, qb.x, tol)
        && close(qa.y, qb.y, tol)
        && close(qa.z, qb.z, tol))
    {
        d.push(("state.att", format!("{qa:?} / {qb:?}")));
    }
    vec3!("demanded_wrench.force_n", demanded_wrench.force_n);
    vec3!("demanded_wrench.torque_nm", demanded_wrench.torque_nm);
    d
}

#[cfg(test)]
mod tests;
