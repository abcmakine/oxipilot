// SPDX-License-Identifier: Apache-2.0
//! Dış simülatör köprü protokolü (`oxi-simlink`).
//!
//! Gazebo, JSBSim veya başka bir simülatörü otopilota bağlamak için tek ortak
//! sözleşme. Simülatör tarafında yalnızca ince bir adaptör yazılır; otopilot
//! tarafı (`sim-runner --external`) her simülatör için aynıdır ve aynı
//! `Autopilot::step()`'i, aynı girdi-tam logu kullanır.
//!
//! # Akış (lockstep)
//!
//! ```text
//! simülatör                               otopilot (UDP sunucusu)
//!   t_k sensörleri  ── SensorFrame(seq=k) ──▶  step(t_k)
//!                  ◀── ActuatorFrame(seq=k) ──
//!   komutu dt boyunca uygula, t_{k+1}'e ilerle
//! ```
//!
//! Zaman **yalnızca simülatörde** akar; otopilot gelen `t_us`'yi `step()`'e
//! verir. Simülatör yanıtı beklemeden ilerlemez; böylece koşu duvar saatinden
//! bağımsız ve tekrarlanabilirdir.
//!
//! # Çerçeveler ve birimler
//!
//! Dünya **NED** (kuzey, doğu, aşağı), gövde **FRD** (ileri, sağ, aşağı).
//! ENU/FLU kullanan simülatörler (Gazebo, ROS) dönüşümü adaptörde yapar. İvme
//! **özgül kuvvettir** (yer çekimi çıkarılmamış): yerde durağan
//! `(0, 0, -9.81)`.
//!
//! # Kodlama
//!
//! Sabit uzunluklu, little-endian, hizalama boşluğu yok. C/C++ tarafında
//! `memcpy` ile okunabilir; JSON veya protobuf bağımlılığı gerekmez. Her
//! çerçeve `MAGIC`, `VERSION` ve tür alanıyla başlar; sürüm uyuşmazlığı açık
//! hatadır.
#![no_std]
#![forbid(unsafe_code)]
#![deny(missing_docs)]

/// Çerçeve sihirli sayısı: `b"OXSL"` little-endian.
pub const MAGIC: u32 = u32::from_le_bytes(*b"OXSL");
/// Protokol sürümü.
pub const VERSION: u16 = 1;
/// Varsayılan otopilot UDP portu.
pub const DEFAULT_PORT: u16 = 9_002;

/// Çerçeve türleri.
pub mod kind {
    /// [`crate::SensorFrame`].
    pub const SENSOR: u16 = 1;
    /// [`crate::ActuatorFrame`].
    pub const ACTUATOR: u16 = 2;
}

/// [`SensorFrame::flags`] bitleri: bu çerçevede hangi ölçüm geçerli.
pub mod flag {
    /// IMU örneği var.
    pub const IMU: u32 = 1 << 0;
    /// Barometre örneği var.
    pub const BARO: u32 = 1 << 1;
    /// GNSS çözümü var.
    pub const GNSS: u32 = 1 << 2;
    /// Manyetometre örneği var.
    pub const MAG: u32 = 1 << 3;
    /// Gerçek durum (ground truth) alanları dolu.
    pub const TRUTH: u32 = 1 << 4;
}

/// Motor kanalı sayısı (çekirdeğin üst sınırıyla aynı).
pub const MAX_MOTORS: usize = 12;
/// Servo kanalı sayısı.
pub const MAX_SERVOS: usize = 8;

/// Çözme hatası.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Error {
    /// Uzunluk beklenenden farklı.
    BadLength,
    /// Sihirli sayı tutmuyor (başka bir protokolün paketi).
    BadMagic,
    /// Sürüm farklı.
    BadVersion(u16),
    /// Tür farklı.
    BadKind(u16),
    /// Sayaç kapasiteyi aşıyor veya sayı sonlu değil.
    BadValue,
}

/// Simülatörden otopilota: bir zaman adımının ölçümleri.
#[derive(Clone, Copy, PartialEq, Debug, Default)]
pub struct SensorFrame {
    /// Sıra numarası; yanıt aynı numarayı taşır.
    pub seq: u32,
    /// Simülasyon zamanı, µs (monoton).
    pub t_us: u64,
    /// Geçerli ölçümler ([`flag`]).
    pub flags: u32,
    /// Açısal hız, gövde FRD, rad/s.
    pub gyro_rps: [f32; 3],
    /// Özgül kuvvet, gövde FRD, m/s².
    pub accel_mps2: [f32; 3],
    /// Mutlak basınç, Pa.
    pub pressure_pa: f32,
    /// Sıcaklık, °C.
    pub temp_c: f32,
    /// Enlem, 1e-7 derece.
    pub lat_1e7: i32,
    /// Boylam, 1e-7 derece.
    pub lon_1e7: i32,
    /// Elipsoit üstü yükseklik, mm.
    pub alt_mm: i32,
    /// GNSS hızı, NED, m/s.
    pub gnss_vel_ned_mps: [f32; 3],
    /// Yatay / dikey konum ve hız doğruluğu: `[h_m, v_m, s_mps]`.
    pub gnss_acc: [f32; 3],
    /// Uydu sayısı.
    pub satellites: u8,
    /// Manyetik alan, gövde FRD, Gauss.
    pub field_gauss: [f32; 3],
    /// Gerçek konum, yerel NED, m (yalnızca log/test).
    pub truth_pos_ned_m: [f32; 3],
    /// Gerçek hız, NED, m/s.
    pub truth_vel_ned_mps: [f32; 3],
    /// Gerçek yönelim, gövdeden NED'e, `[w, x, y, z]`.
    pub truth_att: [f32; 4],
}

/// Otopilottan simülatöre: aktüatör komutları.
#[derive(Clone, Copy, PartialEq, Debug, Default)]
pub struct ActuatorFrame {
    /// Yanıtlanan [`SensorFrame::seq`].
    pub seq: u32,
    /// Yanıtlanan [`SensorFrame::t_us`].
    pub t_us: u64,
    /// Arm durumu: `false` iken simülatör motorları durdurmalıdır.
    pub armed: bool,
    /// Geçerli motor kanalı sayısı.
    pub motor_count: u8,
    /// Geçerli servo kanalı sayısı.
    pub servo_count: u8,
    /// Motor komutları, `[0, 1]`.
    pub motors: [f32; MAX_MOTORS],
    /// Servo komutları, `[-1, 1]`.
    pub servos: [f32; MAX_SERVOS],
}

/// [`SensorFrame`] kodlanmış uzunluğu, bayt.
pub const SENSOR_FRAME_LEN: usize = 24 + 24 + 8 + 40 + 12 + 40;
/// [`ActuatorFrame`] kodlanmış uzunluğu, bayt.
pub const ACTUATOR_FRAME_LEN: usize = 24 + 4 * MAX_MOTORS + 4 * MAX_SERVOS;

struct W<'a> {
    b: &'a mut [u8],
    i: usize,
}

impl W<'_> {
    fn put(&mut self, x: &[u8]) {
        self.b[self.i..self.i + x.len()].copy_from_slice(x);
        self.i += x.len();
    }
    fn f(&mut self, v: &[f32]) {
        for x in v {
            self.put(&x.to_le_bytes());
        }
    }
}

struct R<'a> {
    b: &'a [u8],
    i: usize,
}

impl R<'_> {
    fn take<const N: usize>(&mut self) -> [u8; N] {
        let mut a = [0u8; N];
        a.copy_from_slice(&self.b[self.i..self.i + N]);
        self.i += N;
        a
    }
    fn u8(&mut self) -> u8 {
        self.take::<1>()[0]
    }
    fn u16(&mut self) -> u16 {
        u16::from_le_bytes(self.take())
    }
    fn u32(&mut self) -> u32 {
        u32::from_le_bytes(self.take())
    }
    fn i32(&mut self) -> i32 {
        i32::from_le_bytes(self.take())
    }
    fn u64(&mut self) -> u64 {
        u64::from_le_bytes(self.take())
    }
    fn f<const N: usize>(&mut self) -> [f32; N] {
        let mut a = [0.0; N];
        for x in &mut a {
            *x = f32::from_le_bytes(self.take());
        }
        a
    }
}

/// Ortak başlık: magic, sürüm, tür, seq, t_us, 4 bayt türe özgü alan.
fn put_header(w: &mut W<'_>, kind: u16, seq: u32, t_us: u64) {
    w.put(&MAGIC.to_le_bytes());
    w.put(&VERSION.to_le_bytes());
    w.put(&kind.to_le_bytes());
    w.put(&seq.to_le_bytes());
    w.put(&t_us.to_le_bytes());
}

fn check_header(r: &mut R<'_>, want: u16) -> Result<(u32, u64), Error> {
    if r.u32() != MAGIC {
        return Err(Error::BadMagic);
    }
    let v = r.u16();
    if v != VERSION {
        return Err(Error::BadVersion(v));
    }
    let k = r.u16();
    if k != want {
        return Err(Error::BadKind(k));
    }
    Ok((r.u32(), r.u64()))
}

/// Paketin türü (çözmeden önce yönlendirmek için). Kısa veya yabancı pakette
/// `None`.
#[must_use]
pub fn peek_kind(b: &[u8]) -> Option<u16> {
    if b.len() < 8 || b[..4] != MAGIC.to_le_bytes() {
        return None;
    }
    Some(u16::from_le_bytes([b[6], b[7]]))
}

impl SensorFrame {
    /// Kodlar.
    #[must_use]
    pub fn encode(&self) -> [u8; SENSOR_FRAME_LEN] {
        let mut b = [0u8; SENSOR_FRAME_LEN];
        let mut w = W { b: &mut b, i: 0 };
        put_header(&mut w, kind::SENSOR, self.seq, self.t_us);
        w.put(&self.flags.to_le_bytes());
        w.f(&self.gyro_rps);
        w.f(&self.accel_mps2);
        w.f(&[self.pressure_pa, self.temp_c]);
        w.put(&self.lat_1e7.to_le_bytes());
        w.put(&self.lon_1e7.to_le_bytes());
        w.put(&self.alt_mm.to_le_bytes());
        w.f(&self.gnss_vel_ned_mps);
        w.f(&self.gnss_acc);
        w.put(&[self.satellites, 0, 0, 0]);
        w.f(&self.field_gauss);
        w.f(&self.truth_pos_ned_m);
        w.f(&self.truth_vel_ned_mps);
        w.f(&self.truth_att);
        debug_assert_eq!(w.i, SENSOR_FRAME_LEN);
        b
    }

    /// Çözer.
    ///
    /// # Errors
    ///
    /// Uzunluk, sihirli sayı, sürüm veya tür uyuşmazsa.
    pub fn decode(b: &[u8]) -> Result<Self, Error> {
        if b.len() != SENSOR_FRAME_LEN {
            return Err(Error::BadLength);
        }
        let mut r = R { b, i: 0 };
        let (seq, t_us) = check_header(&mut r, kind::SENSOR)?;
        let flags = r.u32();
        let gyro_rps = r.f();
        let accel_mps2 = r.f();
        let [pressure_pa, temp_c] = r.f();
        let lat_1e7 = r.i32();
        let lon_1e7 = r.i32();
        let alt_mm = r.i32();
        let gnss_vel_ned_mps = r.f();
        let gnss_acc = r.f();
        let [satellites, _, _, _] = r.take::<4>();
        Ok(Self {
            seq,
            t_us,
            flags,
            gyro_rps,
            accel_mps2,
            pressure_pa,
            temp_c,
            lat_1e7,
            lon_1e7,
            alt_mm,
            gnss_vel_ned_mps,
            gnss_acc,
            satellites,
            field_gauss: r.f(),
            truth_pos_ned_m: r.f(),
            truth_vel_ned_mps: r.f(),
            truth_att: r.f(),
        })
    }

    /// Bu çerçevede `f` ölçümü geçerli mi.
    #[must_use]
    pub const fn has(&self, f: u32) -> bool {
        self.flags & f != 0
    }
}

impl ActuatorFrame {
    /// Kodlar.
    #[must_use]
    pub fn encode(&self) -> [u8; ACTUATOR_FRAME_LEN] {
        let mut b = [0u8; ACTUATOR_FRAME_LEN];
        let mut w = W { b: &mut b, i: 0 };
        put_header(&mut w, kind::ACTUATOR, self.seq, self.t_us);
        w.put(&[u8::from(self.armed), self.motor_count, self.servo_count, 0]);
        w.f(&self.motors);
        w.f(&self.servos);
        debug_assert_eq!(w.i, ACTUATOR_FRAME_LEN);
        b
    }

    /// Çözer. Kanal sayısı kapasiteyi aşarsa veya bir komut sonlu değilse
    /// hata: simülatör belirsiz bir komutu motora uygulamamalı.
    ///
    /// # Errors
    ///
    /// Uzunluk, başlık veya değer geçersizse.
    pub fn decode(b: &[u8]) -> Result<Self, Error> {
        if b.len() != ACTUATOR_FRAME_LEN {
            return Err(Error::BadLength);
        }
        let mut r = R { b, i: 0 };
        let (seq, t_us) = check_header(&mut r, kind::ACTUATOR)?;
        let armed = r.u8() != 0;
        let motor_count = r.u8();
        let servo_count = r.u8();
        let _ = r.u8();
        let motors: [f32; MAX_MOTORS] = r.f();
        let servos: [f32; MAX_SERVOS] = r.f();
        let finite = motors.iter().chain(&servos).all(|v| v.is_finite());
        if usize::from(motor_count) > MAX_MOTORS || usize::from(servo_count) > MAX_SERVOS || !finite
        {
            return Err(Error::BadValue);
        }
        Ok(Self {
            seq,
            t_us,
            armed,
            motor_count,
            servo_count,
            motors,
            servos,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn ornek_sensor() -> SensorFrame {
        SensorFrame {
            seq: 7,
            t_us: 1_234_567,
            flags: flag::IMU | flag::GNSS | flag::TRUTH,
            gyro_rps: [0.1, -0.2, 0.3],
            accel_mps2: [0.0, 0.0, -9.81],
            pressure_pa: 101_000.0,
            temp_c: 20.0,
            lat_1e7: 410_000_000,
            lon_1e7: -290_000_000,
            alt_mm: 150_000,
            gnss_vel_ned_mps: [1.0, 2.0, -0.5],
            gnss_acc: [0.5, 0.8, 0.1],
            satellites: 14,
            field_gauss: [0.2, 0.0, 0.4],
            truth_pos_ned_m: [1.0, 2.0, -3.0],
            truth_vel_ned_mps: [0.1, 0.2, 0.3],
            truth_att: [1.0, 0.0, 0.0, 0.0],
        }
    }

    #[test]
    fn sensor_cercevesi_gidip_gelir() {
        let f = ornek_sensor();
        let b = f.encode();
        assert_eq!(b.len(), SENSOR_FRAME_LEN);
        assert_eq!(peek_kind(&b), Some(kind::SENSOR));
        assert_eq!(SensorFrame::decode(&b), Ok(f));
        assert!(f.has(flag::GNSS) && !f.has(flag::BARO));
    }

    #[test]
    fn aktuator_cercevesi_gidip_gelir() {
        let mut f = ActuatorFrame {
            seq: 7,
            t_us: 1_234_567,
            armed: true,
            motor_count: 4,
            servo_count: 0,
            ..ActuatorFrame::default()
        };
        f.motors[..4].copy_from_slice(&[0.1, 0.2, 0.3, 0.4]);
        let b = f.encode();
        assert_eq!(peek_kind(&b), Some(kind::ACTUATOR));
        assert_eq!(ActuatorFrame::decode(&b), Ok(f));
    }

    #[test]
    fn yabanci_ve_bozuk_paketler_reddedilir() {
        let mut b = ornek_sensor().encode();
        assert_eq!(SensorFrame::decode(&b[..10]), Err(Error::BadLength));
        assert_eq!(ActuatorFrame::decode(&b), Err(Error::BadLength));
        b[4] = 9; // sürüm
        assert_eq!(SensorFrame::decode(&b), Err(Error::BadVersion(9)));
        b[0] = 0;
        assert_eq!(SensorFrame::decode(&b), Err(Error::BadMagic));
        assert_eq!(peek_kind(&b), None);
    }

    #[test]
    fn sonlu_olmayan_komut_motora_gitmez() {
        let mut f = ActuatorFrame {
            motor_count: 4,
            ..ActuatorFrame::default()
        };
        f.motors[2] = f32::NAN;
        assert_eq!(ActuatorFrame::decode(&f.encode()), Err(Error::BadValue));
        let f = ActuatorFrame {
            motor_count: 13,
            ..ActuatorFrame::default()
        };
        assert_eq!(ActuatorFrame::decode(&f.encode()), Err(Error::BadValue));
    }
}
