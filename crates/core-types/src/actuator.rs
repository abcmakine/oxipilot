// SPDX-License-Identifier: GPL-3.0-or-later
//! Aktüatör komutları ve doyum bayrakları.

use crate::limits::{MAX_MOTORS, MAX_SERVOS};

/// Doyum bilgisi.
///
/// Tahsis (allocation) katmanı istenen kuvveti üretemediğinde bunu **sessizce
/// kırpmaz**, hangi eksende ne kadar yetersiz kaldığını bildirir. INDI
/// kontrolcüsü bu bilgiyi integrator windup'ını önlemek için kullanır; doyum
/// bilgisi kaybolursa araç doyumdan çıktığında sert bir sıçrama yapar.
#[derive(Clone, Copy, PartialEq, Debug, Default)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct SaturationFlags {
    /// Yuvarlanma momenti doyumda.
    pub roll: bool,
    /// Yükseliş momenti doyumda.
    pub pitch: bool,
    /// Sapma momenti doyumda.
    pub yaw: bool,
    /// İtki (dikey kuvvet) üst sınırda.
    pub thrust_upper: bool,
    /// İtki alt sınırda.
    pub thrust_lower: bool,
}

impl SaturationFlags {
    /// Herhangi bir eksende doyum var mı.
    #[must_use]
    pub fn any(self) -> bool {
        self.roll || self.pitch || self.yaw || self.thrust_upper || self.thrust_lower
    }

    /// Moment eksenlerinden birinde doyum var mı.
    ///
    /// Moment doyumu yönelim kontrolünü doğrudan etkiler; itki doyumu ise
    /// yalnızca yükseklik kontrolünü etkiler. İkisi ayrı ele alınır çünkü
    /// öncelik sırası farklıdır: moment daima itkiden önce gelir.
    #[must_use]
    pub fn any_torque(self) -> bool {
        self.roll || self.pitch || self.yaw
    }
}

/// Aktüatörlere yazılacak komut kümesi.
///
/// Motor kanalları `[0, 1]`, servo kanalları `[-1, 1]` aralığındadır. Protokole
/// çevirme (DShot, PWM, OneShot) sürücü katmanının işidir: çekirdek fiziksel
/// protokolü bilmez.
#[derive(Clone, Copy, PartialEq, Debug)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct ActuatorSet {
    /// Motor komutları, `[0, 1]`.
    pub motors: [f32; MAX_MOTORS],
    /// Servo komutları, `[-1, 1]`.
    pub servos: [f32; MAX_SERVOS],
    /// Gerçekten kullanılan motor sayısı.
    pub motor_count: u8,
    /// Gerçekten kullanılan servo sayısı.
    pub servo_count: u8,
    /// Tahsis sırasında oluşan doyum.
    pub saturation: SaturationFlags,
}

impl Default for ActuatorSet {
    fn default() -> Self {
        Self::disarmed()
    }
}

impl ActuatorSet {
    /// Tüm motorlar durur, servolar nötr.
    ///
    /// Bu, disarm ve failsafe için **hava aracı** varsayılanıdır. Sabit kanat ve
    /// kara/deniz araçlarında güvenli durum farklıdır (örn. rover için fren,
    /// sabit kanat için belirli bir kumanda yüzeyi konumu); onu araç eklentisi
    /// `safe_state()` ile tanımlar.
    #[must_use]
    pub const fn disarmed() -> Self {
        Self {
            motors: [0.0; MAX_MOTORS],
            servos: [0.0; MAX_SERVOS],
            motor_count: 0,
            servo_count: 0,
            saturation: SaturationFlags {
                roll: false,
                pitch: false,
                yaw: false,
                thrust_upper: false,
                thrust_lower: false,
            },
        }
    }

    /// Bir motor komutunu güvenli şekilde yazar (sınır dışı indeks yok sayılır).
    pub fn set_motor(&mut self, idx: usize, value: f32) {
        if idx < MAX_MOTORS {
            self.motors[idx] = clamp(value, 0.0, 1.0);
            if idx >= self.motor_count as usize {
                // MAX_MOTORS < 255 olduğu için doyum pratikte imkânsız; yine de
                // panik yolu bırakılmaz.
                self.motor_count = u8::try_from(idx + 1).unwrap_or(u8::MAX);
            }
        }
    }

    /// Bir servo komutunu güvenli şekilde yazar.
    pub fn set_servo(&mut self, idx: usize, value: f32) {
        if idx < MAX_SERVOS {
            self.servos[idx] = clamp(value, -1.0, 1.0);
            if idx >= self.servo_count as usize {
                self.servo_count = u8::try_from(idx + 1).unwrap_or(u8::MAX);
            }
        }
    }

    /// Tüm değerleri geçerli aralığa kırpar ve `NaN` değerleri güvenli tarafa
    /// çeker.
    ///
    /// `step()` çıkışında koşulsuz uygulanır: bir `NaN` motor komutunun ESC'ye
    /// ulaşması, ESC'nin nasıl davranacağının tanımsız olduğu bir durumdur ve
    /// asla olmamalıdır.
    pub fn sanitize(&mut self) {
        for m in &mut self.motors {
            *m = if m.is_nan() { 0.0 } else { clamp(*m, 0.0, 1.0) };
        }
        for s in &mut self.servos {
            *s = if s.is_nan() {
                0.0
            } else {
                clamp(*s, -1.0, 1.0)
            };
        }
    }

    /// Kullanılan motor komutları dilimi.
    #[must_use]
    pub fn active_motors(&self) -> &[f32] {
        let n = (self.motor_count as usize).min(MAX_MOTORS);
        &self.motors[..n]
    }

    /// Kullanılan servo komutları dilimi.
    #[must_use]
    pub fn active_servos(&self) -> &[f32] {
        let n = (self.servo_count as usize).min(MAX_SERVOS);
        &self.servos[..n]
    }
}

/// Kırpma yardımcısı. `f32::clamp` panik davranışı `NaN` içeren girdilerde
/// tanımsız olduğu için elle yazılır.
fn clamp(v: f32, lo: f32, hi: f32) -> f32 {
    if v < lo {
        lo
    } else if v > hi {
        hi
    } else {
        v
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn disarm_her_seyi_sifirlar() {
        let a = ActuatorSet::disarmed();
        assert!(a.motors.iter().all(|m| *m == 0.0));
        assert!(a.servos.iter().all(|s| *s == 0.0));
        assert_eq!(a.motor_count, 0);
        assert!(!a.saturation.any());
    }

    #[test]
    fn motor_araligi_kirpilir() {
        let mut a = ActuatorSet::disarmed();
        a.set_motor(0, 1.7);
        a.set_motor(1, -0.4);
        assert_eq!(a.motors[0], 1.0);
        assert_eq!(a.motors[1], 0.0);
        assert_eq!(a.motor_count, 2);
    }

    #[test]
    fn servo_negatif_olabilir() {
        let mut a = ActuatorSet::disarmed();
        a.set_servo(0, -2.0);
        assert_eq!(a.servos[0], -1.0);
        a.set_servo(1, 0.35);
        assert_eq!(a.servos[1], 0.35);
        assert_eq!(a.servo_count, 2);
    }

    #[test]
    fn sinir_disi_indeks_panik_etmez() {
        let mut a = ActuatorSet::disarmed();
        a.set_motor(MAX_MOTORS + 3, 0.5);
        a.set_servo(MAX_SERVOS + 1, 0.5);
        assert_eq!(a.motor_count, 0);
        assert_eq!(a.servo_count, 0);
    }

    #[test]
    fn nan_esc_ye_ulasmaz() {
        let mut a = ActuatorSet::disarmed();
        a.motors[0] = f32::NAN;
        a.servos[0] = f32::NAN;
        a.motors[1] = 5.0;
        a.sanitize();
        assert_eq!(a.motors[0], 0.0);
        assert_eq!(a.servos[0], 0.0);
        assert_eq!(a.motors[1], 1.0);
    }

    #[test]
    fn moment_doyumu_itkiden_ayri() {
        let s = SaturationFlags {
            thrust_upper: true,
            ..SaturationFlags::default()
        };
        assert!(s.any());
        assert!(!s.any_torque());
    }

    #[test]
    fn aktif_dilimler() {
        let mut a = ActuatorSet::disarmed();
        a.set_motor(3, 0.5);
        assert_eq!(a.active_motors().len(), 4);
        assert_eq!(a.active_servos().len(), 0);
    }
}
