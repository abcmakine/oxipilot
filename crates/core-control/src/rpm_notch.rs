// SPDX-License-Identifier: BSD-3-Clause
//! RPM notch: notches on the gyro that follow each motor's speed (B11).
//!
//! A motor shakes the frame at its rotation frequency and at whole
//! multiples of it (the harmonics). With bidirectional DShot (`MOT_BIDIR`,
//! ADR-0025) every ESC reports its speed, so the gyro can be cleaned with
//! a narrow notch at exactly those frequencies instead of a lower, slower
//! low-pass. PX4 does the same with its ESC-RPM dynamic notch
//! (`IMU_GYRO_DNF_EN` bit 0, `IMU_GYRO_DNF_HMC`, `IMU_GYRO_DNF_MIN`,
//! `IMU_GYRO_DNF_BW`; behaviour and default numbers, clean-room log
//! 2026-11-29), in our own code.
//!
//! For motor `k` with an electrical rpm `e` and `MOT_POLES` poles the
//! rotor turns at `f = e / (poles / 2) / 60` Hz; harmonic `h` (1..=
//! `GYRO_RPM_HMC`) is notched at `h · f` with a fixed bandwidth
//! [`NOTCH_BW_HZ`]. The notches run in series on the three axes, after
//! the main low-pass (`GYRO_LPF_HZ`; ADR-0021's order, the filters being
//! linear the order does not change the result): the rate loop's P and D
//! both see the cleaned gyro.
//!
//! A notch is **bypassed** (its input passes unchanged, nothing fails):
//! - `GYRO_RPM_EN` is 0 (the default);
//! - its motor has not given a valid reply for [`RPM_TIMEOUT_US`];
//! - its frequency is below `GYRO_RPM_MIN` (a stopped or idling motor)
//!   or above [`MAX_FRACTION`] of the sample rate (too close to Nyquist).
//!
//! A notch that becomes active again starts from its input (its state is
//! settled to it), so switching it in and out does not kick the gyro.
//!
//! No allocation: a fixed bank of [`MOTORS_MAX`] × [`HARMONICS_MAX`]
//! notches, each with its own state per axis.

use core_types::{EscRpmSample, MAX_ESC_OUTPUTS, Timestamp, Vec3};

/// Most motors the bank follows (every output an ESC sample can carry).
pub const MOTORS_MAX: usize = MAX_ESC_OUTPUTS;

/// Most harmonics per motor (`GYRO_RPM_HMC`'s top; PX4 allows 7, three
/// carry almost all of a propeller's vibration and keep the step's cost
/// bounded: 8 motors × 3 harmonics × 3 axes).
pub const HARMONICS_MAX: usize = 3;

/// Bandwidth of each notch, Hz (PX4 `IMU_GYRO_DNF_BW` and its default).
pub const NOTCH_BW_HZ: f32 = 15.0;

/// A motor whose last valid reply is older than this, µs, has its notches
/// bypassed. PX4 waits 3 s; a notch left at a speed the motor no longer
/// turns at only adds phase lag, so ours gives up after 100 ms.
pub const RPM_TIMEOUT_US: u64 = 100_000;

/// Highest notch frequency as a fraction of the sample rate: a notch close
/// to Nyquist (0.5) degenerates, so it is bypassed above 0.45.
pub const MAX_FRACTION: f32 = 0.45;

/// The notch bank's settings, read from the parameters each step.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct RpmNotchConfig {
    /// `GYRO_RPM_EN`: the bank runs at all.
    pub enabled: bool,
    /// `GYRO_RPM_HMC`: harmonics per motor, clamped to 1..=[`HARMONICS_MAX`].
    pub harmonics: u8,
    /// `GYRO_RPM_MIN`: lowest notch frequency, Hz; below it a notch is
    /// bypassed.
    pub min_hz: f32,
    /// `MOT_POLES`: magnet poles of the motors (pole pairs = poles / 2).
    pub poles: u8,
}

impl RpmNotchConfig {
    /// The bank off (the default parameters).
    pub const OFF: Self = Self {
        enabled: false,
        harmonics: 3,
        min_hz: 25.0,
        poles: 14,
    };
}

/// One second-order notch on three axes (direct form I: its state is the
/// last two inputs and outputs, so a coefficient change between samples
/// does not disturb it).
#[derive(Clone, Copy, PartialEq, Debug)]
struct Notch {
    /// `b0 = b2` of the normalised notch.
    b0: f32,
    /// `b1 = a1 = −2 cos ω · b0`.
    b1: f32,
    /// `a2 = (1 − α) · b0`.
    a2: f32,
    /// Running: the coefficients are valid and the state follows them.
    active: bool,
    /// Settle the state to the next input before filtering it.
    settle: bool,
    x1: Vec3,
    x2: Vec3,
    y1: Vec3,
    y2: Vec3,
}

impl Notch {
    const OFF: Self = Self {
        b0: 1.0,
        b1: 0.0,
        a2: 0.0,
        active: false,
        settle: true,
        x1: Vec3::ZERO,
        x2: Vec3::ZERO,
        y1: Vec3::ZERO,
        y2: Vec3::ZERO,
    };

    /// Sets the notch from `cos ω` of its frequency (ω = 2π · hz / sample
    /// rate) and `α = sin ω / (2 Q)`, `Q = hz / bandwidth`; `on` false
    /// bypasses it.
    fn set(&mut self, on: bool, cos_w: f32, alpha: f32) {
        if !on {
            self.active = false;
            return;
        }
        let b0 = 1.0 / (1.0 + alpha);
        let (b1, a2) = (-2.0 * cos_w * b0, (1.0 - alpha) * b0);
        if !(b0.is_finite() && b1.is_finite() && a2.is_finite()) {
            self.active = false;
            return;
        }
        if !self.active {
            self.settle = true;
        }
        self.b0 = b0;
        self.b1 = b1;
        self.a2 = a2;
        self.active = true;
    }

    fn apply(&mut self, x: Vec3) -> Vec3 {
        if !self.active {
            return x;
        }
        if self.settle {
            self.settle = false;
            self.x1 = x;
            self.x2 = x;
            self.y1 = x;
            self.y2 = x;
        }
        let y = (x + self.x2) * self.b0 + (self.x1 - self.y1) * self.b1 - self.y2 * self.a2;
        self.x2 = self.x1;
        self.x1 = x;
        self.y2 = self.y1;
        self.y1 = y;
        y
    }
}

/// The bank of motor-following notches on the gyro.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct RpmNotch {
    /// Sample rate the notches run at (the control loop's), Hz.
    sample_hz: f32,
    /// Per motor: its notches, harmonic 1 first.
    notch: [[Notch; HARMONICS_MAX]; MOTORS_MAX],
    /// Per motor: the time of its last valid reply.
    seen: [Option<Timestamp>; MOTORS_MAX],
    /// Motor rows holding an active notch: rows past it are skipped, and
    /// with none active the bank costs one test.
    rows: usize,
}

impl RpmNotch {
    /// A bank running at `sample_hz`, every notch bypassed.
    #[must_use]
    pub const fn new(sample_hz: f32) -> Self {
        Self {
            sample_hz,
            notch: [[Notch::OFF; HARMONICS_MAX]; MOTORS_MAX],
            seen: [None; MOTORS_MAX],
            rows: 0,
        }
    }

    /// Number of notches running now (diagnostics and tests).
    #[must_use]
    pub fn active(&self) -> usize {
        self.notch.iter().flatten().filter(|n| n.active).count()
    }

    /// Settles every notch to its next input (with the low-pass, at arming).
    pub fn reset(&mut self) {
        for n in self.notch.iter_mut().flatten() {
            n.settle = true;
        }
    }

    /// Follows the ESC replies that came this step (`samples`, time order:
    /// the last one counts) and drops motors that went quiet.
    pub fn update(&mut self, t: Timestamp, samples: &[EscRpmSample], cfg: &RpmNotchConfig) {
        let pairs = f32::from(cfg.poles / 2);
        let usable = cfg.enabled && pairs > 0.0 && self.sample_hz > 0.0;
        let h_n = usize::from(cfg.harmonics.max(1)).min(HARMONICS_MAX);
        let f_max = MAX_FRACTION * self.sample_hz;
        let last = samples.last();
        if !usable {
            // Off (the default): one pass to switch every notch out.
            if self.rows != 0 {
                for n in self.notch.iter_mut().flatten() {
                    n.active = false;
                }
                self.rows = 0;
            }
            return;
        }
        self.rows = 0;
        for k in 0..MOTORS_MAX {
            let erpm = last.and_then(|s| s.erpm(k));
            if erpm.is_some() {
                self.seen[k] = Some(t);
            }
            let fresh = self.seen[k]
                .is_some_and(|s| t >= s && t.as_micros() - s.as_micros() <= RPM_TIMEOUT_US);
            let Some(notches) = self.notch.get_mut(k) else {
                continue;
            };
            if !fresh {
                for n in notches.iter_mut() {
                    n.active = false;
                }
                continue;
            }
            // No new reply this step: the notches keep their frequency.
            let Some(e) = erpm else {
                if notches.iter().any(|n| n.active) {
                    self.rows = k + 1;
                }
                continue;
            };
            #[allow(clippy::cast_precision_loss)] // eRPM < 2^24: exact
            let f1 = e as f32 / pairs / 60.0;
            let w = 2.0 * core::f32::consts::PI * f1 / self.sample_hz;
            let (s1, c1) = libm::sincosf(w);
            // α of harmonic h is sin(h ω) · bandwidth / (2 h f1).
            let k_bw = if f1 > 0.0 {
                0.5 * NOTCH_BW_HZ / f1
            } else {
                0.0
            };
            let (mut s, mut c) = (s1, c1);
            for (h, n) in notches.iter_mut().enumerate() {
                let (hz, inv_h) = match h {
                    0 => (f1, 1.0),
                    1 => (2.0 * f1, 0.5),
                    _ => (3.0 * f1, 1.0 / 3.0),
                };
                let on = h < h_n && hz >= cfg.min_hz && hz <= f_max;
                n.set(on, c, s * k_bw * inv_h);
                if n.active {
                    self.rows = k + 1;
                }
                // cos and sin of the next harmonic, (h + 2) ω.
                (s, c) = (s * c1 + c * s1, c * c1 - s * s1);
            }
        }
    }

    /// Filters one gyro sample through every active notch.
    pub fn apply(&mut self, x: Vec3) -> Vec3 {
        if self.rows == 0 {
            return x;
        }
        let mut v = x;
        for notches in self.notch.iter_mut().take(self.rows) {
            for n in notches.iter_mut() {
                v = n.apply(v);
            }
        }
        if !v.is_finite() {
            // A NaN input or a blown state: pass the input, start again.
            self.reset();
            return x;
        }
        v
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const FS: f32 = 1000.0;
    const POLES: u8 = 14;

    fn on() -> RpmNotchConfig {
        RpmNotchConfig {
            enabled: true,
            harmonics: 3,
            min_hz: 25.0,
            poles: POLES,
        }
    }

    /// A sample with every one of `n` motors at rotor frequency `hz`.
    fn sample(t: Timestamp, n: u8, hz: f32) -> EscRpmSample {
        let erpm = hz * 60.0 * f32::from(POLES / 2);
        #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
        let period = (60_000_000.0 / erpm) as u16;
        let mut s = EscRpmSample {
            t,
            n,
            period_us: [0; MAX_ESC_OUTPUTS],
        };
        for p in s.period_us.iter_mut().take(usize::from(n)) {
            *p = period;
        }
        s
    }

    /// The rotor frequency a sample at `hz` really carries (the period is
    /// whole µs).
    fn carried_hz(hz: f32) -> f32 {
        let s = sample(Timestamp::ZERO, 1, hz);
        s.erpm(0).map_or(0.0, |e| e as f32) / f32::from(POLES / 2) / 60.0
    }

    /// Runs `secs` of a gyro carrying a tone at `tone_hz` (amplitude 1 on
    /// x, 0.5 on y) and a slow 2 Hz motion through the bank, feeding ESC
    /// samples at `rpm_hz` every step when `feed`; returns the RMS of the
    /// output's tone part over the last half (output minus the slow part).
    fn run(cfg: &RpmNotchConfig, feed: Option<f32>, tone_hz: f32, secs: f32) -> (f32, f32) {
        let mut bank = RpmNotch::new(FS);
        #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
        let steps = (secs * FS) as u64;
        let (mut err, mut tone, mut m) = (0.0, 0.0, 0.0);
        for i in 0..steps {
            let t = Timestamp::from_micros(i * 1000);
            #[allow(clippy::cast_precision_loss)]
            let ts = i as f32 / FS;
            let slow = 0.2 * libm::sinf(2.0 * core::f32::consts::PI * 2.0 * ts);
            let a = libm::sinf(2.0 * core::f32::consts::PI * tone_hz * ts);
            let x = Vec3::new(slow + a, slow + 0.5 * a, slow);
            let s = feed.map(|hz| sample(t, 4, hz));
            bank.update(t, s.as_slice(), cfg);
            let y = bank.apply(x);
            if i >= steps / 2 {
                let d = y.x - slow;
                err += d * d;
                tone += a * a;
                m += 1.0;
            }
        }
        (libm::sqrtf(err / m), libm::sqrtf(tone / m))
    }

    #[test]
    fn a_motor_tone_at_the_reported_rpm_is_attenuated() {
        // 150 Hz rotor (a 5-inch hover): the fundamental is notched.
        let f = carried_hz(150.0);
        let (out, tone) = run(&on(), Some(150.0), f, 2.0);
        assert!(out < 0.05 * tone, "out {out} tone {tone}");
        // Its second and third harmonics too.
        for h in [2.0, 3.0] {
            let fh = f * h;
            if fh <= MAX_FRACTION * FS {
                let (out, tone) = run(&on(), Some(150.0), fh, 2.0);
                assert!(out < 0.05 * tone, "h{h}: out {out} tone {tone}");
            }
        }
    }

    #[test]
    fn a_tone_away_from_the_motors_and_the_slow_motion_pass() {
        // 150 Hz rotor, tone at 40 Hz: well outside every notch.
        let (out, tone) = run(&on(), Some(150.0), 40.0, 2.0);
        assert!(out > 0.85 * tone, "out {out} tone {tone}");
    }

    #[test]
    fn with_no_rpm_the_gyro_is_unchanged() {
        let mut bank = RpmNotch::new(FS);
        for i in 0..500_u64 {
            let t = Timestamp::from_micros(i * 1000);
            bank.update(t, &[], &on());
            #[allow(clippy::cast_precision_loss)]
            let x = Vec3::new(i as f32, -0.5, 3.0);
            assert_eq!(bank.apply(x), x);
        }
        assert_eq!(bank.active(), 0);
    }

    #[test]
    fn off_by_default_leaves_the_gyro_untouched_even_with_rpm() {
        let f = carried_hz(150.0);
        let (out, tone) = run(&RpmNotchConfig::OFF, Some(150.0), f, 1.0);
        assert!((out - tone).abs() < 1e-4, "out {out} tone {tone}");
    }

    #[test]
    fn below_the_minimum_frequency_the_notch_is_bypassed() {
        let mut bank = RpmNotch::new(FS);
        let t = Timestamp::from_micros(1000);
        // 20 Hz rotor, GYRO_RPM_MIN 25: harmonic 1 out, 2 and 3 in.
        bank.update(t, &[sample(t, 4, 20.0)], &on());
        assert_eq!(bank.active(), 4 * 2);
        // A stopped motor: nothing.
        let mut s = sample(t, 4, 20.0);
        s.period_us = [core_types::ESC_PERIOD_STOPPED_US; MAX_ESC_OUTPUTS];
        bank.update(t, &[s], &on());
        assert_eq!(bank.active(), 0);
        let x = Vec3::new(1.0, 2.0, 3.0);
        assert_eq!(bank.apply(x), x);
    }

    #[test]
    fn harmonics_count_and_nyquist_limit_the_bank() {
        let mut bank = RpmNotch::new(FS);
        let t = Timestamp::from_micros(1000);
        let one = RpmNotchConfig {
            harmonics: 1,
            ..on()
        };
        bank.update(t, &[sample(t, 4, 150.0)], &one);
        assert_eq!(bank.active(), 4);
        // 200 Hz rotor: harmonic 3 (600 Hz) is above 0.45 · 1 kHz.
        bank.update(t, &[sample(t, 4, 200.0)], &on());
        assert_eq!(bank.active(), 4 * 2);
    }

    #[test]
    fn a_stale_rpm_bypasses_the_notch() {
        let mut bank = RpmNotch::new(FS);
        let t0 = Timestamp::from_micros(1000);
        bank.update(t0, &[sample(t0, 4, 140.0)], &on());
        assert_eq!(bank.active(), 12);
        // No reply for a while: kept until the timeout, then bypassed.
        let t1 = Timestamp::from_micros(1000 + RPM_TIMEOUT_US);
        bank.update(t1, &[], &on());
        assert_eq!(bank.active(), 12);
        let t2 = Timestamp::from_micros(2000 + RPM_TIMEOUT_US);
        bank.update(t2, &[], &on());
        assert_eq!(bank.active(), 0);
        let x = Vec3::new(1.0, 2.0, 3.0);
        assert_eq!(bank.apply(x), x);
    }

    #[test]
    fn an_esc_that_does_not_answer_keeps_only_its_own_notches_off() {
        let mut bank = RpmNotch::new(FS);
        let t = Timestamp::from_micros(1000);
        let mut s = sample(t, 4, 140.0);
        s.period_us[2] = 0;
        bank.update(t, &[s], &on());
        assert_eq!(bank.active(), 3 * 3);
    }

    #[test]
    fn a_nan_gyro_does_not_poison_the_bank() {
        let mut bank = RpmNotch::new(FS);
        let t = Timestamp::from_micros(1000);
        bank.update(t, &[sample(t, 4, 150.0)], &on());
        let nan = Vec3::new(f32::NAN, 0.0, 0.0);
        assert!(!bank.apply(nan).x.is_finite());
        let x = Vec3::new(0.1, 0.2, 0.3);
        let y = bank.apply(x);
        assert!(y.is_finite());
        assert!((y - x).norm_squared() < 1e-9);
    }
}
