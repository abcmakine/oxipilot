// SPDX-License-Identifier: BSD-3-Clause
//! Tests of package E3b (ADR-0041 part 7): GNSS height beside the
//! barometer, the height reference and its fallback, the bias between the
//! sources, the gate and the height reset, the delayed sample at the
//! horizon, and the spread scalars against fusing them together.

use super::checks::{CheckContext, GnssInput};
use super::covariance::GRAVITY_MPS2;
use super::filter::{Config, DelayedStatus, Ekf, HeightRef};
use super::gnss::GnssMode;
use super::state::POS;
use core_types::Vec3;
use core_types::geo::LocalOrigin;

const IMU_US: u64 = 1_000;
const LAT0: i32 = 410_000_000;
const LON0: i32 = 290_000_000;
/// The receiver's height of the world's origin (above the ellipsoid).
const ALT0_MM: i32 = 100_000;
/// The receiver's delay (`Config::gnss_delay_ms`).
const GNSS_DELAY_US: u64 = 110_000;

fn isa_pa(h_m: f32) -> f32 {
    101_325.0 * libm::powf(1.0 - 2.255_77e-5 * h_m, 5.255_88)
}

#[allow(
    clippy::cast_possible_truncation,
    clippy::cast_sign_loss,
    reason = "test durations"
)]
fn ms(s: f32) -> u64 {
    (s * 1000.0) as u64
}

#[allow(clippy::cast_possible_truncation, reason = "test positions are small")]
fn fix(t_us: u64, ned: Vec3) -> GnssInput {
    let o = LocalOrigin::new(LAT0, LON0, ALT0_MM);
    GnssInput {
        t_us,
        fix_type: 3,
        lat_1e7: LAT0 + libm::roundf(ned.x / o.m_per_lat) as i32,
        lon_1e7: LON0 + libm::roundf(ned.y / o.m_per_lon) as i32,
        alt_mm: ALT0_MM - libm::roundf(ned.z * 1000.0) as i32,
        vel_ned_mps: Vec3::ZERO,
        hacc_m: 0.5,
        vacc_m: 0.8,
        sacc_mps: 0.2,
        nsats: 12,
        pdop: f32::NAN,
        spoofed: false,
        jammed: false,
    }
}

const GROUND: CheckContext = CheckContext {
    armed: false,
    in_air: false,
    at_rest: false,
};

/// A vehicle at rest at the world's origin: a 1 kHz IMU, a 50 Hz
/// barometer (reading the true height plus `baro_offset`), a 10 Hz
/// receiver (the truth 110 ms ago plus `gnss_hgt_offset` up), one delayed
/// unit per step.
struct Rig {
    f: Ekf<24>,
    t_us: u64,
    k: u64,
    baro_offset_m: f32,
    gnss_hgt_offset_m: f32,
    gnss_off: bool,
    yaw_given: bool,
}

impl Rig {
    fn new(cfg: Config) -> Self {
        Self {
            f: Ekf::new(cfg),
            t_us: 0,
            k: 0,
            baro_offset_m: 0.0,
            gnss_hgt_offset_m: 0.0,
            gnss_off: false,
            yaw_given: false,
        }
    }

    fn step(&mut self) {
        self.t_us += IMU_US;
        self.k += 1;
        self.f.on_imu(&super::imu::ImuInput {
            t_us: self.t_us,
            dt_s: 1e-3,
            gyro_rps: Vec3::ZERO,
            accel_mps2: Vec3::new(0.0, 0.0, -GRAVITY_MPS2),
            accel_clip: [false; 3],
        });
        if self.k.is_multiple_of(20) {
            self.f.push_baro(self.t_us, isa_pa(self.baro_offset_m));
        }
        if self.k.is_multiple_of(100) && !self.gnss_off {
            let g = fix(self.t_us, Vec3::new(0.0, 0.0, -self.gnss_hgt_offset_m));
            let _ = self.f.push_gnss(&g, GROUND);
        }
        if !self.yaw_given && self.f.correction.status.initialised {
            self.f.align_yaw(0.0, 0.01);
            self.yaw_given = true;
        }
        let _ = self.f.run_delayed_unit();
    }

    fn run(&mut self, s: f32) {
        for _ in 0..ms(s) {
            self.step();
        }
    }

    fn st(&self) -> DelayedStatus {
        self.f.status().delayed
    }

    /// The output's height (up), m.
    fn height(&mut self) -> f32 {
        -self.f.output().pos_ned_m.z
    }

    /// GNSS started (13 s, the checks' 10 s and the alignment).
    fn started(cfg: Config) -> Self {
        let mut r = Self::new(cfg);
        r.run(13.0);
        let s = r.st();
        assert!(
            s.gnss_pos && s.gnss_vel && s.gnss_hgt && s.baro_hgt,
            "{s:?}"
        );
        r
    }
}

fn baro_ref() -> Config {
    let mut cfg = Config::EKF2;
    cfg.hgt_ref = HeightRef::Baro;
    cfg
}

// ---- the reference ----

#[test]
fn gnss_is_the_default_height_reference_and_the_barometer_fuses_through_its_bias() {
    assert_eq!(Config::EKF2.hgt_ref, HeightRef::Gnss);
    let mut r = Rig::new(Config::EKF2);
    r.run(5.0);
    let s = r.st();
    // Before GNSS the barometer is the reference by fallback, started
    // without a height reset (it is not the configured reference).
    assert!(s.baro_hgt && !s.gnss_hgt, "{s:?}");
    assert_eq!(s.height_ref, Some(HeightRef::Baro));
    assert_eq!(
        s.hgt_origin_m, None,
        "only the configured reference sets it"
    );
    assert_eq!(r.f.status().resets.pos_d_count, 0);
    r.run(10.0);
    let s = r.st();
    assert!(s.gnss_hgt, "{s:?}");
    assert_eq!(s.height_ref, Some(HeightRef::Gnss));
    // The origin is the receiver's height at the local height of the
    // moment (the height did not move): about 100 m.
    let h0 = s.hgt_origin_m.expect("set by the GNSS start");
    assert!((h0 - 100.0).abs() < 0.5, "{h0}");
    // The barometer reads 0 m where the receiver reads 100 m.
    assert!((s.baro_bias_m + 100.0).abs() < 0.5, "{s:?}");
    assert!(
        s.gnss_hgt_bias_m.abs() < 1e-3,
        "the reference's bias is zero"
    );
    assert!(r.height().abs() < 0.3, "{}", r.height());
}

#[test]
fn the_barometer_takes_over_when_gnss_height_is_lost_and_gnss_takes_it_back() {
    let mut r = Rig::started(Config::EKF2);
    let resets = r.f.status().resets.pos_d_count;
    let bias = r.st().baro_bias_m;
    r.gnss_off = true;
    r.run(1.5);
    let s = r.st();
    assert!(!s.gnss_hgt, "no sample for 1 s stops GNSS height: {s:?}");
    assert_eq!(s.height_ref, Some(HeightRef::Baro), "the fallback");
    assert!(s.baro_hgt);
    // As the reference the barometer's bias is held, so the height stays.
    assert!(
        (s.baro_bias_m - bias).abs() < 0.05,
        "{} vs {bias}",
        s.baro_bias_m
    );
    assert!(r.height().abs() < 0.3, "{}", r.height());
    // The barometer drifts 1 m while it is the reference: the height
    // follows it.
    r.baro_offset_m = 1.0;
    r.run(3.0);
    assert!((r.height() - 1.0).abs() < 0.3, "{}", r.height());
    // GNSS returns inside its gate: it takes the reference back without a
    // height reset, and the height goes back to it; the barometer's bias
    // is learnt again.
    r.gnss_off = false;
    r.run(1.0);
    let s = r.st();
    assert!(s.gnss_hgt && s.baro_hgt, "{s:?}");
    assert_eq!(s.height_ref, Some(HeightRef::Gnss));
    assert_eq!(r.f.status().resets.pos_d_count, resets, "fused, not reset");
    r.run(20.0);
    let s = r.st();
    assert!(r.height().abs() < 0.3, "{}", r.height());
    assert!((s.baro_bias_m - (bias + 1.0)).abs() < 0.3, "{s:?}");
}

#[test]
fn with_the_barometer_as_reference_gnss_height_fuses_through_its_bias() {
    let mut r = Rig::started(baro_ref());
    let s = r.st();
    assert_eq!(s.height_ref, Some(HeightRef::Baro));
    // The barometer's scale: the origin at its first reading.
    assert!(s.hgt_origin_m.is_some_and(|h| h.abs() < 0.1), "{s:?}");
    assert!((s.gnss_hgt_bias_m - 100.0).abs() < 0.5, "{s:?}");
    // The receiver's height wanders 2 m: the bias takes it, the height
    // stays on the barometer.
    r.gnss_hgt_offset_m = 2.0;
    r.run(30.0);
    let s = r.st();
    assert!(s.gnss_hgt, "{s:?}");
    assert!((s.gnss_hgt_bias_m - 102.0).abs() < 0.5, "{s:?}");
    assert!(r.height().abs() < 0.5, "{}", r.height());
    // Losing the barometer makes GNSS the reference by fallback.
    r.baro_offset_m = f32::NAN;
    r.run(1.0);
    let s = r.st();
    assert!(!s.baro_hgt, "{s:?}");
    assert_eq!(s.height_ref, Some(HeightRef::Gnss));
}

// ---- gate and reset ----

#[test]
fn a_gnss_height_outside_the_gate_is_refused_while_the_barometer_holds() {
    let mut r = Rig::started(Config::EKF2);
    r.gnss_hgt_offset_m = 30.0;
    r.run(2.0);
    let s = r.st();
    assert!(s.gnss_hgt_test_ratio > 1.0, "{s:?}");
    assert!(s.gnss_hgt, "still the reference within the height timeout");
    assert!(r.height().abs() < 0.5, "{}", r.height());
}

#[test]
fn a_gnss_height_refused_for_long_resets_the_height_to_it() {
    let mut r = Rig::started(Config::EKF2);
    let resets = r.f.status().resets.pos_d_count;
    let bias = r.st().baro_bias_m;
    r.gnss_hgt_offset_m = 30.0;
    r.run(4.8);
    assert_eq!(r.f.status().resets.pos_d_count, resets);
    // After 5 s without a fusion GNSS height stops (the barometer still
    // fuses), the barometer becomes the reference, and the next sample
    // starts GNSS again as the configured reference: its innovation fails
    // the gate, so the height is reset to it.
    r.run(1.0);
    let st = r.f.status();
    assert_eq!(st.resets.pos_d_count, resets + 1, "{st:?}");
    assert!((st.resets.pos_d_last_m + 30.0).abs() < 1.0, "{st:?}");
    let s = st.delayed;
    assert!(s.gnss_hgt && !s.gnss_hgt_fault, "{s:?}");
    assert_eq!(s.height_ref, Some(HeightRef::Gnss));
    // The barometer's bias moved with the reset: it keeps fusing.
    assert!((s.baro_bias_m - (bias - 30.0)).abs() < 1.0, "{s:?}");
    assert!(s.baro_hgt, "{s:?}");
    r.run(2.0);
    assert!((r.height() - 30.0).abs() < 0.5, "{}", r.height());
}

#[test]
fn in_dead_reckoning_mode_a_refused_gnss_height_is_marked_faulty_instead() {
    let mut cfg = Config::EKF2;
    cfg.gps_mode = GnssMode::DeadReckoning;
    let mut r = Rig::started(cfg);
    let resets = r.f.status().resets.pos_d_count;
    r.gnss_hgt_offset_m = 30.0;
    r.run(6.0);
    let st = r.f.status();
    let s = st.delayed;
    // The barometer fuses, so a reset is not allowed: stopped and faulty.
    assert!(!s.gnss_hgt && s.gnss_hgt_fault, "{s:?}");
    assert_eq!(s.height_ref, Some(HeightRef::Baro));
    assert_eq!(st.resets.pos_d_count, resets);
    assert!(r.height().abs() < 0.5, "{}", r.height());
    // It starts again only after 5 s of samples inside the gate.
    r.gnss_hgt_offset_m = 0.0;
    r.run(4.0);
    assert!(!r.st().gnss_hgt, "{:?}", r.st());
    r.run(2.0);
    let s = r.st();
    assert!(s.gnss_hgt && !s.gnss_hgt_fault, "{s:?}");
    assert_eq!(s.height_ref, Some(HeightRef::Gnss));
}

// ---- timing ----

#[test]
fn a_delayed_gnss_height_sample_is_fused_at_the_horizon() {
    let mut r = Rig::started(Config::EKF2);
    r.gnss_off = true;
    // Let the last regular sample through the horizon.
    r.run(0.4);
    let before = r.f.delayed.gnss_hgt.aid.time_last_fuse_us;
    let h_before = r.f.delayed.d.x.x[POS + 2];
    // One sample 0.5 m up, stamped now: it describes the truth 110 ms ago.
    let t = r.t_us;
    let _ = r.f.push_gnss(&fix(t, Vec3::new(0.0, 0.0, -0.5)), GROUND);
    let sample_t = t - GNSS_DELAY_US - 5_000;
    let mut fused_at = None;
    for _ in 0..400 {
        let horizon = r.f.delayed.time_delayed_us;
        let fuse_t = r.f.delayed.gnss_hgt.aid.time_last_fuse_us;
        if fuse_t != before {
            fused_at = Some((fuse_t, horizon, r.t_us));
            break;
        }
        r.step();
    }
    let (fuse_t, _, now) = fused_at.expect("fused");
    // Fused at the first horizon at or after the sample's time, which is
    // later than its arrival by the filter's delay.
    assert!(
        fuse_t >= sample_t && fuse_t < sample_t + 10_000,
        "{fuse_t} {sample_t}"
    );
    assert!(now > t + 50_000, "it waited for the horizon: {now} {t}");
    // Run the period's queued scalar: the delayed height moved up towards
    // the sample (by the gain of a height known to a few centimetres).
    for _ in 0..10 {
        r.step();
    }
    let h_after = r.f.delayed.d.x.x[POS + 2];
    assert!(h_after < h_before - 0.01, "{h_before} -> {h_after}");
}

#[test]
fn spreading_the_height_scalars_over_units_gives_the_same_estimate_as_fusing_them_together() {
    // GNSS height, the barometer through its bias, a height reset to GNSS
    // and the fallback, with one scalar per unit and with eight.
    for cfg in [Config::EKF2, baro_ref()] {
        let run = |per_unit: u8| {
            let mut c = cfg;
            c.fusions_per_unit = per_unit;
            let mut r = Rig::new(c);
            r.run(15.0);
            assert!(r.st().gnss_hgt, "{:?}", r.st());
            r.gnss_hgt_offset_m = 30.0;
            r.run(7.0);
            r.gnss_off = true;
            r.run(2.0);
            r.gnss_off = false;
            r.run(2.0);
            (r.f.delayed.d, r.f.status().resets, r.st())
        };
        let (a, b) = (run(1), run(8));
        assert!(a.1.pos_d_count > 0);
        assert_eq!(a, b);
    }
}
