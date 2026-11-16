// SPDX-License-Identifier: GPL-3.0-or-later
//! Replay testleri: SITL logu uçtan uca, kurcalanmış ve bozuk loglar.

use super::*;
use core_types::{Command, CommandSource, FlightMode, Inputs, StampedCommand};
use core_vehicle::{MultirotorParams, Vehicle};
use std::cell::RefCell;
use std::io::{self, Write};
use std::rc::Rc;

/// `Sim::set_log`'a verilip sonra okunabilen paylaşımlı arabellek.
#[derive(Clone, Default)]
struct Paylasimli(Rc<RefCell<Vec<u8>>>);

impl Write for Paylasimli {
    fn write(&mut self, b: &[u8]) -> io::Result<usize> {
        self.0.borrow_mut().extend_from_slice(b);
        Ok(b.len())
    }
    fn flush(&mut self) -> io::Result<()> {
        Ok(())
    }
}

fn sitl_logu(sure_s: f32, seed: u64) -> Vec<u8> {
    sitl_logu_irtifa(sure_s, seed, 10.0)
}

fn sitl_logu_irtifa(sure_s: f32, seed: u64, alt_m: f32) -> Vec<u8> {
    let buf = Paylasimli::default();
    let mut sim = sim_runner::Sim::new(sim_runner::SimConfig {
        duration_s: sure_s,
        initial_alt_m: alt_m,
        seed,
        ..sim_runner::SimConfig::default()
    });
    sim.set_log(Box::new(buf.clone())).unwrap();
    let _ = sim.run();
    sim.finish_log().unwrap();
    buf.0.take()
}

/// A log header as the firmware writes it with `LOG_MODE` 2 (replay).
fn baslik() -> LogHeader {
    let mut params = core_autopilot::params::Params::new(&core_autopilot::params::DEFS);
    params
        .set(
            &core_types::ParamId::from_name("LOG_MODE"),
            core_types::ParamValue::I32(2),
            false,
        )
        .unwrap();
    LogHeader {
        loop_rate_hz: 1000.0,
        rng_seed: 7,
        vehicle: Vehicle::Multirotor(MultirotorParams::quad_x_2kg()),
        compliance: core_types::ComplianceConfig::sitl(),
        params,
        reset_cause: core_types::ResetCause::PowerOn,
        board_outputs: 0,
        platform_fault: false,
    }
}

/// Elle log kurar: başlık + her adım için (adım, gerçek çıktı) kaydı.
/// `boz` bir adımın logdaki çıktısını değiştirmek içindir.
fn elle_log(adimlar: &[(u64, &[StampedCommand])], boz: impl Fn(usize, &mut Outputs)) -> Vec<u8> {
    let mut log = Vec::new();
    let mut buf = [0u8; oxi_log::RECOMMENDED_BUF];
    let h = baslik();
    let n = oxi_log::write_header(&h, &mut buf).unwrap();
    log.extend_from_slice(&buf[..n]);
    let mut ap = Autopilot::new(Config {
        loop_rate_hz: h.loop_rate_hz,
        rng_seed: h.rng_seed,
        vehicle: h.vehicle,
        compliance: h.compliance,
        params: h.params,
        reset_cause: h.reset_cause,
        board_outputs: h.board_outputs,
        platform_fault: h.platform_fault,
    });
    for (i, (us, cmds)) in adimlar.iter().enumerate() {
        let t = Timestamp::from_micros(*us);
        let inp = Inputs {
            commands: cmds,
            ..Inputs::empty()
        };
        let mut out = ap.step(t, &inp);
        boz(i, &mut out);
        let n = oxi_log::write_step(t, &inp, &mut buf).unwrap();
        log.extend_from_slice(&buf[..n]);
        let n = oxi_log::write_outputs(&out, &mut buf).unwrap();
        log.extend_from_slice(&buf[..n]);
    }
    log
}

fn arm() -> [StampedCommand; 1] {
    [StampedCommand {
        t: Timestamp::ZERO,
        source: CommandSource::GroundStation,
        command: Command::Arm,
    }]
}

#[test]
fn sitl_logu_birebir_yeniden_kosar() {
    let log = sitl_logu(2.0, 3);
    let r = replay(&log, DEFAULT_TOL).unwrap();
    assert_eq!(r.steps, 2000);
    assert_eq!(r.compared, 2000);
    assert!(r.is_clean(), "{r:#?}");
    assert_eq!(r.header.rng_seed, 3);
}

#[test]
fn kestirimli_sitl_logu_toleranssiz_birebir_yeniden_kosar() {
    // Yerde durağan: kestirimci başlar, GNSS/baro/manyetometre füzyonu koşar.
    // Kestirim deterministik olduğundan replay bit düzeyinde aynı olmalı.
    let mut sim = sim_runner::Sim::new(sim_runner::SimConfig {
        duration_s: 3.0,
        seed: 21,
        ..sim_runner::SimConfig::default()
    });
    let mut hazir = 0u32;
    let _ = sim.run_with(|r| hazir += u32::from(r.outputs.state.flags.supports_position_control()));
    assert!(
        hazir > 1000,
        "kestirim koşunun çoğunda hazır olmalı: {hazir}"
    );

    let log = sitl_logu_irtifa(3.0, 21, 0.0);
    let r = replay(&log, 0.0).unwrap();
    assert_eq!(r.compared, 3000);
    assert!(r.is_clean(), "{r:#?}");
}

#[test]
fn kapali_cevrim_ucus_logu_birebir_yeniden_kosar() {
    let buf = Paylasimli::default();
    let mut sim = sim_runner::Sim::new(sim_runner::SimConfig {
        duration_s: 0.0,
        seed: 21,
        ..sim_runner::SimConfig::default()
    });
    sim.set_log(Box::new(buf.clone())).unwrap();
    sim.set_rc(Some([1500, 1500, 1000, 1500]));
    for _ in 0..5000 {
        let _ = sim.step();
    }
    sim.send_command(Command::Arm);
    for _ in 0..500 {
        let _ = sim.step();
    }
    sim.set_rc(Some([1600, 1450, 1480, 1550]));
    for _ in 0..2500 {
        let _ = sim.step();
    }
    assert_eq!(sim.autopilot().mode(), FlightMode::Stabilize);
    assert!(sim.truth().altitude_m() > 1.0);
    sim.finish_log().unwrap();
    let log = buf.0.take();
    // Kestirim + kontrol + tahsis: toleranssız, bit düzeyinde aynı.
    let r = replay(&log, 0.0).unwrap();
    assert_eq!(r.steps, 8000);
    assert!(r.is_clean(), "{r:#?}");
}

#[test]
fn kurcalanmis_cikti_yakalanir() {
    let a = arm();
    let adimlar: Vec<(u64, &[StampedCommand])> = (0..10).map(|i| (i * 1000, &a[..])).collect();
    let log = elle_log(&adimlar, |i, o| {
        if i == 6 {
            o.mode = FlightMode::Stabilize;
            o.actuators.motors[0] = 0.3;
        }
    });
    let r = replay(&log, DEFAULT_TOL).unwrap();
    assert_eq!(r.compared, 10);
    assert_eq!(r.mismatch_count, 2);
    let alanlar: Vec<_> = r.mismatches.iter().map(|m| (m.step, m.field)).collect();
    assert!(alanlar.contains(&(6, "mode")));
    assert!(alanlar.contains(&(6, "actuators.motors")));
    assert!(!r.is_clean());
}

#[test]
fn tolerans_icindeki_fark_kabul_edilir() {
    let log = elle_log(&[(0, &[]), (1000, &[])], |_, o| {
        o.state.pos_ned_m.x += 1e-6;
    });
    assert!(replay(&log, DEFAULT_TOL).unwrap().is_clean());
    assert_eq!(replay(&log, 0.0).unwrap().mismatch_count, 2);
}

#[test]
fn bozuk_log_raporlanir_geri_kalani_kosar() {
    let mut log = sitl_logu(0.5, 1);
    let orta = log.len() / 2;
    log[orta] ^= 0xFF;
    let r = replay(&log, DEFAULT_TOL).unwrap();
    assert!(r.skipped_bytes > 0);
    assert!(!r.is_clean());
    // Tek bir bozuk çerçeve dışında her şey karşılaştırıldı.
    assert!(r.compared >= 498, "{}", r.compared);
    assert_eq!(r.mismatch_count, 0);
}

#[test]
fn basliksiz_log_reddedilir() {
    let log = elle_log(&[(0, &[])], |_, _| {});
    let (ilk, _) = log.split_at(0);
    assert_eq!(replay(ilk, DEFAULT_TOL), Err(ReplayError::NoHeader));
    // Başlık çerçevesini kes: ilk geçerli kayıt adım olur.
    let mut fr = Frames::new(&log);
    let h = fr.next().unwrap();
    let basliksiz = &log[h.payload.len() + oxi_log::FRAME_OVERHEAD..];
    assert_eq!(replay(basliksiz, DEFAULT_TOL), Err(ReplayError::NoHeader));
}

#[test]
fn a_normal_mode_log_is_refused_because_its_inputs_are_thinned() {
    let mut h = baslik();
    h.params
        .set(
            &core_types::ParamId::from_name("LOG_MODE"),
            core_types::ParamValue::I32(1),
            false,
        )
        .unwrap();
    let mut buf = [0u8; oxi_log::RECOMMENDED_BUF];
    let n = oxi_log::write_header(&h, &mut buf).unwrap();
    assert_eq!(
        replay(&buf[..n], DEFAULT_TOL),
        Err(ReplayError::NotReplayable)
    );
}
