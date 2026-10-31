// SPDX-License-Identifier: GPL-3.0-or-later
//! `Autopilot::step()` sözleşme testleri.

use super::*;
use core_types::{Duration, ImuSample, ParamId, ParamUpdate, ParamValue, SensorId, Severity, Vec3};

fn ap() -> Autopilot {
    Autopilot::new(Config::multirotor_default())
}

fn t(us: u64) -> Timestamp {
    Timestamp::from_micros(us)
}

fn cmd(source: CommandSource, command: Command) -> StampedCommand {
    StampedCommand {
        t: Timestamp::ZERO,
        source,
        command,
    }
}

fn imu(gyro: Vec3) -> ImuSample {
    ImuSample {
        t: Timestamp::ZERO,
        id: SensorId(0),
        gyro_rps: gyro,
        accel_mps2: Vec3::new(0.0, 0.0, -9.81),
        temp_c: 25.0,
    }
}

fn events(o: &Outputs) -> impl Iterator<Item = Event> + '_ {
    o.events.iter().map(|(_, e)| e)
}

#[test]
fn ilk_adim_guvenli_cikti_uretir() {
    let mut a = ap();
    let o = a.step(t(1_000), &Inputs::empty());
    assert_eq!(o.mode, FlightMode::Disarmed);
    assert!(!o.is_armed());
    assert!(o.actuators.motors.iter().all(|m| *m == 0.0));
    assert!(o.events.is_empty());
    assert_eq!(a.step_count(), 1);
}

#[test]
fn kestirim_hazir_olmadan_arm_reddedilir() {
    let mut a = ap();
    let c = [cmd(CommandSource::GroundStation, Command::Arm)];
    let o = a.step(
        t(1),
        &Inputs {
            commands: &c,
            ..Inputs::empty()
        },
    );
    assert_eq!(a.mode(), FlightMode::Disarmed);
    assert!(events(&o).any(|e| e
        == Event::ArmRejected {
            reason: RejectReason::EstimatorNotReady
        }));
}

#[test]
fn ucus_komutlari_kestirim_hazir_olmadan_reddedilir() {
    let mut a = ap();
    let c = [
        cmd(CommandSource::Rc, Command::SetMode(FlightMode::Stabilize)),
        cmd(
            CommandSource::GroundStation,
            Command::Takeoff { alt_m: 10.0 },
        ),
        cmd(
            CommandSource::GroundStation,
            Command::MissionStart { from_item: 0 },
        ),
    ];
    let o = a.step(
        t(1),
        &Inputs {
            commands: &c,
            ..Inputs::empty()
        },
    );
    let red = events(&o)
        .filter(|e| {
            *e == Event::CommandRejected {
                reason: RejectReason::EstimatorNotReady,
            }
        })
        .count();
    assert_eq!(red, 3);
    assert_eq!(a.mode(), FlightMode::Disarmed);
}

#[test]
fn zaman_geri_giderse_durum_ilerlemez() {
    let mut a = ap();
    let _ = a.step(t(5_000), &Inputs::empty());
    let o = a.step(t(4_000), &Inputs::empty());
    assert_eq!(a.step_count(), 1, "geri giden adım sayılmamalı");
    assert!(events(&o).any(|e| e == Event::TimeRegression { by_us: 1_000 }));
    assert!(o.events.has_at_least(Severity::Critical));
    // Sonraki ileri adım normal devam eder; referans 5000'de kalmıştır.
    let _ = a.step(t(6_000), &Inputs::empty());
    assert_eq!(a.step_count(), 2);
}

#[test]
fn zaman_geri_gitse_de_disarm_kabul_edilir() {
    for durdur in [
        Command::Disarm,
        Command::SetMode(FlightMode::Disarmed),
        Command::EmergencyStop { confirm: true },
    ] {
        let mut a = ap();
        let _ = a.step(t(5_000), &Inputs::empty());
        a.mode = FlightMode::Stabilize; // arm edilmiş bir aracı taklit et
        let c = [cmd(CommandSource::Rc, durdur)];
        let o = a.step(
            t(4_000),
            &Inputs {
                commands: &c,
                ..Inputs::empty()
            },
        );
        assert_eq!(a.mode(), FlightMode::Disarmed, "komut: {durdur:?}");
        assert_eq!(o.mode, FlightMode::Disarmed);
        assert!(events(&o).any(|e| e == Event::TimeRegression { by_us: 1_000 }));
        // Durum yine de ilerlemez.
        assert_eq!(a.step_count(), 1);
    }
}

#[test]
fn zaman_geri_giderken_acil_durdurma_kontrolleri_gevsemez() {
    let mut a = ap();
    let _ = a.step(t(5_000), &Inputs::empty());
    a.mode = FlightMode::Stabilize;
    let c = [
        cmd(CommandSource::Rc, Command::EmergencyStop { confirm: false }),
        cmd(
            CommandSource::Onboard,
            Command::EmergencyStop { confirm: true },
        ),
    ];
    let o = a.step(
        t(4_000),
        &Inputs {
            commands: &c,
            ..Inputs::empty()
        },
    );
    assert_eq!(a.mode(), FlightMode::Stabilize);
    assert!(events(&o).any(|e| e
        == Event::CommandRejected {
            reason: RejectReason::ConfirmationRequired
        }));
    assert!(events(&o).any(|e| e
        == Event::CommandRejected {
            reason: RejectReason::UnauthorizedSource
        }));
}

#[test]
fn zaman_geri_giderken_diger_komut_ve_parametreler_sessizce_dusmez() {
    let mut a = ap();
    let _ = a.step(t(5_000), &Inputs::empty());
    let c = [
        cmd(CommandSource::GroundStation, Command::Arm),
        cmd(CommandSource::Rc, Command::SetMode(FlightMode::Stabilize)),
    ];
    let id = ParamId::from_name("ATC_RAT_RLL_P");
    let p = [ParamUpdate {
        t: Timestamp::ZERO,
        id,
        value: ParamValue::F32(0.1),
    }];
    let o = a.step(
        t(4_000),
        &Inputs {
            commands: &c,
            params: &p,
            ..Inputs::empty()
        },
    );
    let saat_reddi = events(&o)
        .filter(|e| {
            *e == Event::CommandRejected {
                reason: RejectReason::ClockFault,
            }
        })
        .count();
    assert_eq!(saat_reddi, 2);
    assert!(events(&o).any(|e| e == Event::ParamRejected { id }));
    assert_eq!(a.mode(), FlightMode::Disarmed);
}

#[test]
fn ayni_zaman_damgasi_kabul_edilir() {
    let mut a = ap();
    let _ = a.step(t(100), &Inputs::empty());
    let o = a.step(t(100), &Inputs::empty());
    assert!(o.events.is_empty());
    assert_eq!(a.step_count(), 2);
}

#[test]
fn makul_olmayan_imu_sessiz_gecmez() {
    let mut a = ap();
    let ornekler = [imu(Vec3::ZERO), imu(Vec3::new(f32::NAN, 0.0, 0.0))];
    let o = a.step(t(1), &Inputs::with_imu(&ornekler));
    let red: usize = events(&o)
        .filter(|e| {
            matches!(
                e,
                Event::SensorRejected {
                    kind: SensorKind::Imu,
                    ..
                }
            )
        })
        .count();
    assert_eq!(red, 1);
}

#[test]
fn parametre_tablosu_yokken_degisiklik_reddedilir() {
    let mut a = ap();
    let id = ParamId::from_name("ATC_RAT_RLL_P");
    let p = [ParamUpdate {
        t: Timestamp::ZERO,
        id,
        value: ParamValue::F32(0.1),
    }];
    let o = a.step(
        t(1),
        &Inputs {
            params: &p,
            ..Inputs::empty()
        },
    );
    assert!(events(&o).any(|e| e == Event::ParamRejected { id }));
}

#[test]
fn kapasite_ustu_komut_sessizce_dusmez() {
    let mut a = ap();
    let c = [cmd(CommandSource::Rc, Command::Land); MAX_COMMANDS_PER_STEP + 2];
    let o = a.step(
        t(1),
        &Inputs {
            commands: &c,
            ..Inputs::empty()
        },
    );
    assert!(events(&o).any(|e| e
        == Event::CommandRejected {
            reason: RejectReason::OutOfRange
        }));
}

#[test]
fn onaysiz_acil_durdurma_reddedilir() {
    let mut a = ap();
    a.mode = FlightMode::Stabilize; // arm edilmiş bir aracı taklit et
    let c = [cmd(
        CommandSource::Rc,
        Command::EmergencyStop { confirm: false },
    )];
    let o = a.step(
        t(1),
        &Inputs {
            commands: &c,
            ..Inputs::empty()
        },
    );
    assert_eq!(a.mode(), FlightMode::Stabilize);
    assert!(events(&o).any(|e| e
        == Event::CommandRejected {
            reason: RejectReason::ConfirmationRequired
        }));
}

#[test]
fn acil_durdurma_yalnizca_rc_ve_yer_istasyonundan() {
    let mut a = ap();
    a.mode = FlightMode::Stabilize;
    let c = [cmd(
        CommandSource::Onboard,
        Command::EmergencyStop { confirm: true },
    )];
    let o = a.step(
        t(1),
        &Inputs {
            commands: &c,
            ..Inputs::empty()
        },
    );
    assert_eq!(a.mode(), FlightMode::Stabilize);
    assert!(events(&o).any(|e| e
        == Event::CommandRejected {
            reason: RejectReason::UnauthorizedSource
        }));

    let c = [cmd(
        CommandSource::Rc,
        Command::EmergencyStop { confirm: true },
    )];
    let o = a.step(
        t(2),
        &Inputs {
            commands: &c,
            ..Inputs::empty()
        },
    );
    assert_eq!(a.mode(), FlightMode::Disarmed);
    assert!(events(&o).any(|e| e
        == Event::ModeChanged {
            from: FlightMode::Stabilize,
            to: FlightMode::Disarmed
        }));
}

#[test]
fn disarm_her_kaynaktan_kabul_edilir() {
    for source in [
        CommandSource::Rc,
        CommandSource::GroundStation,
        CommandSource::Onboard,
        CommandSource::Compliance,
        CommandSource::Failsafe,
    ] {
        let mut a = ap();
        a.mode = FlightMode::PositionHold;
        let c = [cmd(source, Command::Disarm)];
        let _ = a.step(
            t(1),
            &Inputs {
                commands: &c,
                ..Inputs::empty()
            },
        );
        assert_eq!(a.mode(), FlightMode::Disarmed, "kaynak: {source:?}");
    }
}

#[test]
fn zaten_disarm_iken_disarm_bildirilir() {
    let mut a = ap();
    let c = [cmd(CommandSource::Rc, Command::Disarm)];
    let o = a.step(
        t(1),
        &Inputs {
            commands: &c,
            ..Inputs::empty()
        },
    );
    assert!(events(&o).any(|e| e
        == Event::CommandRejected {
            reason: RejectReason::AlreadyInState
        }));
}

#[test]
fn ayni_girdi_ayni_cikti_ve_ornekler_birbirini_etkilemez() {
    // ADR-0003 kural 3 + ADR-0006: global durum yok, çıktı deterministik.
    let mut a = ap();
    let mut b = ap();
    let dt = Duration::from_hz(1000.0);
    let c = [cmd(CommandSource::Rc, Command::Arm)];
    let bozuk = [imu(Vec3::new(100.0, 0.0, 0.0))];

    let mut ta = Timestamp::ZERO;
    for i in 0..200u32 {
        let girdi = match i % 3 {
            0 => Inputs {
                commands: &c,
                ..Inputs::empty()
            },
            1 => Inputs::with_imu(&bozuk),
            _ => Inputs::empty(),
        };
        let oa = a.step(ta, &girdi);
        // `b`'ye araya fazladan adımlar karıştırılmadan aynı dizi verilir;
        // `a`'nın durumu `b`'ye sızıyorsa çıktılar ayrışır.
        let ob = b.step(ta, &girdi);
        assert_eq!(oa, ob, "adım {i}");
        ta = ta + dt;
    }
    assert_eq!(a.step_count(), b.step_count());
}

/// Durağan araç: 1 kHz IMU + manyetometre + 10 Hz GNSS (kuzeye `gnss_n_m`
/// kaydırılmış). `k0`. adımdan `n` adım koşar; ıraksama olayı sayısını ve son
/// çıktıyı döner.
fn duragan_kos(a: &mut Autopilot, k0: u64, n: u64, gnss_n_m: f32) -> (u32, Outputs) {
    let mut iraksama = 0;
    let mut son = Outputs::default();
    for k in k0..k0 + n {
        let ts = t(k * 1000);
        let mut s = imu(Vec3::ZERO);
        s.t = ts;
        s.accel_mps2 = Vec3::new(0.0, 0.0, -9.806_65);
        let imu_a = [s];
        let mag = [core_types::MagSample {
            t: ts,
            id: SensorId(0),
            field_gauss: Vec3::new(0.26, 0.0, 0.37),
        }];
        #[allow(clippy::cast_possible_truncation, reason = "test")]
        let gnss = [core_types::GnssFix {
            t: ts,
            id: SensorId(0),
            fix_type: core_types::GnssFixType::Fix3d,
            lat_1e7: 399_334_000 + (gnss_n_m * 89.83) as i32,
            lon_1e7: 328_597_000,
            alt_mm: 938_000,
            vel_ned_mps: Vec3::ZERO,
            h_acc_m: 0.5,
            v_acc_m: 0.8,
            s_acc_mps: 0.1,
            satellites: 14,
            utc_us: 0,
        }];
        let o = a.step(
            ts,
            &Inputs {
                imu: &imu_a,
                mag: &mag,
                gnss: if k % 100 == 0 { &gnss } else { &[] },
                ..Inputs::empty()
            },
        );
        iraksama += u32::from(events(&o).any(|e| e == Event::EstimatorDiverged));
        son = o;
    }
    (iraksama, son)
}

#[test]
fn kestirim_hazirken_de_arm_reddedilir_neden_degisir() {
    let mut a = ap();
    let (iraksama, o) = duragan_kos(&mut a, 0, 500, 0.0);
    assert_eq!(iraksama, 0);
    assert!(o.state.flags.supports_attitude_control());
    assert!(o.state.is_finite());
    let c = [cmd(CommandSource::GroundStation, Command::Arm)];
    let o = a.step(
        t(500_000),
        &Inputs {
            commands: &c,
            ..Inputs::empty()
        },
    );
    assert_eq!(a.mode(), FlightMode::Disarmed);
    assert!(o.actuators.motors.iter().all(|m| *m == 0.0));
    assert!(events(&o).any(|e| e
        == Event::ArmRejected {
            reason: RejectReason::ModeUnsupportedForVehicle
        }));
    assert!(!events(&o).any(|e| e
        == Event::ArmRejected {
            reason: RejectReason::EstimatorNotReady
        }));
}

#[test]
fn kestirimci_iraksamasi_olay_uretir() {
    let mut a = ap();
    let (iraksama, o) = duragan_kos(&mut a, 0, 3000, 0.0);
    assert_eq!(iraksama, 0);
    assert!(o.state.flags.supports_position_control());
    // GNSS 1 km kayar ve öyle kalır: kapı reddeder, 5 s sonra filtre GNSS'e
    // sıfırlanır ve bu tek bir ıraksama olayı olarak raporlanır.
    let (iraksama, o) = duragan_kos(&mut a, 3000, 6000, 1000.0);
    assert_eq!(iraksama, 1);
    assert!((o.state.pos_ned_m.x - 1000.0).abs() < 5.0);
    assert!(o.state.is_finite());
}
