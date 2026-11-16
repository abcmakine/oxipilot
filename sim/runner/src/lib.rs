// SPDX-License-Identifier: GPL-3.0-or-later
//! SITL koşucusu.
//!
//! Fizik, araç modeli, sensör modelleri ve çekirdek **lockstep** koşar: her
//! adımda sensörler örneklenir, `Autopilot::step()` çağrılır, çıkan motor
//! komutları araç modeline, oradan fiziğe gider. Gerçek zaman beklenmez;
//! simülasyon işlemcinin izin verdiği hızda ilerler (hızlandırılmış zaman).
//! Bu, ADR-0003'ün "zaman argümandır" kuralının doğrudan kazancıdır.
//!
//! Simülasyon tipleri (Apache `sim-*`) ile çekirdek tipleri (GPL
//! `core-types`) arasındaki dönüşüm bu crate'te yapılır; bu yüzden bu crate
//! GPL'dir (ADR-0004 güncellemesi).
//!
//! Şimdilik fizik ve kontrol aynı frekansta (1:1) koşar. Fizik alt adımları
//! (ör. 4 kHz fizik / 1 kHz kontrol) gerektiğinde eklenecek.
//!
//! [`Sim::set_log`] verilirse her adımın girdisi ve çıktısı girdi-tam log
//! şemasında (`oxi-log`, ADR-0006) yazılır; `replay` aracı bu logu çekirdekte
//! yeniden koşturur.
//!
//! [`scenario`] modülü TOML senaryo dosyalarını (zamanlı arıza enjeksiyonu +
//! yapılandırılmış doğrulamalar) bu simülasyon üzerinde koşturur.

use std::io::{self, Write};

use core_autopilot::{Autopilot, Config};
use core_types::{
    BaroSample, Command, CommandSource, ComplianceConfig, GnssFix, GnssFixType, ImuSample, Inputs,
    MagSample, MissionItem, Outputs, ParamId, ParamUpdate, ParamValue, RcInput, RemoteIdReport,
    SensorId, Severity, StampedCommand, Timestamp, Vec3,
};
use sim_physics::{BodyState, Environment, V3};
use sim_sensors::{BaroReading, GeoOrigin, GnssReading, ImuReading, MagReading, SensorSuite};
use sim_vehicles::{QuadParams, QuadX};

/// Koşu yapılandırması.
#[derive(Clone, Copy, Debug)]
pub struct SimConfig {
    /// Simüle edilecek süre, s.
    pub duration_s: f32,
    /// Ana tohum: sensör gürültüleri ve çekirdek RNG'si bundan türetilir.
    pub seed: u64,
    /// Başlangıç yüksekliği, m.
    pub initial_alt_m: f32,
    /// Kontrol ve fizik frekansı, Hz.
    pub rate_hz: f32,
    /// Yerel NED başlangıcı.
    pub origin: GeoOrigin,
    /// Ortam.
    pub env: Environment,
    /// Araç.
    pub quad: QuadParams,
    /// Rüzgâr esintisi (ortalama rüzgâr `env.wind_ned_mps` üstüne).
    pub gust: GustConfig,
    /// Compliance configuration of the autopilot (geofence, Remote ID).
    pub compliance: ComplianceConfig,
}

/// Esinti modeli: eksen başına birinci derece Gauss-Markov süreci.
///
/// `x_{k+1} = a·x_k + σ·√(1−a²)·n_k`, `a = e^{−dt/τ}`: durağan standart
/// sapma `σ`, korelasyon süresi `τ`. Dikey eksen yatayın yarısı σ ile.
/// Tohumludur (koşu tohumundan türetilir), yani deterministiktir.
#[derive(Clone, Copy, Debug, PartialEq, Default)]
pub struct GustConfig {
    /// Yatay esinti standart sapması, m/s (0: esinti yok).
    pub sigma_mps: f32,
    /// Korelasyon süresi, s.
    pub tau_s: f32,
}

impl Default for SimConfig {
    fn default() -> Self {
        Self {
            duration_s: 10.0,
            seed: 1,
            initial_alt_m: 0.0,
            rate_hz: 1000.0,
            origin: GeoOrigin::default(),
            env: Environment::default(),
            quad: QuadParams::quad_x_2kg(),
            gust: GustConfig::default(),
            compliance: ComplianceConfig::sitl(),
        }
    }
}

/// Bir adımın kaydı.
#[derive(Clone, Copy, Debug)]
pub struct StepRecord {
    /// Adım zamanı, µs.
    pub t_us: u64,
    /// Adım sonrası gerçek durum.
    pub truth: BodyState,
    /// Bu adımda çekirdeğe verilen IMU örneği.
    pub imu: Option<ImuSample>,
    /// Çekirdeğin çıktısı.
    pub outputs: Outputs,
    /// Bu adımda yere değdiyse çarpma hızı, m/s.
    pub impact_speed_mps: Option<f32>,
    /// Bu adımda çekirdeğe örnek verildi mi: `[imu, baro, gnss, mag]`.
    pub sampled: [bool; 4],
}

/// Koşu özeti.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Summary {
    /// Adım sayısı.
    pub steps: u64,
    /// Simüle edilen süre, s.
    pub sim_time_s: f32,
    /// İlk yere değme: `(zaman s, çarpma hızı m/s)`.
    pub touchdown: Option<(f32, f32)>,
    /// Ulaşılan en yüksek irtifa, m.
    pub max_alt_m: f32,
    /// Önem derecesine göre olay sayıları: `[bilgi, uyarı, kritik]`.
    pub events: [u32; 3],
    /// Kapasite aşımıyla düşen olay sayısı.
    pub dropped_events: u32,
    /// Çekirdeğe verilen örnek sayıları: `[imu, baro, gnss, mag]`.
    pub samples: [u64; 4],
    /// Görülen en büyük motor komutu.
    pub max_motor_cmd: f32,
}

/// Lockstep simülasyon.
pub struct Sim {
    cfg: SimConfig,
    body: BodyState,
    quad: QuadX,
    sensors: SensorSuite,
    ap: Autopilot,
    period_us: u64,
    k: u64,
    sample_counts: [u64; 4],
    imu_corrupt: bool,
    log: Option<LogSink>,
    motor_override: Option<[f32; 8]>,
    rc_sticks: Option<[u16; 4]>,
    remote_id: Option<RemoteIdReport>,
    gust: V3,
    gust_rng: sim_sensors::SimRng,
    rc_next_us: u64,
    pending: Vec<StampedCommand>,
    pending_params: Vec<ParamUpdate>,
    pending_mission: Option<Vec<MissionItem>>,
    watchdog: watchdog::VirtualWatchdog,
    /// Fault injection: the core is not stepped before this time (a hang).
    hung_until_us: Option<u64>,
    /// Last core output; held on the actuators while the core hangs.
    last_outputs: Outputs,
    watchdog_resets: u32,
}

/// RC çerçeve periyodu (50 Hz, SBUS/CRSF'nin alt sınırı).
const RC_PERIOD_US: u64 = 20_000;

/// Log hedefi. İlk yazma hatasından sonra yazmayı bırakır ve hatayı
/// [`Sim::finish_log`]'a saklar: simülasyon log yüzünden durmaz, ama hata
/// sessizce kaybolmaz.
struct LogSink {
    w: Box<dyn Write>,
    err: Option<io::Error>,
    /// Steps go into blocks (ADR-0013); a block ends before each `OUTPUTS`.
    block: Box<oxi_log::BlockWriter<{ oxi_log::RECOMMENDED_BUF }>>,
    /// `OUTPUTS` every this many steps (1: every step).
    out_every: u64,
    k: u64,
}

impl LogSink {
    fn raw(&mut self, bytes: &[u8]) {
        if self.err.is_none()
            && let Err(e) = self.w.write_all(bytes)
        {
            self.err = Some(e);
        }
    }

    fn flush_block(&mut self) {
        let frame = self.block.finish().to_vec();
        self.raw(&frame);
    }

    /// One step; outputs when due.
    fn step(&mut self, t: Timestamp, inputs: &Inputs<'_>, o: &Outputs) {
        if self.block.push(t, inputs).is_err() {
            self.flush_block();
            if self.block.push(t, inputs).is_err() {
                self.err = Some(io::Error::other("log: one step does not fit a block"));
            }
        }
        self.k += 1;
        if self.k.is_multiple_of(self.out_every.max(1)) {
            self.flush_block();
            self.write(|b| oxi_log::write_outputs(o, b));
        }
    }

    fn write(&mut self, enc: impl FnOnce(&mut [u8]) -> Result<usize, oxi_log::EncodeError>) {
        if self.err.is_some() {
            return;
        }
        let mut buf = [0u8; oxi_log::RECOMMENDED_BUF];
        let r = enc(&mut buf)
            .map_err(|e| io::Error::other(format!("log kodlama: {e:?}")))
            .and_then(|n| self.w.write_all(&buf[..n]));
        if let Err(e) = r {
            self.err = Some(e);
        }
    }
}

impl Sim {
    /// Kurar.
    #[must_use]
    #[allow(
        clippy::cast_possible_truncation,
        clippy::cast_sign_loss,
        reason = "periyot pozitif"
    )]
    pub fn new(cfg: SimConfig) -> Self {
        // The core knows the frame (as FRAME_TYPE tells the firmware), not
        // the simulated vehicle's mass or motors.
        let frame = core_vehicle::Frame::from_code(i32::from(cfg.quad.frame))
            .unwrap_or(core_vehicle::Frame::QuadX);
        let ap_cfg = Config {
            loop_rate_hz: cfg.rate_hz,
            rng_seed: cfg.seed,
            compliance: cfg.compliance,
            vehicle: core_vehicle::Vehicle::Multirotor(
                core_vehicle::MultirotorParams::reference_on(frame),
            ),
            ..Config::sitl()
        };
        Self {
            body: BodyState::at_altitude(cfg.initial_alt_m),
            quad: QuadX::new(cfg.quad),
            sensors: SensorSuite::new(cfg.seed, cfg.origin),
            ap: Autopilot::new(ap_cfg),
            period_us: (1e6 / cfg.rate_hz) as u64,
            k: 0,
            sample_counts: [0; 4],
            imu_corrupt: false,
            log: None,
            motor_override: None,
            rc_sticks: None,
            remote_id: None,
            gust: V3::ZERO,
            gust_rng: sim_sensors::SimRng::new(cfg.seed ^ 0x6057_0000_0000_0001),
            rc_next_us: 0,
            pending: Vec::new(),
            pending_params: Vec::new(),
            pending_mission: None,
            watchdog: watchdog::VirtualWatchdog::new(watchdog::WATCHDOG_TIMEOUT_US, 0),
            hung_until_us: None,
            last_outputs: Outputs::default(),
            watchdog_resets: 0,
            cfg,
        }
    }

    /// Bundan sonraki adımları `w`'ye girdi-tam log olarak yazar. Başlık
    /// hemen yazılır.
    ///
    /// # Errors
    ///
    /// Başlık yazılamazsa.
    pub fn set_log(&mut self, w: Box<dyn Write>) -> io::Result<()> {
        let c = self.ap.config();
        let params = core_autopilot::params::for_replay_log(&c.params);
        let h = oxi_log::LogHeader {
            loop_rate_hz: c.loop_rate_hz,
            rng_seed: c.rng_seed,
            vehicle: c.vehicle,
            compliance: c.compliance,
            params,
            reset_cause: c.reset_cause,
            board_outputs: c.board_outputs,
            platform_fault: c.platform_fault,
        };
        let mut sink = LogSink {
            w,
            err: None,
            block: Box::default(),
            out_every: 1,
            k: 0,
        };
        sink.write(|b| oxi_log::write_header(&h, b));
        if let Some(e) = sink.err.take() {
            return Err(e);
        }
        self.log = Some(sink);
        Ok(())
    }

    /// Writes `OUTPUTS` only every `n`-th step (ADR-0013 thinning; 1, the
    /// default, keeps every step's outputs for an exact comparison).
    pub fn set_log_outputs_every(&mut self, n: u64) {
        if let Some(l) = &mut self.log {
            l.out_every = n.max(1);
        }
    }

    /// Logu boşaltır ve kapatır; koşu sırasında oluşan ilk yazma hatasını
    /// döner.
    ///
    /// # Errors
    ///
    /// Koşu sırasında veya boşaltırken oluşan yazma hatası.
    pub fn finish_log(&mut self) -> io::Result<()> {
        match self.log.take() {
            None => Ok(()),
            Some(mut s) => {
                // The last block has no OUTPUTS after it; write it now.
                s.flush_block();
                match s.err {
                    Some(e) => Err(e),
                    None => s.w.flush(),
                }
            }
        }
    }

    /// Gerçek durum.
    #[must_use]
    pub const fn truth(&self) -> &BodyState {
        &self.body
    }

    /// Çekirdek (tanılama ve testler için salt okunur).
    #[must_use]
    pub const fn autopilot(&self) -> &Autopilot {
        &self.ap
    }

    /// Araç modeli.
    #[must_use]
    pub const fn vehicle(&self) -> &QuadX {
        &self.quad
    }

    /// Araç modeli (ör. testte motorları hover hızından başlatmak için).
    pub fn vehicle_mut(&mut self) -> &mut QuadX {
        &mut self.quad
    }

    /// Motor komutlarını çekirdekten bağımsız olarak sabitler (`None`:
    /// çekirdeğin komutu geçerli).
    ///
    /// Kontrolcü yokken (Faz 0) kestirimciyi uçuşta doğrulamanın yolu budur:
    /// "hover komutu ile sabit motor" senaryosu. Çekirdeğin girdisi ve çıktısı
    /// değişmez, log ve replay etkilenmez; yalnızca araç modeline giden komut
    /// değişir.
    pub fn set_motor_override(&mut self, cmd: Option<[f32; 8]>) {
        self.motor_override = cmd;
    }

    /// RC vericisini ayarlar: AETR sırasında (roll, pitch, gaz, yaw) µs
    /// değerleri, 1000..2000. `None` verici kapalı demektir (çerçeve gelmez;
    /// RC kaybı senaryoları). Çerçeveler 50 Hz'de çekirdeğe gider.
    pub fn set_rc(&mut self, sticks: Option<[u16; 4]>) {
        self.rc_sticks = sticks;
    }

    /// Simulated Remote ID transmitter: the report given to the core every
    /// step; `None` = no transmitter (silence).
    pub fn set_remote_id(&mut self, report: Option<RemoteIdReport>) {
        self.remote_id = report;
    }

    /// Bir sonraki adımın zamanı, µs.
    #[must_use]
    pub const fn step_index_us(&self) -> u64 {
        self.k * self.period_us
    }

    /// Bir sonraki adımda çekirdeğe yer istasyonu komutu gönderir.
    pub fn send_command(&mut self, command: Command) {
        self.pending.push(StampedCommand {
            t: Timestamp::from_micros(self.k * self.period_us),
            source: CommandSource::GroundStation,
            command,
        });
    }

    /// Uploads a mission at the next step (ground station MISSION_*).
    pub fn upload_mission(&mut self, items: Vec<MissionItem>) {
        self.pending_mission = Some(items);
    }

    /// Queues a parameter change for the next step (ground station
    /// `PARAM_SET`).
    pub fn set_param(&mut self, id: ParamId, value: ParamValue) {
        self.pending_params.push(ParamUpdate {
            t: Timestamp::from_micros(self.k * self.period_us),
            id,
            value,
        });
    }

    /// Sensör takımı (arıza enjeksiyonu için değiştirilebilir).
    pub fn sensors_mut(&mut self) -> &mut SensorSuite {
        &mut self.sensors
    }

    /// `true` iken IMU örnekleri çekirdeğe bozuk (NaN) verilir: çekirdeğin
    /// makullük testini sınayan arıza enjeksiyonu. Sensör modelinin gürültü
    /// dizisi değişmez; bozulma çekirdeğe giden yolda uygulanır.
    pub fn set_imu_corrupt(&mut self, on: bool) {
        self.imu_corrupt = on;
    }

    /// Fault injection: the core stops running for `for_us` from the next
    /// step (a hung loop). Actuators hold the last output, as a stuck MCU's
    /// timers would. Longer than the watchdog timeout, the virtual watchdog
    /// restarts the autopilot.
    pub fn hang_core(&mut self, for_us: u64) {
        self.hung_until_us = Some(self.k * self.period_us + for_us);
    }

    /// How many times the virtual watchdog restarted the autopilot.
    #[must_use]
    pub const fn watchdog_resets(&self) -> u32 {
        self.watchdog_resets
    }

    /// Restart after a watchdog expiry: a fresh core told why it started,
    /// motors stopped. The input log ends here (a new boot is a new log).
    fn watchdog_restart(&mut self, t_us: u64) {
        let cfg = Config {
            reset_cause: core_types::ResetCause::Watchdog,
            ..*self.ap.config()
        };
        self.ap = Autopilot::new(cfg);
        self.hung_until_us = None;
        self.last_outputs = Outputs::default();
        self.watchdog.feed(t_us);
        self.watchdog_resets += 1;
        self.log = None;
    }

    /// Bir lockstep adımı.
    #[allow(clippy::cast_precision_loss, reason = "periyot küçük")]
    pub fn step(&mut self) -> StepRecord {
        let t_us = self.k * self.period_us;
        let dt = self.period_us as f32 * 1e-6;
        let mut env = self.cfg.env;
        let g = self.cfg.gust;
        if g.sigma_mps > 0.0 && g.tau_s > 0.0 {
            let a = (-dt / g.tau_s).exp();
            let b = g.sigma_mps * (1.0 - a * a).sqrt();
            let n = V3::new(
                self.gust_rng.gaussian(),
                self.gust_rng.gaussian(),
                0.5 * self.gust_rng.gaussian(),
            );
            self.gust = self.gust * a + n * b;
            env.wind_ned_mps += self.gust;
        }

        let r = self.sensors.sample(t_us, &self.body, &env);
        let sampled = [
            r.imu.is_some(),
            r.baro.is_some(),
            r.gnss.is_some(),
            r.mag.is_some(),
        ];
        for (n, got) in self.sample_counts.iter_mut().zip(sampled) {
            *n += u64::from(got);
        }
        let corrupt = self.imu_corrupt;
        let imu = r.imu.map(to_imu).map(|mut s| {
            if corrupt {
                s.gyro_rps = Vec3::new(f32::NAN, f32::NAN, f32::NAN);
            }
            s
        });
        let (imu_a, baro_a, gnss_a, mag_a) = (
            imu.map(|s| [s]),
            r.baro.map(|s| [to_baro(s)]),
            r.gnss.map(|s| [to_gnss(s)]),
            r.mag.map(|s| [to_mag(s)]),
        );
        let rc = match self.rc_sticks {
            Some(sticks) if t_us >= self.rc_next_us => {
                self.rc_next_us = t_us + RC_PERIOD_US;
                let mut r = RcInput {
                    t: Timestamp::from_micros(t_us),
                    channel_count: 4,
                    ..RcInput::default()
                };
                r.channels[..4].copy_from_slice(&sticks);
                Some(r)
            }
            _ => None,
        };
        let commands = core::mem::take(&mut self.pending);
        let params = core::mem::take(&mut self.pending_params);
        let mission = self.pending_mission.take();
        let inputs = Inputs {
            imu: imu_a.as_ref().map_or(&[], |a| a),
            baro: baro_a.as_ref().map_or(&[], |a| a),
            gnss: gnss_a.as_ref().map_or(&[], |a| a),
            mag: mag_a.as_ref().map_or(&[], |a| a),
            rc,
            commands: &commands,
            params: &params,
            remote_id: self.remote_id,
            mission: mission.as_deref(),
            ..Inputs::empty()
        };

        let t = Timestamp::from_micros(t_us);
        let hung = self.hung_until_us.is_some_and(|until| t_us < until);
        if !hung {
            self.hung_until_us = None;
        }
        if hung && self.watchdog.expired(t_us) {
            self.watchdog_restart(t_us);
        }
        let outputs = if self.hung_until_us.is_some() {
            self.last_outputs
        } else {
            let o = self.ap.step(t, &inputs);
            self.watchdog.feed(t_us);
            if let Some(log) = &mut self.log {
                log.step(t, &inputs, &o);
            }
            self.last_outputs = o;
            o
        };

        let m = &outputs.actuators.motors;
        let n = sim_vehicles::frames::geometry(self.quad.params.frame).len();
        let mut cmd = [0.0f32; 8];
        cmd[..n].copy_from_slice(&m[..n]);
        let cmd = self.motor_override.unwrap_or(cmd);
        let wrench = self.quad.update(&cmd[..n], &self.body, &env, dt);
        let info = sim_physics::step(&mut self.body, &self.quad.body_params(), &env, &wrench, dt);

        self.k += 1;
        StepRecord {
            t_us,
            truth: self.body,
            imu,
            outputs,
            impact_speed_mps: info.touched_down.then_some(info.impact_speed_mps),
            sampled,
        }
    }

    /// Yapılandırılan süre boyunca koşar.
    pub fn run(&mut self) -> Summary {
        self.run_with(|_| {})
    }

    /// Koşar ve her adımın kaydını `on_step`'e verir.
    #[allow(
        clippy::cast_possible_truncation,
        clippy::cast_sign_loss,
        reason = "adım sayısı küçük"
    )]
    pub fn run_with(&mut self, mut on_step: impl FnMut(&StepRecord)) -> Summary {
        let steps = (self.cfg.duration_s * self.cfg.rate_hz) as u64;
        let mut sum = Summary::start(self);
        for _ in 0..steps {
            let rec = self.step();
            sum.record(&rec);
            on_step(&rec);
        }
        sum.finish(self);
        sum
    }
}

impl Summary {
    /// Koşu başında, `sim`'in mevcut durumuyla.
    fn start(sim: &Sim) -> Self {
        Self {
            max_alt_m: sim.body.altitude_m(),
            ..Self::default()
        }
    }

    /// Bir adımı özete katar.
    #[allow(clippy::cast_precision_loss, reason = "süreler küçük")]
    fn record(&mut self, rec: &StepRecord) {
        let o = &rec.outputs;
        self.steps += 1;
        self.max_alt_m = self.max_alt_m.max(rec.truth.altitude_m());
        if let (None, Some(v)) = (self.touchdown, rec.impact_speed_mps) {
            self.touchdown = Some((rec.t_us as f32 * 1e-6, v));
        }
        for (_, e) in o.events.iter() {
            let i = match e.severity() {
                Severity::Info => 0,
                Severity::Warning => 1,
                Severity::Critical => 2,
            };
            self.events[i] += 1;
        }
        self.dropped_events += u32::from(o.events.dropped());
        self.max_motor_cmd = o
            .actuators
            .motors
            .iter()
            .fold(self.max_motor_cmd, |a, &b| a.max(b));
    }

    /// Koşu sonunda süreyi ve örnek sayılarını yazar.
    #[allow(clippy::cast_precision_loss, reason = "adım sayısı küçük")]
    fn finish(&mut self, sim: &Sim) {
        self.sim_time_s = self.steps as f32 / sim.cfg.rate_hz;
        self.samples = sim.sample_counts;
    }
}

// ------------------------------------------------------------ tip dönüşümü

fn v3(v: V3) -> Vec3 {
    Vec3::new(v.x, v.y, v.z)
}

fn to_imu(r: ImuReading) -> ImuSample {
    ImuSample {
        t: Timestamp::from_micros(r.t_us),
        id: SensorId(0),
        gyro_rps: v3(r.gyro_rps),
        accel_mps2: v3(r.accel_mps2),
        temp_c: r.temp_c,
    }
}

fn to_baro(r: BaroReading) -> BaroSample {
    BaroSample {
        t: Timestamp::from_micros(r.t_us),
        id: SensorId(0),
        pressure_pa: r.pressure_pa,
        temp_c: r.temp_c,
    }
}

fn to_gnss(r: GnssReading) -> GnssFix {
    GnssFix {
        t: Timestamp::from_micros(r.t_us),
        id: SensorId(0),
        fix_type: GnssFixType::Fix3d,
        lat_1e7: r.lat_1e7,
        lon_1e7: r.lon_1e7,
        alt_mm: r.alt_mm,
        vel_ned_mps: v3(r.vel_ned_mps),
        h_acc_m: r.h_acc_m,
        v_acc_m: r.v_acc_m,
        s_acc_mps: r.s_acc_mps,
        satellites: r.satellites,
        // Simülasyonda UTC yok; Remote ID testleri geldiğinde senaryo verecek.
        utc_us: 0,
    }
}

fn to_mag(r: MagReading) -> MagSample {
    MagSample {
        t: Timestamp::from_micros(r.t_us),
        id: SensorId(0),
        field_gauss: v3(r.field_gauss),
    }
}

pub mod external;
pub mod mavlink_link;
pub mod scenario;
pub mod watchdog;

#[cfg(test)]
mod tests;
#[cfg(test)]
mod tests_compliance;
#[cfg(test)]
mod tests_estimator;
#[cfg(test)]
mod tests_flight;
#[cfg(test)]
mod tests_mission;
#[cfg(test)]
mod tests_timing;
#[cfg(test)]
mod tests_watchdog;
