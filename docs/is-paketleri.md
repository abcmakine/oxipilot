# İş paketleri panosu

Planın (`docs/plan/otopilot-proje-plani.md`) Faz 0 maddeleri uygulanabilir iş
paketlerine bölünmüştür. **Bu dosya projenin tek doğruluk kaynağıdır:** bir
paketin durumu burada güncellenmeden kapatılmış sayılmaz.

Paket sırası bağlayıcıdır (plan §7): altyapı önce, algoritma sonra. Ters
çevrildiğinde altyapı hiçbir zaman geri dönüp yazılmıyor.

## Faz 0 — Temel

| # | Paket | Durum | Çıktı |
|---|---|---|---|
| A0 | Depo iskeleti, lisans katmanları, ADR'ler | **bitti** | 26 crate'lik workspace, ADR-0001..0009, SPDX politikası, F405'te derlenen boş firmware (flash 1148 B / RAM 0 B) |
| A1 | `core-types`: zaman, birimler, `Inputs`/`Outputs` | **bitti** | 14 modül, 54 test, `no_std` + thumbv7em doğrulandı |
| A2 | `Autopilot::step()` sözleşmesi (iskelet) | **bitti** | Yeni `core-autopilot` crate'i, 13 test; firmware'e bağlı, flash 3284 B / statik RAM 0 B |
| A3 | HAL trait yüzeyi | **bitti** | `oxi-hal`: 8 grup, zorunlu ~25 fonksiyon; embedded-hal/io yeniden kullanıldı (ADR-0010); mock'lar; 15 test |
| A4 | Statik mesaj bus | **bitti** | `oxi-bus`: konu = struct alanı, halka arabellek, abone başına imleç, kayıp sayacı; 10 test; firmware'e bağlı |
| A5 | `sim/physics` + `sim/runner` | **bitti** | 6DOF fizik, X-quad modeli, IMU/baro/GNSS/mag modelleri, lockstep koşucu (~1800x gerçek zaman); 31 test |
| A6 | Girdi-tam log şeması + `logdec` + `replay` | **bitti** (`logdec` ertelendi) | `oxi-log`: elle yazılmış ikili şema, CRC'li çerçeve, bozuk bölümden kurtarma; `sim-runner --log`; `replay` (tolerans bantlı karşılaştırma); 15 test |
| A7 | Senaryo formatı + koşucu + arıza enjeksiyonu | **bitti** | TOML senaryo şeması (`[scenario]`/`[[events]]`/`[[assert]]`), `sim-runner --scenario`, sensör kapatma/dropout/bozma, 4 regresyon senaryosu, `senaryo` CI kapısı; 13 test |
| A8 | Kart tanımı + `mcu/stm32f405.toml` + `boardlint` | **bitti** (MCU tablosu doğrulanmadı) | `oxi-board` şeması (`no_std` değer tipleri + `std` ayrıştırma/lint), ADR-0008 seviye 1-2, timer/DMA kısıt araması, `boards/ornek-f405.toml`, `boardlint` CI kapısı; 23 test |
| A9 | Sürücü manifesti + `build.rs` enum üretici | **bitti** (gerçek sürücü yok) | `oxi-drivers`: `Imu` trait'i, `manifest.toml` → `ImuDevice` enum + `create()` + match blokları, `tier0`/`tier1` filtresi, bus işlem izi oynatıcısı (`TraceSpi`), mock IMU; 14 test; `nostd` kapısında |
| A10 | CI kapıları | **kısmen** | `tools/ci/kapilar.sh` + GitHub Actions: biçim, clippy, test, no_std, bağımlılık yönü, lisans, yasaklı kalıplar, F405 boyutu; A7/A8 ile senaryo ve boardlint kapıları eklendi. Golden log kapısı, ilk gerçek uçuş logları gelince |
| A11 | `core-math` + InEKF (host'ta, SITL doğrulamalı) | **bitti** | `core-math` (Mat, SO(3), SE₂(3), 22 test); `core-estimator`: SE₂(3) üzerinde sağ-değişmez EKF + gyro/ivme bias'ı, GNSS/baro/mag füzyonu, ıraksama tespiti (12 test); `step()`'e bağlı; SITL'de gerçek duruma karşı 5 test, replay toleranssız birebir |

**Faz 0 kapısı:** F405'te derlenen boş firmware ✔, ölçülmüş taban bütçe ✔,
çalışan boyut bütçesi kapısı ✔ (A10; eşik şimdilik fiziksel sınır), SITL'de doğrulanmış InEKF ✔ (A11), lint'lenen
ilk kart tanımı ✔ (A8; MCU tablosu ST belgelerine karşı henüz doğrulanmadı).

## Faz 1 — İlk uçuş

Donanım gerektiren kalemler (STM32F4 portu, sürücüler, uçuş) proje sahibinin
tezgâhını bekler; SITL'de yapılabilenler önce gelir.

| # | Paket | Durum | Çıktı |
|---|---|---|---|
| F1 | Stabilize: araç + tahsis + INDI + arm/RC failsafe (SITL) | **bitti** | `core-vehicle` (QuadX, motor modeli, güvenli durum), `core-allocation` (öncelikli doyum), `core-control` (yönelim P + INDI + dikey hız PI), arm koşulları, RC kaybında kontrollü iniş + otomatik disarm; SITL'de gerçek duruma karşı 4 uçuş testi; log şeması v2 |
| F2 | AltHold + genel iniş/kalkış tespiti + otomatik disarm | **bitti** | AltHold (çubuk ortada irtifa tutma, dışında 2.5/1.5 m/s hız), Stabilize/AltHold/failsafe ortak iniş tespiti, yerde moment kesme, rölantide 5 s sonra disarm; 3 yeni SITL testi |
| F3 | Dış simülatör köprüsü (`oxi-simlink`) + JSBSim | **bitti** (Gazebo bekliyor) | Lockstep UDP protokolü (Apache), `sim-runner --external` + yerleşik AltHold profili, referans adaptör (CI), JSBSim quad modeli + Python adaptörü; JSBSim'de tam profil uçuldu, log replay'de tolerans 0; `jsbsim` CI kapısı |
| F4 | Model hatası ve esinti dayanıklılığı (SITL) | **bitti** | Sim'e tohumlu Gauss-Markov esinti (`SimConfig.gust`) ve motor başına itki çarpanı (`QuadParams.thrust_scale`); bozuk araç, sert esinti, zayıf motor ve RC kaybı testleri; çekirdek nominal aracı bilir |
| F5 | PositionHold + konumda failsafe inişi | **bitti** | Konum P → yatay hız PI → ivme → eğim kaskadı, çubukla 5 m/s hız, GNSS kaybında AltHold'a düşüş, RC kaybında olduğu yere iniş; 4 SITL testi; JSBSim profili PositionHold'a geçti |
| F6 | GNSS'siz yönelim: yardımcı ölçüm yokken sahte ölçümler | **bitti** | Yerde durağanken sıfır hız (ZUPT), uçuşta gevşek sabit konum; yatay bayraklar yalnızca gerçek GNSS'e bağlı; GNSS'siz arm + AltHold uçuşu; 2 SITL testi |
| F7 | Behaviour parity with PX4: failsafe chain and loss transitions | **done** (SITL) | On RC loss 5 s Hold (mode restored if RC returns) → Land → Descend; on position loss Altitude/Stabilized, on height loss Stabilized; 3 SITL tests. The two items left open here were done later: drag fusion in F8, Return in F10 |
| F8 | Multikopter sürükleme füzyonu (GNSS'siz hız bilgisi) | **bitti** | Yatay özgül kuvvet = -k·(Rᵀv)ₓᵧ + b_a; sayısal Jacobian (analitikle testli); uzun GNSS kaybında eğim hatası 8.4° → 0.26°; 2 SITL testi |
| F9 | Manyetometre kurtarması + jiroskop doyumu (x-io Fusion fikirleri) | **bitti** | 5 s kesintisiz manyetometre reddinde yaw sıfırlama + `HeadingReset` olayı; doymuş jiroskopta yönelim belirsizliği büyütülür; 2 birim testi; log şeması v4 |
| F10 | Return (RTL) + RC kaybı zincirinde Return | **bitti** | Ev konumu (arm anında veya yerde ilk geçerli konum), tırman → eve dön → bekle → in → disarm; RC kaybında Hold → Return → (yapılamıyorsa) Land/Descend; dönüşte konum kaybında yerinde alçalma; 4 yeni SITL testi |
| F11 | MAVLink 2 katmanı + SITL yer istasyonu bağlantısı | **bitti** | `oxi-mavlink` (Apache, no_std): çerçeve, CRC, kurtarmalı ayrıştırıcı, 7 mesaj; `sim-runner --mavlink` ile QGC/GCS bağlantısı (arm, mod, joystick, telemetri); 11 test. Gerçek QGC ile denenmedi |
| F12 | Drivers: ICM-42688-P, DPS310, BMP280, UBX, CRSF, SBUS, DShot | **done** (4 of 7 run on hardware) | Four manifest families (imu, baro, gnss, rc) generated by build.rs; trace player gained I2C and delay steps; boardlint checks sensor types and UART functions against the manifest; 55 driver tests + 1 boardlint test. The firmware now runs ICM-42688-P (F15b), DShot (F15c), DPS310 (F15f) and CRSF (F15k) on the GEPRC F405; BMP280 is selectable from the board image but not tried on hardware; UBX and SBUS have no firmware task yet (a port set to them is reported as `-`, no task) |
| F13 | Compliance v1: geofence that prevents breaches + Remote ID gate | **done** (SITL) | `core-compliance`: cylinder around home (zone 0 radius, zone 1 ceiling), buffer zone, speed/climb limits in AltHold/PositionHold/Return, forced Return (else Land) on breach with manual modes refused while outside, Remote ID Pending/Broadcasting/Failed gating arming; log schema v5; 13 unit + 4 SITL tests |
| F14a | Parameter table + MAVLink parameter protocol | **done** (SITL) | `oxi-params` (typed table, range/type/armed checks, CRC-checked storage image); 13 autopilot parameters (tilt, speeds, Return, failsafe, RC timeout) replacing constants; changes go through `Inputs::params` (logged); log schema v6 carries start-up values; PARAM_REQUEST_LIST/READ, PARAM_SET, PARAM_VALUE in `oxi-mavlink` and the SITL bridge; 10 + 3 unit, 5 SITL/bridge tests |
| F14b | Mission upload (MISSION_*) + Mission mode | **done** (SITL) | `core-mission` (atomic, validated store of up to 64 items: Takeoff, Waypoint, Land, Return); Mission mode in the core (PX4 rules: take-off first on the ground, RC loss -> failsafe, position loss -> land, hold at the end); shared global->local projection (`core_types::geo`); log schema v7; MAVLink upload/download/clear, MISSION_START, MISSION_CURRENT; 4 unit, 4 SITL, 3 bridge tests |
| B1 | Bench: real GEPRC F405 board (Betaflight) feeding the host core over MSP | **in progress** | Board identified (STM32F405, ICM-42688-P, DPS310, 16 MB flash, MAX7456); Betaflight config backed up to `Desktop/betaflight-yedek`; `boards/geprc-f405-hd.toml` passes boardlint; `tools/msp-bench` runs the estimator on the board's sensors over MSP (~46 Hz; Betaflight 2025 sends raw counts: 2048 per g, 16.4 per deg/s). Hand tilt: roll and pitch agree with Betaflight within 0.5 deg at rest (28.1 vs 28.0, 30.5 vs 30.5); logs replay bit-exact. Open: on-board probe of each pin, then F15 |
| F15a | Board image (ADR-0008 runtime board definition) | **done** | `oxi_board::image`: the host turns a linted board TOML into a CRC-checked binary image carrying every pin's alternate function and each motor's timer, channel and DMA slot from the boardlint solver; `no_std` decoder for the firmware; `boardlint --image-dir` writes one per board (CI builds them every PR). GEPRC image 173 B |
| F15b | Firmware on Embassy: boot reads the board image, IMU + 1 kHz loop + USB MAVLink, motors off | **done, flashed on GEPRC F405** | Boots from the board image (8 MHz crystal confirmed by USB working), ICM-42688-P created from the manifest and WHO_AM_I-checked, TIM6 1 kHz `step()` without async, USB CDC MAVLink (heartbeat, attitude 25 Hz, STATUSTEXT boot status + loop timing), reboot-to-DFU over MAVLink works. Measured step: 632 us typical, 869 us worst, 0 overruns (control crates at opt-level 3). Baro I2C and parameter storage, open at the time, were done in F15f and F15g |
| F15c | DShot600 to the ESCs | **done, on the bench** (2026-11-13) | CPU-timed DShot600 on the board image's motor pins from the control interrupt (~27 us per frame); `esc_frames` (host-tested): throttle only while armed, else stop; ESC beep on `COMMAND_LONG` 31010; worst step ~750 us, 0 overruns |
| F15d | Watchdog and reset cause | **done, on GEPRC F405** (2026-11-13) | IWDG 50 ms nominal, fed after every completed step; reset cause from RCC_CSR into the core and the log header (schema 8); arming refused after a watchdog or brown-out reset (`UnexpectedReset`); simulated in `sim-runner` (`Sim::hang_core`). Open: in-air restart policy |
| F15e | Estimator rate split (ADR-0012) | **done** | State and control at 1 kHz, covariance every 4th sample; typical step 405 → 181 us on the F405 |
| F15f | Barometer over I2C | **done, on GEPRC F405** (2026-11-13) | Register-level F4 I2C master (400 kHz, bounded waits), DPS310/BMP280 drivers, DPS310 read at 32 Hz in an I/O task and handed to the loop through a `Topic`; 99.4 kPa, 0 errors. Open (owner-level): the DPS310's low temperature reading on this chip |
| F15g | Parameters on the board | **done, on GEPRC F405** (2026-11-13) | MAVLink parameter protocol as in SITL; storage in flash sector 10, saved across a reset (`MAV_CMD_PREFLIGHT_STORAGE`, refused while armed) because a sector erase stalls code fetch |
| F15h | Firmware integrity stamp and boot CRC | **done, on GEPRC F405** (2026-11-13) | `oxi_board::fwstamp` + `fwstamp <bin>` after objcopy; the board checks its flash at boot (~20 ms); mismatch → CRITICAL STATUSTEXT and heartbeat; unstamped development flash reported as such |
| F15i | Worst-case step | **done, on GEPRC F405** | A fusion never forces a prediction and never shares a step with one; worst step 837 → 697 us with baro, 800 → 584 us without |
| F15j | Bench profile (owner's choices) | **done, on GEPRC F405** (2026-11-13) | `BENCH_PROFILE` (disarmed, next boot): regulated geofence, Remote ID not required, motors limited to 30 % (scaled since 2026-11-16, see the last row), disarm after 60 s armed, WARNING STATUSTEXT; log schema 9 |
| F15k | RC link: register-level USART with circular DMA, CRSF | **done, on GEPRC F405** (2026-11-14) | CRSF on USART2 at 420 kbaud by circular DMA (an interrupt receiver lost bytes); device ping/info answered by the ExpressLRS 4.0.0 receiver, 0 bad frames; RC link telemetry (`RC_CHANNELS`) to the ground station. Channels into the core: ADR-0015 row |
| F15l | VTX over SmartAudio | **done, on GEPRC F405** (2026-11-14) | USART1 one-wire half-duplex, 4800 baud, 2 stop bits, pull-down, DMA receive; lowest listed power at boot (29 → 14 dBm, confirmed by the VTX's LEDs) |
| F15m | VTX power parameters | **done, on GEPRC F405** (2026-11-14) | `VTX_POWER` (mW, rounded down to a VTX level) and `VTX_LOW_DISARM`; live change 14 → 23 → 14 dBm verified |
| F15n | On-board flight log (ADR-0013) | **done, on GEPRC F405** (2026-11-14) | Lossless `BLOCK` frames (schema 10), writer policy `oxi_log::store` over the HAL `Storage`, W25Q driver on SPI2, writer in thread mode, I/O tasks on an interrupt executor; ~40 KB/s, 0 drops. Open: download over MAVLink, `logdec` |
| ADR-0014 | Serial port roles | **done, on GEPRC F405** (2026-11-14) | Board file states each UART's pins and inversion; `oxi_board::ports::check` is the one rule; `SERn_FUNC` is a role, receiver protocol in `RC_PROTO`, capability `SERn_ALLOW` (read-only); board image v2; refused choices reported at boot |
| Review 11-14 | Pre-flight review of firmware, platform, core, drivers | **done** (fixes) | Armed refusals for DFU and the watchdog test, heartbeat with armed flag and mode, position modes need a heading, failsafe without height, panic stops the loop. Still open as the review listed them (not re-checked since): mission waypoint skipped after an RC hold, home in the old frame after an estimator reset, unsynchronised IMU and loop clocks, telemetry rates by loop count, `Uart::write` timeout at 4800 baud, two devices on one SPI bus not refused by boardlint |
| Vehicle model | No vehicle questions: learned thrust gain | **done** (SITL) | `VEH_MASS`/`VEH_ARM`/`VEH_THRUST_MAX` removed; thrust gain learned in flight (`learn_thrust_gain`), touchdown detection survives a thrust ramp (`update_landed`); thrust-to-weight 1.6-6.5, 0.25-4 kg hold height within 0.1 m. Open: gain not stored across boots |
| ADR-0015 | Motor outputs, motor test, RC arm and modes | **done, on GEPRC F405** (2026-11-14) | `OUTn_FUNC`, `MOT_REV`, `MAV_CMD_DO_MOTOR_TEST`, `RC_MAP_*`, `RC_ARM_CH`, `RC_MODE_CH` + `RC_MODE1..6`; arm refusals and mode changes as STATUSTEXT; armed with RC on the bench: loop max 845 us, 0 overruns. `MOT_REV` not verified on hardware |
| LOG_MODE | Log encoding out of the control interrupt (ADR-0013 amendment) | **done, on GEPRC F405** (2026-11-15) | `LOG_MODE` normal (default, PX4-like rates) or replay (every input); log feed 331 → 20 us, ~13 KB/s |
| ADR-0016 | One firmware for every multirotor frame | **done** (SITL) | `FRAME_TYPE` quad X/+, hexa X/+, octo X/+; least-squares allocation; `OUTn_FUNC` defaults per frame; log schema 11. Frames other than quad X not flown on hardware; tricopter, coaxial and other vehicle classes not done |
| Audit 11-15 | Code against plan and book | **done** (fixes) | GCS arm/disarm/mode on the board (`COMMANDS`), parameter store 1024 → 2048 B with a build-time check, arm-switch disarm only on the ground, RC channel clash refuses arming, `VTX_BAND`/`VTX_CHANNEL`. Not verified on hardware: RC-loss failsafe while armed, VTX channel change |
| ADR-0017 | PX4-style switches, VTX for any transmitter, all UARTs, status LED | **done** (host-tested; flashed on GEPRC F405, 2026-11-16) | `RC_RTL_CH`, `RC_KILL_CH`; SmartAudio 1/2/2.1 and Tramp (`VTX_PROTO`, `VTX_LEVEL`, `VTX_FREQ`, `VTX_PIT`); UART4/5 driven; `[board] led`, board image v3. Tramp, SmartAudio 1/2, frequency, pit, Return and Kill switches host-tested only |
| IMU frame | IMU axes to FRD, level check for arming, Manual mode | **done, on GEPRC F405** (2026-11-16) | Chip z-up frame turned into FRD (`platform_embassy::board::rotate`); `NotLevel` arm refusal; bench limit scales into idle..30 %; `SERVO_OUTPUT_RAW`; Manual (rate) mode with `ACRO_RATE`, `ACRO_YAW_RATE`, `ACRO_EXPO`, `ACRO_EXPO_Y`. Every earlier board test ran on an upside-down estimate |
| Audit 2 | Cross-cutting audit of core, firmware and docs | **done** (host and SITL only; not flashed, 2026-11-16) | Platform faults block arming (`PlatformFault`, log schema 12), ground-station disarm refused in the air unless forced (`NotLanded`, param2 21196), manual-throttle landing rule, Betaflight `cw*` rotation names, exact MAVLink values, log off on a shared IMU bus, SmartAudio 2.1 power list. Nothing of it verified on the board yet |

## Boyut ölçüm geçmişi (F405, release, `opt-level = "z"`, LTO)

| Paket | Flash | Statik RAM | Not |
|---|---|---|---|
| A0 | 1148 B | 0 B | Boş firmware (vector table 1024 + text 124) |
| A2 | 3284 B | 0 B | `Autopilot::step()` bağlı (text 2244 + rodata 16); `Autopilot` yığında |
| A4 | 4516 B | 1136 B | + `static Topic<Outputs, 2>` (text 2340, data 1136); `Outputs` ≈ 568 B |
| A10 | 4968 B | 1136 B | + saat gerilemesinde durdurma komutlarının işlenmesi (text 2792) |
| A11 | 27820 B | 1136 B | + InEKF + `core-math` + `libm` (text 23964 + rodata 1696); firmware girdisi `black_box`'a alındı, aksi hâlde kestirimci ölü kod sayılıp ölçülmüyordu. Kestirimci `Autopilot` içinde yığında (~1.2 KB) |
| F1 | 36584 B | 1136 B | + araç, tahsis, INDI/dikey hız kontrolcüleri, Butterworth filtreleri |
| F2 | 37640 B | 1136 B | + AltHold, iniş/kalkış tespiti |
| F5 | 39256 B | 1136 B | + PositionHold (yatay hız PI, ivmeden eğim) |
| F6 | 39960 B | 1136 B | + GNSS yokken sahte ölçümler (ZUPT, sabit konum) |
| F7 | 40224 B | 1136 B | + failsafe Hold aşaması ve mod iadesi |
| F8 | 40936 B | 1136 B | + sürükleme füzyonu, sayısal Jacobian |
| F9 | 41296 B | 1136 B | + manyetometre kurtarması, jiroskop doyumu |
| F10 | 42376 B | 1136 B | + Return (RTL), ev konumu |
| F13 | 43928 B | 1136 B | + compliance module (geofence, Remote ID); drivers not linked yet |
| F14a | 48708 B | 1136 B | + parameter table (names and descriptions are in flash), parameter checks |
| F14b | 50988 B | 1136 B | + mission store and Mission mode |
| F15b | 101204 B | 10352 B | real firmware: Embassy, USB, platform layer, drivers; control crates at opt-level 3 for speed (the earlier rows measured the core alone at "z") |
| F15n | 135492 B | 35252 B | + on-board flight log (W25Q, writer in thread mode, I/O executor, 16 KB ring) |
| F15l | 120448 B | 13844 B | + SmartAudio VTX control, UART half-duplex options |
| F15k | 117616 B | 13412 B | + register-level USART with circular DMA, CRSF device ping/info, RC link telemetry |
| F15c | 114700 B | 12572 B | + DShot600 output (bitbang), ESC beep command, on-board bench and step timing |
| F15h | 110920 B | 12136 B | + firmware integrity stamp and boot CRC check |
| F15g | 110140 B | 12136 B | + parameter protocol and flash storage (RAM incl. 1 KB reset-surviving save buffer) |
| F15f | 105996 B | 10760 B | + I2C master, DPS310/BMP280 drivers, baro I/O task |
| F15e | 100996 B | 10436 B | estimator rate split (ADR-0012) |
| F15d | 99812 B | 10364 B | + IWDG watchdog and reset cause (after the block-sparse covariance, which shrank the step) |
| ADR-0014/0015 (2026-11-14) | 131540 B text + 11420 B rodata | - | ports, motor outputs, motor test, RC arm and modes |
| LOG_MODE (2026-11-15) | 132940 B + 11672 B | 27568 B bss | log encoding out of the control interrupt |
| ADR-0016 (2026-11-15) | 135500 B + 12252 B | 28600 B bss | frames |
| ADR-0017 (2026-11-16) | 141444 B + 13656 B | 28824 B bss | Tramp, SmartAudio 1/2, VTX levels, Return/Kill switches, UART4/5, LED |
| IMU frame, Manual (2026-11-16) | 144700 B + 14360 B | 29144 B bss | IMU FRD fix, NotLevel, Manual + expo, SERVO_OUTPUT_RAW, bench scaling |
| Audit 2 (2026-11-16) | 146476 B + 14464 B | 29144 B bss | platform-fault arming block, in-air disarm rule, audit fixes (not flashed) |
| Gyro calibration (2026-11-16) | 147596 B + 14536 B | 29144 B bss | calibration command, event and notices (not flashed) |
| Accel calibration (2026-11-16) | 150644 B + 15784 B | 29192 B bss | six-side calibration, 6 parameters (64) |

Bütçe: 1 MB flash / 128 KB SRAM. Ölçüm her PR'da `tools/ci/kapilar.sh boyut`
ile yapılır ve iş özetine yazılır. Eşik şimdilik fiziksel sınırdır
(`FLASH_BUTCE_B`, `RAM_BUTCE_B`); daraltmak bir bütçe kararıdır.

## A2 notları

- `Autopilot::step()` kestirimci olmadan dürüst davranır: arm ve uçuş komutları
  `EstimatorNotReady` ile reddedilir, aktüatörler daima güvenli durumdadır.
  Katmanlar eklendikçe yalnızca bu reddin koşulu daralır.
- Parametre tablosu yok: değişiklikler `ParamRejected` üretir (sessizce
  yutulmaz). Tablo A6 log şemasıyla birlikte gelecek.
- Firmware döngüsündeki yapay zaman **geçicidir** (Faz 1'de timer kesmesine
  taşınacak, ADR-0002); firmware şu hâliyle kart üstünde anlamlı bir iş yapmaz.

## A3 notları

- `oxi-hal` Apache-2.0 ve GPL crate'e bağımlı olamaz; bu yüzden zaman `u64` µs
  (ADR-0010). Bağımlılık ağacı: yalnızca `embedded-hal` 1.0 + `embedded-io` 0.6.
- DShot 1..=47 ESC komut aralığı gaz yolundan reddedilir; geçersiz yazma kısmi
  uygulanmaz. Bu kural trait sözleşmesindedir ve mock'ta testlidir.
- `hal-conformance` (hedefte koşan uygunluk paketi) henüz yok: gerçek bir MCU
  portu gerektirir, Faz 1 STM32F4 portuyla birlikte gelecek.

## A4 notları

- Bus çekirdeğin dışındadır: çekirdek `Inputs`/`Outputs` görür, bus platform
  görevlerini bağlar (sürücü → kontrol kesmesi → `Inputs`; `Outputs` →
  telemetri/log).
- Eşzamanlılık `critical-section` ile; `unsafe` yok. Kritik bölüm bir mesaj
  kopyası kadar sürer — `Outputs` (~568 B) için bu süre SIH'te ölçülecek.
- Eşzamanlı yayım/okuma testi release modda 30 koşuda kararlı: her mesaj ya
  alınıyor ya kayıp sayılıyor, sıra bozulmuyor.
- **A10'a devredilen bulgu:** `static` konular `.data`'ya düşüyor (başlangıç
  değeri `None` sıfır bit deseni değil), yani RAM kadar flash da harcanıyor
  (şu an 1136 B). Çözüm `MaybeUninit` ile `.bss`'e almak ve `unsafe`
  gerektiriyor; boyut kapısı kurulurken ölçümle karar verilecek.

## A5 notları

- Doğrulama analitik: 10 m serbest düşüş 1.444 s / 13.67 m/s (sürüklemesiz
  analitik 1.428 s / 14.0 m/s); düşüşte IMU ağırlıksızlık, yerde -9.81 okuyor;
  hover komutu 5 s'de irtifayı ±5 cm tutuyor; roll/pitch/yaw işaretleri testli.
- Hız (release, iskelet çekirdekle): 10 dk uçuş 0.33 s'de, ~1800x. Kestirimci
  ve kontrolcü geldikçe düşecek; her pakette yeniden ölçülecek.
- Determinizm: aynı tohum → adım adım aynı IMU, `Outputs` ve gerçek durum.
  Her sensörün kendi üreteci var; bir sensörü kapatmak diğerlerinin gürültü
  dizisini değiştirmiyor (testli).
- Arıza enjeksiyonu kancası hazır: her sensörde `enabled` ve `dropout_prob`
  çalışma zamanında değiştirilebilir (A7 senaryoları bunu kullanacak).
- **Açık:** motor yerleşimi `sim-vehicles::QUAD_X_*` tablosunda; `core-vehicle`
  tahsis geometrisi yazıldığında ikisini bağlayan tutarlılık testi eklenmeli.
- **Henüz modellenmeyen:** GNSS gecikmesi, ölçek hatası, kuantalama, sıcaklık
  bias'ı, yerde sekme/devrilme/sürtünme. Fizik ve kontrol 1:1 (alt adım yok).
- SIH: fizik `no_std` ve thumbv7em'de derleniyor, ama henüz MCU üzerinde
  koşturulmadı (gerçek kart gerektirir).

## A6 notları

- Kodlama elle yazılmıştır (proje sahibi kararı, 2026-10-31): dış bağımlılık
  yok. Little-endian, `f32` bit deseniyle (NaN dahil birebir). Enum etiketleri
  şemanın parçasıdır; kodlayıcıdaki `match`'ler joker kolsuzdur, yani
  `core-types`'a eklenen her varyant log şeması güncellenmeden derlenmez.
- Çerçeve: `A5 4C | tür | uzunluk u16 | yük | CRC-32`. Bozuk çerçeve atlanır,
  sonraki senkron aranır, atlanan bayt raporlanır. Kayıtlar: başlık (şema
  sürümü, döngü frekansı, RNG tohumu, DofSpec), adım (`t` + `Inputs`),
  `Outputs` (seyreltilebilir; yalnızca karşılaştırma için).
- Kodlama `no_std` ve tahsissizdir; adımı vektörlere çözmek (`LoggedStep`)
  `alloc` özelliği arkasındadır, firmware açmaz.
- `replay DOSYA [--tol X]`: çıkış 0 aynı, 1 fark, 2 bozuk/okunamaz.
  `step_duration` karşılaştırılmaz (platform ölçümü, deterministik değil).
  SITL→replay uçtan uca testi `cargo test` içinde koşar; ayrı CI kapısı
  gerekmedi.
- **Bant genişliği:** SITL'de adım başına ~330 B (çoğu `Outputs`), 1 kHz'de
  ~330 KB/s. Tier 0 için fazla: Faz 1'de `Outputs` seyreltilecek ve şema v2'de
  delta/değişken uzunluklu kodlama değerlendirilecek.
- **`logdec` ertelendi:** Apache-2.0 ve GPL `core-types` şemasını okuyamaz
  (ADR-0004). GPL'e geçirmek veya şemayı ayırmak proje sahibinin kararı.
- `EventQueue::add_dropped` eklendi: çözücü taşma sayacını birebir kurabilsin.

## A10 notları

- Kapıların mantığı `tools/ci/kapilar.sh` içindedir; GitHub Actions yalnızca
  sırayla çağırır. Yerelde `bash tools/ci/kapilar.sh [kapı...]`.
- Bağımlılık kapısı üç kuralı zorlar: `core-*` → `oxi-hal`/`platform-*`/
  `embassy*` yok; `core-compliance` yalnızca `core-types`'a bağımlı; Apache
  crate'lerin ağacında GPL yok. Her kural bilerek ihlal edilerek denendi ve
  yakalandı (dolaylı bağımlılık dahil).
- Lisans kapısı `cargo tree` lisans alanına bakar (GPL/MPL/SSPL/BUSL/EUPL/CDDL
  ve lisanssız paket reddedilir). `cargo-deny` daha ayrıntılıdır; bağımlılık
  sayısı arttığında geçilebilir.
- No-alloc doğrulaması şimdilik iki katmanlı: çekirdek `thumbv7em`'de
  global allocator olmadan derlenir ve `alloc` kullanımı yasaklı kalıptır.
- **Güvenlik düzeltmesi (A2 iskeleti):** saat geri gittiğinde `step()` erken
  dönüyor ve disarm/acil durdurma dahil hiçbir komutu işlemiyordu. Artık
  durdurma komutları (yetki ve onay kontrolleriyle) işlenir, diğer komutlar
  `RejectReason::ClockFault` ile, parametre değişiklikleri `ParamRejected` ile
  reddedilir; durum yine ilerlemez. 3 test eklendi.

## A7 notları

- Koşucu ayrı crate değil, `sim-runner`'ın `scenario` modülü ve
  `--scenario DOSYA|DİZİN` bayrağıdır. Gerekçe: lisans aynı (GPL, çekirdeği
  koşturur), arıza kancaları `Sim`'in iç alanlarına erişiyor, ayrı ikili
  aynı kurulum kodunu kopyalardı. Bağımlılık: `toml` + `serde` (workspace'te
  zaten tanımlı, MIT/Apache); `toml` yalnızca host aracında.
- Şema plan §6.5 örneğini izler; iki bilinçli sapma: zaman alanları birim
  ekli (`t_s`, `from_s`, `to_s`) ve doğrulamalar serbest metin ifade değil
  yapılandırılmış alanlar (`check`, `min`/`max`, `equals`, `sensor`,
  `severity`, `event`, pencere). Bilinmeyen anahtar ve ilgisiz alan hatadır:
  yazım hatası "her zaman geçen" doğrulamaya dönüşmez. Mod/olay adları
  çekirdekteki varyant adlarıdır; eşleme joker kolsuzdur, çekirdeğe eklenen
  varyant senaryo şemasında adlandırılmadan derlenmez.
- Doğrulamalar: `mode`, `events`, `dropped_events`, `samples`, `max_alt_m`,
  `min_alt_m`, `touchdown_time_s`, `touchdown_speed_mps`, `no_touchdown`,
  `max_motor_cmd`. Çekirdek arm olmadığı için eğim/konum hatası gibi uçuş
  doğrulamaları kontrolcüyle birlikte eklenecek.
- Arızalar: `off`, `dropout` (`prob`), `corrupt` (yalnızca `imu0`: örnek
  çekirdeğe NaN gider, `Sim::set_imu_corrupt`), `sensor_restore`. Rüzgâr
  sabit; esinti (`gust`) henüz modellenmiyor.
- Çıkış kodu `replay` ile aynı düzende: 0 geçti, 1 doğrulama kaldı, 2 geçersiz
  veya okunamayan senaryo. `--log` tek dosyalı senaryoda girdi-tam log yazar.
- Senaryolar (`scenarios/regression/`): serbest düşüş (analitik iniş),
  IMU %50 dropout (pencerede ~500/1000 örnek), IMU bozulması (500
  `SensorRejected`), GNSS kapatma (pencerede 0 fix, diğer sensörler
  etkilenmez). Dört senaryo release'te ~0.05 s.
- **Açık:** çekirdek sensör sessizliğinde henüz `SensorTimeout` üretmiyor;
  IMU dropout senaryosu bu yüzden yalnızca örnek sayısını doğruluyor.
  Kestirimci gelince (A11 sonrası) senaryoya olay doğrulaması eklenmeli.
- `StepRecord`'a adım başına örnek bayrağı (`sampled`) eklendi; özet
  biriktirme `Summary::record` olarak ayrıldı (serbest koşu ve senaryo
  aynı kodu kullanır).

## A9 notları

- Manifest şeması (`crates/drivers/manifest.toml`): `id`, `module`, `bus`
  (`spi`|`i2c`), `tier` (0|1) veya `test_only = true`. Bilinmeyen alan veya
  tür anahtarı, geçersiz `id`, tekrar eden `id` derleme hatasıdır. `id`
  kararlıdır (küçük harf, rakam, tekil tire), tüm türler arasında tekildir ve
  kart TOML'undaki sensör `type` alanı buna bakar (A8 boardlint).
- Üretici `build/gen.rs`'tedir; `build.rs` onu çağırır ve aynı dosya lib
  testlerine dahil edilir (şema kuralları `cargo test` ile denenir).
  Modül sözleşmesi: `module` yolu `pub struct Driver<B>` ve
  `Driver::new(bus, sensor)` (I2C: `new(bus, addr, sensor)`) sunar.
- Tier filtresi toplanabilir cargo özellikleridir: `tier1` ⊃ `tier0`,
  varsayılan `tier1`. Firmware `default-features = false, features =
  ["tier0"]` ile bağlanacak. Filtre dışı kalan kimlik için `create()`
  `NotCompiled`, manifest'te olmayan için `UnknownDriver` döner (plan §6.6
  açılış doğrulaması: okunabilir hata); hata bus'ı geri verir.
- Plan §6.6'dan sapma: trait `init(&mut self, bus)` değil, sürücü bus'ını
  (`SpiDevice` veya `I2c` + adres) sahiplenir. Enum varyantı bus tipini
  taşır (`ImuDevice<S, I>`); CS ve paylaşımlı bus platform katmanında.
  Varyantsız yapılandırma da derlenir (gizli `Infallible` varyantı).
- İz biçimi: `> W reg b...`, `> R reg -> b...`, `#` yorum. Register bayraksız
  yazılır, okuma bayrağı `TraceSpi::new(iz, 0x80)` ile verilir. İlk sapma
  kaydedilir, bus hata döner, `finish()` satır numarasıyla `Err` verir;
  eksik ve fazla işlem de yakalanır. Tahsis yok, `mock` özelliği arkasında.
- Gerçek sensör sürücüsü yazılmadı: veri sayfası erişimi yoktu (temiz oda).
  `mock-imu` uydurma bir register haritası kullanır. ICM-42688-P vb. ilk
  gerçek sürücü veri sayfasıyla ve donanımdan kaydedilmiş izle gelmeli.
- Açık: kart rotasyonu sürücü katmanına (`sensor.rs` dokümanı) henüz
  bağlanmadı; baro/mag/GNSS türleri `gen.rs`'e birer `Kind` ekleyerek gelir.
  Faz 1: izi gerçek bus'tan kaydeden enstrümante `SpiDevice` sarmalayıcısı.

## A8 notları

- **Katman kararı:** `oxi-board` varsayılan olarak `no_std`, tahsissiz değer
  tipleri sunar (`Pin`, `Rotation`, `MotorProtocol`, `DmaSlot`); firmware
  seviye 3 açılış doğrulamasında bunları kullanacak. TOML şeması ve lint
  `std` özelliği arkasındadır (`serde` + `toml`, ikisi de workspace'te
  tanımlıydı): kart dosyası insan yazımıdır, hata mesajı adları geri
  göstermeli, MCU'da TOML ayrıştırmak tahsis ister. Firmware'e giden derlenmiş
  sabit tablo biçimi Faz 1 işidir. `oxi-board` no_std kapısına eklendi.
- **Kaynak atama:** SPI rx/tx ve DShot çıkışlarının timer kanalı + DMA akışı
  seçimi küçük bir kısıt aramasıdır (akış ve timer kanalı tek sahipli; bir
  timer'ın kanalları aynı protokolü paylaşır). Arama deterministik; `-v` ile
  bulunan atama yazılır. Çözüm yoksa çözümsüz en kısa önek bulunur ve son
  isteğin her seçeneği için kaynağı tutan istek gösterilir.
- **Çıkış kodu:** 0 geçti (uyarı olabilir), 1 kart reddedildi (TOML/şema
  hatası dahil), 2 kullanım hatası, okunamayan dosya, olmayan/bozuk MCU
  tablosu. Bilinmeyen alan reddedilir (`deny_unknown_fields`).
- **`mcu/stm32f405.toml` DOĞRULANMADI:** ST belgelerine (DS8626, RM0090) bu
  pakette erişilemedi. Tablo yalnızca örnek kartın kullandığı 13 pin ve 10 DMA
  isteğiyle sınırlı, tüm girdiler `verified = false`; boardlint bunu her
  kartta uyarı olarak basar. Belgeyle satır satır karşılaştırıp
  `verified = true` yapmak açık iştir; donanımda denenmeden önce şart.
- **A9'a bağlı:** sensör `type` alanı şimdilik `lint::KNOWN_SENSOR_TYPES`
  listesine karşı doğrulanır. A9 manifesti birleşince liste kaldırılıp
  manifestteki `id` ile değiştirilecek (ADR-0008 seviye 1'in son maddesi).
- **Kapsam dışı:** UART/I2C DMA'sı (kesmeyle sürülür varsayıldı), EXTI hattı
  çakışması (aynı numaralı iki `int` pini), timer'ın başka işe (ör. LED,
  PPM) ayrılması, ADC pinleri. Gerçek ihtiyaç doğunca eklenecek.
- **Ortam notu:** worktree ana deponun içinde olduğunda (`.claude/worktrees`)
  `crates/firmware` kendini kök `Cargo.toml` workspace'inde sanar ve boyut
  kapısı derlenmez. Depo dışındaki kopyada ölçüldü: flash 4968 B / RAM 1136 B
  (A10 ile aynı; firmware `oxi-board`'u kullanmıyor).

## A11 notları

- **Matris tipi:** `nalgebra` eklenmedi; `core-math::Mat<R, C>` (const
  generic, yığında) yeterli oldu: çarpım, devrik, blok, simetrikleştirme,
  Cholesky. Dışa açık indeksleme `get` ile, sınır dışı `None`.
- **Sağ-değişmez seçimi:** bias'sız çekirdek blokta hata dinamiği yalnızca
  `g`'ye bağlı (yörüngeden bağımsız); gözlemlenemeyen yaw dünya z ekseninde
  temiz ayrılır; bayraklar doğrudan kovaryanstan okunur. Bedeli GNSS
  Jacobian'larının `p̂^`/`v̂^` ile duruma bağlı olması. Türetim
  `core-estimator` modül dokümanında; Jacobian'lar sayısal türevle testli.
- Düzeltmeler sıralı skaler (matris tersi yok), Joseph biçimi, her skalerde
  5σ χ² kapısı. Manyetometre yalnızca yaw'u düzeltir (eğim kuplajı bilinçli
  sıfır: manyetik bozulma roll/pitch'i bozmasın).
- **Iraksama:** durum/kovaryans sonlu değil, köşegen negatif veya fiziksel
  sınır dışı → `Event::EstimatorDiverged` + filtre sıfırdan başlar. GNSS
  konumu 5 s boyunca sürekli reddedilirse konum/hız GNSS'e sıfırlanır (aynı
  olay). Uçuşta sıfırdan başlama durağanlık bekler, yani havada yeniden
  başlatma **yok**: Faz 1 failsafe kararı.
- **Arm hâlâ reddedilir.** Kestirim yönelim kontrolüne yeterliyse neden
  `ModeUnsupportedForVehicle` (kontrol katmanı yok), değilse
  `EstimatorNotReady`. Yeni `RejectReason` eklenmedi (log şeması değişmesin).
- **SITL doğrulaması** (sim-runner `tests_estimator`, ilk 10 s yakınsama
  hariç en kötü değerler): yerde 60 s eğim ≈0.5°, yaw ≈0.4°, hız 0.07 m/s,
  konum 0.46 m, gyro bias <1.5e-3 rad/s, düşey ivme bias'ı <0.03 m/s²;
  sabit motorla hover ve hover'dan serbest düşüş (yönelim ≈1°, hız 0.1 m/s,
  konum 0.23 m). Eğim tabanı ~0.3°/eksen: durağanken yatay ivme bias'ı
  eğimden ayırt edilemez (gözlemlenemez), filtre hatası değil.
- Kontrolcü olmadığından hover senaryosu için `Sim::set_motor_override`
  eklendi; çekirdeğin girdisini/çıktısını değiştirmez, log/replay etkilenmez.
  `sim-sensors`'a `true_accel_bias()` eklendi.
- Determinizm: aynı tohum → aynı kestirim (bit düzeyinde); kestirimli SITL
  logu `replay`'de **tolerans 0** ile birebir.
- **Hız:** SITL 10 dk uçuş 5.6 s (~107x; A5'te ~1800x). Adım başına
  15×15 kovaryans öngörüsü baskın. F405'te 1 kHz'e sığdığı SIH'te
  ölçülmeli; gerekirse Φ'nin seyrekliği tam kullanılır (sol çarpım sıfırları
  zaten atlıyor) veya kovaryans öngörüsü alt-örneklenir.
- **Açık:** manyetik sapma (declination) çekirdekte parametre değil
  (varsayılan 0). Sim'in varsayılan alanı ~4.4° sapmalı; doğruluk testleri
  sapmasız alan kullanır, sapmanın yaw'a etkisi ayrı testte belgelendi.
  Parametre tablosu (veya WMM) ile Faz 1'de kapanır. Baro bias/kayması
  durumda yok; GNSS gecikmesi telafi edilmiyor (sim de modellemiyor);
  rüzgâr durumu yok (`wind_ned_mps` sıfır).
- **Ortam:** `.claude/worktrees` altındaki worktree'de boyut kapısı
  derlenmiyor (firmware dış kök `Cargo.toml`'u workspace sanıyor); ölçüm
  depo dışı kopyada yapıldı, diğer kapılar worktree'de yeşil.

## F1 notları

- **Zincir:** InEKF → yönelim P (`att_p` 7/7/3) → açısal hız INDI
  (`rate_k` 25/25/12, 30 Hz 2. derece Butterworth jiroskop ve moment
  tahmini için **aynı** filtre) → X-quad tahsisi. Moment tahmini, ESC hız
  geri bildirimi olmadığı için önceki komutun motor gecikme modelinden
  (`core-vehicle::MotorModel`) gelir. Kazançlar kod sabiti; parametre
  tablosuyla taşınacak.
- **Tahsis önceliği:** roll/pitch (yön korunarak küçültülür) → kolektif
  kaydırma → yaw. Her feda `SaturationFlags` ile bildirilir; moment
  doyumunda `ActuatorSaturated` olayı.
- **Arm koşulları** sırayla: kestirim yönelime yeterli, uyum kararı izin
  veriyor, RC bağlı, gaz en altta. Yeni red nedenleri: `RcMissing`,
  `ThrottleNotLow`, `NotArmed` (log şeması etiketleri 11–13).
- **Uyum modülü yok:** `Config::compliance_placeholder` her adımda çıktıya
  yazılır. `Config::multirotor_default` (firmware) arm'a **izin vermez**;
  yalnızca `Config::sitl` verir. Gerçek kart `core-compliance` gelmeden
  uçamaz — bilinçli.
- **RC kaybı** (0.5 s veya alıcı failsafe bayrağı): `SafetyOverride`, yatay
  yönelim, 0.7 m/s iniş; iniş "iniş istenirken dikey hız ~0" ile 0.3 s'de
  tespit edilir (moment kesilir, motorlar rölantiye), 1 s sonra disarm.
  İtkiye bakılmaz: yerde INDI moment biriktirir, tahsis itkiyi yükseltir.
- **Disarm çıkışı** artık "4 motor, hepsi 0" (`Vehicle::safe_state`):
  kanal sayısı 0 olan çıktı, yalnızca etkin kanalları yazan bir platformda
  motoru son değerinde bırakabilirdi. Saat geri gittiği adımda arm iken son
  aktüatör komutu korunur (önceden 1 ms'lik motor kesintisi vardı).
- **Log şeması v2:** başlıkta `DofSpec` yerine araç parametreleri ve sabit
  uyum kararı; replay çekirdeği birebir kurar. Kapalı çevrim uçuş logu
  replay'de **tolerans 0** ile birebir.
- **SITL sonuçları** (`sim-runner` `tests_flight`, gerçek duruma karşı):
  hover'da 10 s en büyük eğim < 2°, yaw kayması < 3°; roll çubuğu yarıda
  15° ± 1.5°; RC kaybında 5+ m'den iniş < 1.5 m/s ve disarm; çekirdek ile
  simülasyonun araç parametreleri/işaret tabloları birebir (tutarlılık
  testi; A5'in açık maddesi kapandı).
- **Simülasyon düzeltmesi:** yere çarpma hızı anında sıfırlıyor ama IMU'ya
  yansımıyordu; kestirimci yere değdiğini saniyeler sonra öğreniyordu.
  Kaybolan hız artık en çok 150 m/s² ile birkaç ms'ye yayılarak ivmeye
  yansır (`BodyState::contact_impulse_ned_mps`).
- **Açık:** Stabilize'da irtifa tutma yok (AltHold sırada). Yerde gaz rölanti
  üstündeyken INDI birikir; kalkış/iniş tespiti (land detector) Stabilize'a
  da uygulanmalı. Yönelim kestirimi uçuşta kaybolursa yalnızca açısal hız
  sönümlemesi + %90 hover itkisi var; tam failsafe matrisi Faz 1 sonu.
  Rüzgâr/esinti altında INDI performansı ölçülmedi (sim esintiyi
  modellemiyor).

## F2 notları

- **AltHold:** gaz çubuğu ±%10 ölü bölgede irtifa P döngüsü (1.5 1/s, hız
  hedefi ±1 m/s), dışında çubuk dikey hız verir (tam çubuk 2.5 m/s yukarı,
  1.5 m/s aşağı) ve irtifa hedefi mevcut irtifayı izler. Roll/pitch/yaw
  Stabilize ile aynı. Seçim için arm, RC ve dikey kestirim gerekir
  (`MissingSensorForMode`); AltHold'da dikey kestirim kaybolursa failsafe.
- **İniş/kalkış tespiti** artık üç modda ortak (`update_landed`): iniş
  isteniyorken (Stabilize'da itki < 0.6 hover, AltHold'da hız hedefi
  < -0.3 m/s, failsafe'te daima) dikey hız 0.3 s boyunca < 0.15 m/s ise
  yerde sayılır. Kalkış: istek (itki ≥ 0.9 hover veya hız hedefi > 0.3)
  veya belirgin tırmanma. Arm anında araç yerde başlar.
- **Yerdeyken** moment sıfırdır ve INDI sıfırlanır: F1'in açık maddesi
  (rölanti üstü gazda yerde INDI birikmesi) kapandı. AltHold'da kalkış
  isteği yoksa motorlar rölantidedir.
- **Otomatik disarm:** yerde ve düşük itkide operatör modlarında 5 s,
  kontrollü inişte 1 s.
- **SITL** (gerçek duruma karşı): AltHold'da 10 s irtifa sapması < 0.3 m;
  tam çubukta tırmanma 2.5 ± 0.4 m/s, bırakınca dikey hız < 0.2 m/s;
  tam çubuk aşağı iniş < 1.9 m/s ve disarm; yerde gaz kalkış altında,
  çubuk yatıkken 5 s boyunca moment tam sıfır, eğim < 0.5°.
- **Simülasyon hakkında:** testler projenin kendi SITL'inde koşar; araç
  modeli çekirdeğin parametreleriyle birebir aynıdır, esinti, titreşim,
  pervane aerodinamiği ve sensör gecikmesi yoktur. Sonuçlar kontrol
  mantığını doğrular, gerçek araç performansını değil. Dış simülatör
  köprüsü (Gazebo) sıradaki paket.

## F3 notları

- **Protokol** (`sim/simlink`, Apache-2.0, `no_std`): sabit uzunluklu
  little-endian çerçeveler (sensör 148 B, aktüatör 104 B), `MAGIC` + sürüm +
  tür başlığı. Simülatör `SensorFrame(seq, t_us)` gönderir, aynı `seq`'li
  `ActuatorFrame`'i bekler; zaman yalnızca simülatörde akar. Çerçeveler NED
  dünya / FRD gövde; ENU/FLU dönüşümü adaptörün işi. Sonlu olmayan veya
  kapasite dışı aktüatör komutu çözülmez (motora gitmez).
- **Otopilot tarafı** (`sim-runner --external ADRES`): aynı `step()`, aynı
  girdi-tam log. Dış simülatörde RC olmadığından yerleşik profil (yerde 5 s →
  arm → AltHold 5 m → 15 s tut → in → disarm) çekirdeğin kestirimine göre
  ilerler; doğrulama simülatörün gerçek durumuyla yapılır. Aynı zaman
  damgalı yeniden gönderim çekirdeği iki kez koşturmaz. Çözülemeyen paketler
  sayılır ve ilk nedeni raporlanır.
- **Referans adaptör** (`external::reference_client`): projenin kendi
  fiziğini protokol üzerinden sürer; protokolü CI'da dış araç olmadan sınar.
- **JSBSim** (`sim/jsbsim`): `oxiquad.xml` (rotorlar ve yaw kuvvet çifti dış
  kuvvet, dört yay-sönümleyici ayak), `oxi_jsbsim.py` (motor modeli, sensör
  üretimi ve gürültü, lockstep). Model tek başına doğrulandı: yerde özgül
  kuvvet -9.80, 1.2× itkide -11.77 m/s², roll/yaw işaretleri doğru.
- **Sonuç (JSBSim, Windows):** 40 s profil 21 s duvar saatinde; en yüksek
  5.34 m, tutma sapması 0.08 m (çubuk bırakıldıktan 3 s sonrasından), eğim
  0.20°, yere değiş 1.56 m/s, disarm. Log `replay --tol 0` ile birebir.
- **Windows tuzağı:** kapanmış/henüz dinlenmeyen UDP portuna gönderim,
  sonraki okumada `ConnectionReset` (10054) döndürür; ayrıca yeni derlenen
  `.exe` ilk açılışta geç başlayabilir. İki taraf da bunu "tekrar dene" sayar
  ve yeniden denemeler süreye bağlıdır (ilk çerçeve 15 s).
- **Lisans:** JSBSim LGPL-2.1'dir; ayrı süreçtir, crate bağımlılığı değildir.
- **Açık:** Gazebo Harmonic eklentisi (WSL2 kurulunca; ENU/FLU dönüşümü
  eklentide). JSBSim'de rotor modeli ve araç parametreleri çekirdekle aynı;
  sapmalı parametrelerle dayanıklılık denemesi ve esinti sırada.

## F4 notları

- **Yöntem:** simülasyondaki araç ve ortam bilerek bozulur, çekirdek nominal
  2 kg X-quad'ı bilmeye devam eder (`Config::sitl`). Kalkış yerden doğrudan
  AltHold ile yapılır: bozuk araçta hover gazı sabit bir değerden uzaklaşır,
  farkı dikey hız integratörü kapatır.
- **Esinti modeli** (`sim-runner`, `GustConfig`): eksen başına birinci
  derece Gauss-Markov, durağan σ ve korelasyon süresi τ; dikey eksen yatayın
  yarısı σ ile. Koşu tohumundan türetilir, deterministiktir (testli).
- **Motor dengesizliği** (`sim-vehicles`, `QuadParams::thrust_scale`):
  motor başına itki çarpanı; yalnızca simülasyonda, çekirdek bilmez.
- **Ölçümler** (AltHold 5 m, 20 s, ilk 4 s oturma hariç, tohum 23):

  | Durum | İrtifa sapması | En büyük eğim |
  |---|---|---|
  | Nominal | 0.090 m | 0.46° |
  | Bozuk araç (+%20 kütle, +%30 atalet, -%15 itki, +%50 motor τ) | 0.131 m | 0.54° |
  | Sert esinti (sürükleme 0.5 N/(m/s), 8 m/s ortalama, σ 3 m/s) | 0.246 m | 1.54° |
  | Bozuk araç + sert esinti | 0.266 m | 1.44° |
  | Ön sağ motor %15 zayıf | 0.103 m | 0.48° |

  Test eşikleri: sapma < 0.4 m (esintide < 0.6 m), eğim < 2–5°. Bozuk araç
  sert esintide RC kaybında < 2 m/s iner ve disarm olur.
- **Bulgu: varsayılan sim sürüklemesi çok düşük.** 0.1 N/(m/s) ile 3 m/s
  rüzgâr araca ~0.3 N uygular; esintili koşuda eğim nominalden ayırt
  edilemiyordu (0.56°). Esinti testleri bu yüzden 0.5 N/(m/s) kullanır.
  Varsayılan değiştirilmedi: önceki paketlerin (A5, F1, F2) referans
  değerleri bu modele göre ölçüldü. Varsayılanı gerçekçi değere çekmek ayrı
  bir karar ve yeniden ölçüm işidir.
- **Sınırlar:** rotor aerodinamiği (yer etkisi, girdap halkası, rotor
  sürüklemesi), titreşim ve sensör gecikmesi modellenmiyor. Model hatası
  yalnızca kendi SITL'imizde denendi; JSBSim adaptörüne `--thrust-scale` /
  `--drag` bayrakları eklemek olası sonraki adım.

## F5 notları

- **Kaskad:** konum hatası × 1.0 1/s (hız hedefi ±3 m/s) → yatay hız PI
  (kp 2.0, ki 0.6, ivme ≤ 5 m/s²) → ivme yaw çerçevesine çevrilip eğime
  (`core-control::tilt_from_accel`, ≤ 25°) → mevcut INDI. Eğim sınırına
  dayanılınca hız integratörü büyümez. Dikey eksen AltHold'la aynı.
- **Çubuklar:** roll/pitch ölü bölge dışında aracın yaw yönüne göre hız
  komutlar (tam çubuk 5 m/s) ve konum hedefi aracı izler; bırakınca durur,
  yeni noktayı tutar.
- **Geçişler:** seçim arm + RC + `supports_position_control` ister
  (`MissingSensorForMode`). Uçuşta yatay konum kestirimi düşerse AltHold'a
  (dikey de yoksa failsafe). RC kaybında `SafetyOverride` konum kestirimi
  varsa **olduğu yere** iner (önceden rüzgârla sürükleniyordu).
- **SITL** (gerçek duruma karşı; sürükleme 0.5 N/(m/s), 8 m/s rüzgâr + σ3
  esinti): PositionHold 20 s en büyük yatay sapma **0.92 m**; aynı koşulda
  AltHold **137 m** sürüklendi. Tam ileri çubukta 5 ± 0.8 m/s, bırakınca
  < 0.3 m/s ve 0.5 m içinde tutma. RC kaybında iniş noktası kayıp
  noktasından 0.06 m, yere değiş 0.74 m/s. Uçuşta GNSS kesilince ~1.2 s'de
  AltHold'a geçiş, irtifa korunur.
- **JSBSim:** dış simülatör profili artık PositionHold uçar ve yatay sapmayı
  ölçer (ölçüt < 1 m): irtifa sapması 0.054 m, yatay 0.18 m, eğim 1.3°.
  Kapı, otopilot "bekleniyor" yazana kadar adaptörü başlatmaz; otopilot ilk
  çerçeveyi 60 s bekler (Windows'ta yeni .exe'nin ilk açılışı gecikebiliyor).
- **Bulunan kısıt (sıradaki paket adayı):** GNSS yokken InEKF yönelimi hiç
  "geçerli" saymıyor (`attitude_valid` hiç kalkmıyor): hız/konum ölçümü
  olmadan roll/pitch belirsizliği küçülmüyor. Sonuç: GNSS'siz (kapalı alan)
  arm ve Stabilize imkânsız. Çözüm adayı: başka hız/konum kaynağı yokken
  düşük güvenli sıfır hız/sabit konum sahte ölçümü (yerde ve durağanken);
  kestirimci paketi olarak ele alınmalı.

## F6 notları

- **Sorun (F5'te bulundu):** GNSS konum/hız yokken InEKF'te roll/pitch
  belirsizliği küçülmüyordu; `attitude_valid` hiç kalkmadığından GNSS'siz
  (kapalı alan) arm ve Stabilize imkânsızdı.
- **Diğer kontrolcülerin yaklaşımı** (yalnızca belgeler, kod okunmadı):
  PX4 EKF2 GNSS kaybında son bilinen konumla "statik konum" moduna döner ve
  yerde durağanken son konuma sentetik ölçüm uygular ("constant position
  fusion"); ArduPilot EKF3 GNSS'siz açılışta "sabit konum modu"nda
  (`CONST_POS_MODE`/`AID_NONE`) yönelimi kestirir, yatay konum bayrağını
  kaldırmaz. Betaflight/INAV tamamlayıcı filtreyle hız ölçümü gerektirmez.
- **Çözüm** (`core-estimator::fuse_pseudo`, 10 Hz): gerçek GNSS konum/hız
  yokken (a) çekirdek "yerde" ipucu verdiyse ve IMU 0.5 s durağansa sıfır
  hız (3 eksen, σ 0.2 m/s), (b) aksi hâlde son konuma yatay sabit konum
  (σ 10 m; kapıdan reddedilirse referans taşınır). "Yerde" ipucu çekirdekten
  gelir (disarm veya iniş tespiti): hover da IMU'ya durağan görünür, rüzgârla
  sürüklenen araca "hızın sıfır" denmemeli. Yatay konum/hız bayrakları
  yalnızca gerçek GNSS ölçümüne bağlı kaldı (zaten öyleydi): PositionHold
  uydurma konumla uçmaz.
- **Ölçüm** (SITL, gerçek duruma karşı; en büyük eğim hatası):

  | | Yerde | Uçuşta | AltHold 20 s yatay kayma |
  |---|---|---|---|
  | GNSS var | 0.32° | 0.42° | 7.5 m |
  | GNSS yok | 0.14° | 1.38° | 17.9 m |

  GNSS'siz uçuşta eğim hatasının artması ve kayma, hız gözlenmemesinin
  doğal bedelidir; araç arm olur, AltHold'da 0.5 m içinde irtifa tutar,
  iner ve disarm olur. GNSS varken davranış değişmedi (sahte ölçüm yolu
  gerçek ölçüm varken çalışmaz).
- **Açık:** yerdeki ZUPT eğimi GNSS'li durumdan bile iyi yakınsatıyor
  (0.14° / 0.32°); GNSS varken de yerde uygulamak değerlendirilebilir
  (A11 referans değerleri değişeceği için ayrı karar). Optik akış / görsel
  odometri gibi GNSS dışı hız kaynakları Faz 2.

## F7 notları — PX4 davranış eşliği

İlke (proje sahibi kararı, 2026-11-10): iç gerçekleme bizimdir, **neden →
sonuç ilişkisi PX4 ile aynı** olur. Kaynak yalnızca PX4 belgeleridir
(docs.px4.io "Safety (Failsafe) Configuration"); kod okunmadı.

| Tetikleyici | PX4 (belgelenmiş) | Oxipilot |
|---|---|---|
| PositionHold'da konum kaybı | Altitude, yükseklik yoksa Stabilized | aynı ✔ |
| AltHold'da yükseklik kaybı | Stabilized | aynı ✔ |
| RC kaybı | Hold (`COM_FAIL_ACT_T`, RC dönerse iade) → `NAV_RCL_ACT` (Return) → Land → Descend | Hold 5 s + iade ✔ → Return ✔ (F10) → Land (konumda) ✔ → Descend ✔ |
| Eylem sırasında RC dönerse | çubuk kontrolü almaz; mod RC/GCS'ten değiştirilir | aynı ✔ |
| GNSS'siz arm | izin verir | aynı ✔ (F6) |
| Yönelim kaybı | — (belgede ayrı satır yok) | beklemeden Descend |
| Veri bağı (GCS) kaybı, düşük batarya, geofence | ayrı failsafe'ler | **yok** (MAVLink, batarya, uyum modülü gelince) |

- **Doğrulanamayan varsayılanlar:** `COM_FAIL_ACT_T` (Hold süresi; biz 5 s),
  `COM_DISARM_LAND` (inişte disarm; biz operatör modunda 5 s, failsafe'te
  1 s), `NAV_RCL_ACT` varsayılanı (bir üçüncü taraf listesinde Return).
  Resmî parametre referansından teyit edilmeli.
- **SITL:** RC kaybında 4 s boyunca yatay < 0.5 m, dikey < 0.4 m tutma; Hold
  içinde RC dönünce PositionHold iadesi; Hold sonrası RC dönse de iniş
  sürer, mod açıkça seçilince kontrol operatöre geçer; GNSS'siz AltHold'da
  barometre kesilince Stabilize'a geçiş.
- **Kapandı (F8) — uzun GNSS kaybında eğim hatası (güvenlik):** uçuşta GNSS 2 dk
  kesilince eğim hatası ~8°'ye büyüyor, yönelim bayrağı ise geçerli kalıyor
  (aşırı özgüven); AltHold'da araç 13 m/s'ye ivmelenip 233 m sürükleniyor.
  Uçuştaki sabit konum sahte ölçümü olmadan da benzer (6°, 710 m, sonunda
  failsafe): sorun F6 öncesinde de vardı, 30 s'lik testte görünmüyordu.
  Kök neden: hız ölçümü yokken jiroskop bias'ının roll/pitch bileşeni
  gözlenemiyor (~0.05°/s). PX4'teki eşdeğer çözüm **multikopter sürükleme
  füzyonu** (`EKF2_DRAG_CTRL`): yatay ivme rotor sürüklemesiyle havaya göre
  hızla orantılıdır, GNSS'siz hız bilgisi verir. Sıradaki kestirimci paketi.
  F8'de sürükleme füzyonuyla kapandı; test yeniden etkin.
- **Kapandı (F10):** Return (RTL) modu — PX4'te RC kaybının varsayılan eylemi; ev
  konumu ve navigasyon gerektirir.

## F8 notları — sürükleme füzyonu

- **Fizik:** multikopterde itki gövde z'si boyuncadır; ivmeölçerin yatay
  bileşenleri yalnızca sürüklemeyi ölçer: `f_xy ≈ -k·(Rᵀ·v_hava)_xy + b_a`,
  `k = c/m`. GNSS yokken bu hız (dolayısıyla eğim) bilgisidir. PX4'teki
  eşdeğer mekanizma `EKF2_DRAG_CTRL` (yalnızca belgeden; kod okunmadı).
- **Uygulama:** yalnızca gerçek GNSS konum/hız yokken ve araç havadayken,
  IMU örnekleri 10 Hz pencerede ortalanır (σ 0.02 m/s²). GNSS varken
  davranış değişmez (A11 referansları korunur). `k` araç eklentisinden:
  `QuadXParams::drag_ns_per_m` (0.1, simülasyonla tutarlılık testli).
  Log şeması v3 (araç parametresine alan eklendi).
- **Jacobian sayısal:** `numeric_rows`, ölçüm fonksiyonunu filtrenin kendi
  `correct` işlemiyle pertürbe eder; elle türetmenin işaret riski yoktur.
  Hız satırıyla analitik eşitliği testlidir.
- **Ölçüm** (uçuşta 2 dk GNSS kaybı, AltHold, gerçek duruma karşı):

  | | Eğim hatası | Gerçek hız | Yatay kayma |
  |---|---|---|---|
  | F7 (sabit konum) | 8.41° | 13 m/s | 233 m |
  | sahte ölçüm yok | 6.09° (failsafe) | 15.5 m/s | 711 m |
  | **F8 sürükleme** | **0.26°** | **0.7 m/s** | **45 m** |

  Model hatası: gerçek sürükleme 5× → 0.33°; 5 m/s rüzgâr → 1.48°; ikisi
  → 1.56° (son hız rüzgâr hızı: araç rüzgârla sürüklenir, beklenen).
  Yönelim hiçbir durumda geçersiz olmadı.
- **Açık:** rüzgâr durumu kestirilmiyor (sürükleme havaya göre hızı ölçer);
  GNSS varken de sürükleme füzyonu rüzgâr kestirimi için kullanılabilir
  (PX4 bunu yapar) — A11 referanslarını değiştireceği için ayrı karar.

## F9 notları — x-io Fusion'dan fikirler (yalnızca README; MIT; kod okunmadı)

- **Manyetometre reddinde kurtarma:** uzun süre (5 s'de %90+) reddedilen
  manyetometre yeniden kabul edilir. Bizde yalnızca 5σ kapısı var; yaw bir
  kez büyük kayarsa manyetometre hep reddedilip yön hiç düzelmeyebilir.
- **Jiroskop doyumu:** ölçüm aralığının %98'i aşılınca yönelim güvenilmez
  sayılmalı; bizde doyan örnek atılıyor ama kovaryans büyütülmüyor.
- **Uygulama — manyetometre:** 5 s kesintisiz red (GNSS konum sıfırlamasıyla
  aynı mantık; Fusion'ın oran tabanlı tetikleyicisi yerine süre) → yaw,
  ölçülen manyetik yöne dünya z'si etrafında döndürülür, roll/pitch, hız ve
  konum korunur, yaw kovaryansı yeniden kurulur, `Event::HeadingReset`
  (Uyarı). Testte 90° kaydırılan yön 5 s sonra 0.1 rad içine döndü.
- **Uygulama — jiroskop doyumu:** sonlu ama `gyro_range_rps` (35 rad/s)
  üstü örnek entegre edilmez; yönelimin diğer durumlarla ilişkisi kesilir,
  varyansı her örnekte σ 0.3 rad büyütülür (eğim ≤ 0.25 rad², yaw ≤ 1 rad²:
  `healthy()` sınırının altında, filtre sıfırlanmaz). Yönelim geçersiz olur,
  çekirdek failsafe'e geçer; GNSS ile yeniden yakınsar (testli). Fusion
  aynı durumda algoritmayı yeniden başlatır; biz kestirimin geri kalanını
  koruyoruz.
- Senaryo şeması da yeni olayı adlandırmadan derlenmedi (A7'nin joker kolsuz
  eşlemesi): `heading_reset`.

## F10 notları — Return (RTL)

- **Akış:** dönüş irtifasına yerinde tırman (ev irtifası + 10 m; araç zaten
  daha yüksekteyse mevcut irtifa, alçalmaz) → eve git (konum kaskadı, en çok
  3 m/s, varış: < 1 m ve < 0.5 m/s) → evin üstünde 2 s bekle → 0.7 m/s in →
  yerde 1 s sonra disarm. Dikey hız integratörü girişte sıfırlanmaz (hover
  itkisi korunur).
- **Ev konumu:** arm anında yatay konum geçerliyse kaydedilir; değilse
  araç yerdeyken konum ilk geçerli olduğunda. GNSS'siz arm edilip havada
  GNSS gelirse ev **yoktur** (yanlış yere dönmektense dönmemek).
- **Giriş:** `Command::ReturnToLaunch` veya `SetMode(ReturnToLaunch)`; arm,
  yönelim, ev ve yatay konum gerekir (yoksa `NotArmed` /
  `EstimatorNotReady` / `MissingSensorForMode`). Yerdeyken seçilirse araç
  yerde kalır ve disarm olur.
- **RC kaybı zinciri (PX4 ile aynı sıra):** Hold 5 s (RC dönerse iade) →
  Return → Return yapılamıyorsa yerinde Land → konum da yoksa Descend. Return
  sırasında RC dönse de eylem sürer; operatör modu açıkça seçince kontrolü
  alır. Return sırasında konum kaybolursa beklemeden yerinde alçalma;
  yönelim kaybolursa Descend.
- **Log şeması değişmedi:** yeni olay veya red nedeni yok
  (`FlightMode::ReturnToLaunch` etiketi zaten vardı).
- **SITL** (gerçek duruma karşı): komutla dönüşte dönüş irtifası > 9.3 m
  (5 m'den başlayıp), iniş evden < 1.5 m, yere değiş < 1.5 m/s, disarm;
  14 m'den dönüşte alçalmadan (≤ 0.8 m kayıp) eve gider; RC kaybında 5 s
  yerinde Hold, sonra Return ve eve iniş; GNSS'siz RTL reddedilir.
- **Bilinçli davranış değişikliği:** RC kaybında artık yerinde değil eve
  inilir. Üç eski test buna göre güncellendi: F4 bozuk araç testi (gözlem
  süresi 90 s), F5 "rüzgârda yerinde iner" → "rüzgârda eve döner, evden
  < 2 m'ye iner", F7 "Hold sonrası iner" → "Hold sonrası Return, RC dönse de
  sürer".
- **Açık:** dönüş irtifası, hız ve bekleme süresi kod sabiti (parametre
  tablosu bekliyor); engel/arazi farkındalığı yok; batarya ve geofence
  failsafe'leri Return'ü henüz tetiklemiyor.

## F11 notları — MAVLink 2

- **`crates/mavlink` (`oxi-mavlink`, Apache-2.0, `no_std`, tahsissiz):**
  spesifikasyondan yazıldı (mavlink.io paket serileştirme + `common.xml`,
  MIT); üretilmiş kod veya başka otopilotun MAVLink katmanı kullanılmadı.
  v2 imzasız çerçeve, CRC-16/MCRF4XX + CRC_EXTRA, sondaki sıfır kesme.
  `CRC_EXTRA` sabitleri ezberden değil, alan tanımlarından hesaplanıp
  testle doğrulandı (7/7). Mesajlar: HEARTBEAT, SET_MODE, ATTITUDE,
  GLOBAL_POSITION_INT, MANUAL_CONTROL, COMMAND_LONG, COMMAND_ACK.
- **Ayrıştırıcı:** çöpten ve bozuk çerçeveden kurtarır, atılan baytı sayar.
  Çöpteki yanlış `0xFD` büyük uzunluk iddia ederse akış ayrıştırıcısı o
  kadar bayt bekler; UDP'de datagram sınırı bu beklemeyi
  `end_of_datagram()` ile keser (çerçeve datagramlar arasında bölünmez).
- **`custom_mode` sözleşmesi:** uçuş modu sırası (log şemasındaki
  etiketlerle aynı); `oxi_mavlink::custom_mode`. HEARTBEAT `MAV_TYPE`
  quadrotor, `MAV_AUTOPILOT_GENERIC`; QGC'de "generic" görünür.
- **`sim-runner --mavlink GCS_ADRESİ`** (QGC: `127.0.0.1:14550`): gerçek
  zamanlı (`--fast` hızlandırılmış). Gelen: COMPONENT_ARM_DISARM, NAV_LAND,
  NAV_RETURN_TO_LAUNCH, DO_SET_MODE, SET_MODE, MANUAL_CONTROL (joystick →
  RC; 0.5 s susarsa RC kesilir → failsafe, PX4'te manuel kontrol kaybı da
  RC kaybıdır). Giden: HEARTBEAT 1 Hz, ATTITUDE 50 Hz, GLOBAL_POSITION_INT
  10 Hz, her komuta COMMAND_ACK (çekirdeğin red olayına göre ACCEPTED /
  DENIED; tanınmayan komuta UNSUPPORTED).
- **Testler:** sahte GCS arm + AltHold + joystick ile 3 m'nin üstüne çıkar,
  telemetrideki irtifa gerçek durumla 0.5 m içinde; gaz yukarıdayken arm
  DENIED; joystick susunca SafetyOverride; gerçek UDP soketinde heartbeat.
- **Açık:** gerçek QGroundControl ile denenmedi (bu makinede yok).
  Parametre protokolü (PARAM_*), görev yükleme (MISSION_*), SYS_STATUS,
  imzalı çerçeveler ve firmware tarafı UART bağlantısı sonraki paketler.
  Yer istasyonu OxiDeck ayrı depoda (`abcmakine/oxideck`, ADR-0011) ve
  bu crate'e doğrudan bağımlı olabilir (Apache).

## F12 notes — drivers

- **Layout (plan §6.6, ADR-0007):** one directory per family, one file per
  chip/protocol: `imu/icm42688p.rs`, `baro/{dps310,bmp280}.rs`,
  `gnss/ubx.rs`, `rc/{crsf,sbus}.rs`, `esc/dshot.rs`. Each family has a
  trait (`Imu`, `Baro`, `Gnss`, `Rc`) and a generated enum
  (`ImuDevice`, `BaroDevice`, `GnssDevice`, `RcDevice`). New driver =
  module + manifest entry; new family = trait module + one `Kind` in
  `build/gen.rs` + manifest table.
- **Two attachment kinds:** register chips (`spi`/`i2c`, `create(id, bus,
  sensor)`) and UART stream protocols (`uart`, `create(id, sensor)`, the
  platform feeds bytes with `push(byte, t)` and reports the idle line with
  `idle()`). ESC encoding is not a family: there is nothing to dispatch on.
- **Linkage:** `oxi-board::drivers::DriverCatalog` reads
  `crates/drivers/manifest.toml` as data (Apache crate, GPL driver crate:
  no linking). boardlint rejects a sensor whose `type` is not a driver of
  the family named by its key (`imu0` -> `imu`), a test-only driver, a
  driver on the wrong bus kind, an unknown family, and an unknown UART
  `default`. The old hard-coded `KNOWN_SENSOR_TYPES` list is gone.
- **Sources:** public datasheets / interface descriptions only (clean
  room). Test vectors: BMP280 datasheet worked example (25.08 C,
  100653.27 Pa), CRC-8/DVB-S2 catalogue check value, hand-computed DShot
  and UBX checksums. ICM-42688-P and DPS310 traces are written from the
  datasheets and must be replaced by recordings from hardware.
- **Choices:** ICM-42688-P ±2000 °/s, ±16 g, 1 kHz, data-ready polled;
  DPS310 32 Hz 8x pressure / 1x temperature; BMP280 normal mode 16x/2x,
  IIR 16 (~26 Hz); UBX NAV-PVT at 10 Hz, configured with both CFG-VALSET
  (M9/M10) and legacy CFG-MSG/CFG-RATE (M8); SBUS 18 channels with
  failsafe/frame-lost; CRSF 16 channels + link statistics (RSSI, LQ,
  LQ 0 = failsafe).
- **Open:** DPS310 temperature erratum, BMP280 soft reset (needs a delay
  on I2C), UART baud configuration of the GNSS, CRSF telemetry, DShot
  telemetry decoding, the F405 MCU table lacks USART2/3 pins (so the
  sample board cannot show CRSF/UBX ports yet), sensor behaviour models in
  `sim/sensors` per driver (plan acceptance rule), firmware integration
  and size measurement (F15).

## F13 notes — compliance v1

- **Crate:** `core-compliance` depends on `core-types` (+ `libm`) only, so it
  can be analysed on its own (plan §6.4; enforced by the `bagimlilik` gate).
  Configuration types (`ComplianceConfig`, `GeofenceConfig`, `FenceAction`,
  `RemoteIdReport`) live in `core-types` next to the verdict types.
- **Order in `step`:** estimator -> compliance -> commands -> supervise ->
  control. Arming therefore sees this step's verdict.
- **Geofence:** cylinder around home: `max_radius_m` (zone 0), `max_alt_m`
  above home (zone 1), `margin_m` buffer. Defaults 300 m / 120 m / 5 m,
  action Return. `Unknown` (no home or no position) is never "inside".
- **Prevention, not warning (SHT-İHA):** in AltHold, PositionHold and Return
  the outward speed and the climb rate are capped by `1/s x (distance to a
  stop line half a margin inside)`, so the vehicle comes to rest inside.
  SITL: full stick for 25 s stops between 34 and 40 m on a 40 m fence; full
  climb stops under a 20 m ceiling. Return never climbs above the ceiling
  minus the buffer.
- **Breach (Stabilize, wind, overshoot):** `GeofenceBreach{zone}`, then the
  forced action: Return if home and position exist, else Land in place.
  While outside, Stabilize/AltHold/PositionHold requests are refused with
  `ComplianceDenied`; back inside, `GeofenceRestored` and the operator may
  take over. On the ground only the event is raised.
- **PX4 / ArduPilot parity (from their public documentation, no code
  read):** PX4 `GF_ACTION` + "outside geofence" pre-arm check; ArduPilot
  `FENCE_ACTION` with fence avoidance in position modes. Stricter than both:
  no operator override while outside (regulation).
- **Remote ID:** `remote_id_required` (firmware default yes, SITL no). The
  platform delivers `Inputs.remote_id` (transmitter health). `Pending` until
  the first healthy report; `Failed` on an error report or 3 s of silence
  after broadcasting (`RemoteIdFailed` once). Arming needs `Broadcasting`;
  in flight a failure is an alarm only.
- **Log schema v5:** header carries `ComplianceConfig`, each step the
  Remote ID report; events 14 `RemoteIdFailed`, 15 `GeofenceRestored`.
- **Open:** polygons and exclusion zones (`MAX_GEOFENCE_ZONES`), minimum
  altitude, MAVLink `FENCE_*` / `OPEN_DRONE_ID_*` messages, the İHATTYS
  adapter, a Remote ID transmitter on the firmware side (until then the
  firmware still cannot arm).

## F14a notes — parameters

- **`oxi-params`:** a table is `&'static [ParamDef; N]` (name <= 16 ASCII,
  default fixes the type, min/max, `disarmed_only`, unit, description) plus
  a value array; `Copy`, no allocation. A change is applied only if the name
  is known, the type matches exactly (no silent int/float conversion), the
  value is finite and in range, and the parameter may change while armed.
- **Storage image** (`encode` / `load`): magic `OXP1`, count, `(name, type,
  value)` entries, CRC-32. Names are stored, so a newer or older table loads
  what it recognises and skips the rest (invalid values keep the default).
  The platform writes it to flash (F15).
- **Autopilot table** (`core_autopilot::params`): `STAB_TILT_MAX`,
  `STAB_YAW_RATE`, `ALT_VEL_UP`, `ALT_VEL_DOWN`, `POS_VEL_MAX`,
  `POS_TILT_MAX`, `RTL_RETURN_ALT`, `RTL_LOITER_T`, `RTL_CLIMB_VEL`,
  `FS_HOLD_T`, `FS_DESCENT_VEL`, `DISARM_IDLE_T`, `RC_TIMEOUT_T`
  (disarmed only). Defaults equal the former constants, so behaviour is
  unchanged. PX4 equivalents are named in each description. Order is the
  MAVLink `param_index`; append only.
- **Determinism:** start-up values are in the log header (schema v6, as
  `(name, value)` pairs); in-flight changes are `Inputs::params` and thus in
  every step record. Replay reproduces both.
- **MAVLink:** `PARAM_REQUEST_LIST` sends all values, `PARAM_REQUEST_READ`
  one (index or name), `PARAM_SET` is applied by the core and answered after
  the step with the value in effect (a refused change reads back the old
  value; unknown names get no answer). Integers would be sent C-cast as
  `MAV_PARAM_TYPE_INT32`; all current parameters are `REAL32`. CRC_EXTRA of
  the four messages computed from their field definitions in a test.
- **Not parameters (on purpose):** geofence limits stay in
  `ComplianceConfig` (the fence will be set through the MAVLink fence
  protocol, not as loose parameters), controller gains (need tuning
  guidance first).
- **Open:** flash persistence on the board (F15), OxiDeck parameter editor,
  gains as parameters, QGC parameter metadata file.

## F14b notes — missions

- **Items** (`core_types::MissionItem`): `Takeoff{alt_m}`, `Waypoint{lat_1e7,
  lon_1e7, alt_m, hold_s, accept_radius_m}`, `Land`, `ReturnToLaunch`.
  Heights are above home (MAVLink `GLOBAL_RELATIVE_ALT[_INT]`); other frames
  are refused with `UNSUPPORTED_FRAME`.
- **Upload is atomic:** the bridge runs the MAVLink handshake and gives the
  core the whole list in one step (`Inputs::mission`, logged); `core-mission`
  stores it only if every item is valid, else the old mission stays
  (`MissionRejected`). No replacement while Mission is active (`Busy`).
- **Projection:** waypoints are converted with the estimator's own origin
  through `core_types::geo::LocalOrigin`, now shared by both, so targets
  and estimate cannot drift apart.
- **Mission mode (PX4 cause and effect):** needs armed, home and position,
  geofence `allows_autonomous`; on the ground the first item must be a
  take-off. Take-off done within 0.5 m of the height; a waypoint is reached
  inside its acceptance radius and 1 m vertically, then holds `hold_s`.
  `ReturnToLaunch` hands over to Return; after the last item the vehicle
  holds there (`MissionFinished`). RC loss -> failsafe (Hold then Return),
  attitude loss -> descend, position loss -> land in place. Mode switch to
  Mission resumes at the current item; `MissionPause` -> PositionHold.
  Geofence limits and the ceiling apply as in the other position modes.
- **SITL:** take-off to 8 m, two waypoints 20 m apart passed within 2.5 m,
  Return, landed within 1.5 m of home and disarmed.
- **Open:** cruise speed is the PositionHold hold limit (3 m/s) - a
  `MIS_SPEED` parameter; yaw along the track; loiter/spline/DO_* items;
  mission persistence across reboot; geofence and rally items over the
  mission protocol (`mission_type`); a real QGC test.

## F15 notes — firmware, checked against the plan

- **Plan check (2026-11-11):** core purity, enum dispatch, tiers, async-free
  control loop (ADR-0002) hold. ADR-0008 says **one binary, board behaviour
  from a runtime definition**: the firmware must not hard-code a board's
  pins. F15 therefore starts with the board image (F15a); F15b configures
  peripherals from it at boot. Plan §6.6 boot check (driver compiled in,
  WHO_AM_I, readable error on the GCS) is part of F15b.
- **Board image** (`OXB1`, version 1): uid, MCU, buses (kind, instance,
  pins with AF, SPI DMA), UARTs (pins with AF, boot function), sensors
  (family, driver id, bus, cs/int, I2C address, rotation), outputs (group,
  protocol, pin with AF, timer, channel, DMA). The firmware needs neither
  the MCU table nor the solver: boardlint already decided everything. The
  image goes to its own flash sector, so a new board needs no rebuild.
- **Embassy version:** the plan says "pin to a git revision" (pre-1.0);
  crates.io releases (embassy-stm32 0.6, embassy-executor 0.10) with the
  committed `crates/firmware/Cargo.lock` give the same reproducibility.
- **Order:** F15b motors stay off (first flash is sensors and telemetry
  only); DShot output is F15c after a props-off bench check.

## F15b notes — first flash and WCET

- **First flash (2026-11-12, GEPRC GEP-F405-HD v1):** dfu-util 0.11 outside
  the repository, WinUSB on the STM32 bootloader (installed by the owner
  with Zadig). Board image to `0x080E0000`, firmware to `0x08000000`.
- **Bug found on hardware:** the control interrupt ran `step()` inside a
  global critical section, blocking USB for the whole step; Windows saw
  the CDC port vanish. Fixed: the control state is owned by the TIM6
  handler alone (handed over once before the timer starts), no critical
  section; TIM6 priority above USB (ADR-0002).
- **WCET (plan Faz 1 open question 1), measured with the DWT cycle
  counter, board at rest, IMU only:**

  | Build | typical | worst | overruns |
  |---|---|---|---|
  | all `opt-level = "z"` | 2031 us | 3115 us | many |
  | control crates `opt-level = 3` | 632 us | 869 us (1025 after ~1 h) | 0 at first |
  | + block-sparse covariance prediction | 403 us | 789 us | 0 |

  Host profiling (sim-runner `timing` test) showed `Φ·P·Φᵀ` taking about
  two thirds of a step: two dense 15x15 products although Φ has only 7
  non-zero 3x3 blocks besides the identity. `nav::propagate_cov` multiplies
  those blocks (`M = P + A·P`, `M + M·Aᵀ`) and `nav::add_process_noise`
  adds Q in place; both are tested equal to the dense forms. The worst
  case (about twice the typical step) likely comes from the 100 ms pseudo
  updates with numeric Jacobians; next candidate.

  The control path now fits the 1 ms period with ~20 % margin at worst
  and ~60 % typical.
  Margin will shrink with baro/GNSS/mag updates; next: profile the
  estimator update and consider a lower estimator rate or fewer numeric
  Jacobians before adding sensors.
- **Overrun guard:** a step that outlasts its period drops the missed
  period and leaves the next one empty, so I/O always runs and the
  overrun count reaches the ground station.
- **Reboot to DFU** over MAVLink (`MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN`,
  param1 3) works: later flashes need no BOOT button.

## Road to first flight (agreed 2026-11-12)

Boot sequence compared with Betaflight/INAV, ArduPilot and PX4: the plan's
binding decisions hold (runtime board image, async-free 1 kHz loop, core
without HAL, boot check with readable errors, full-core replay - stronger
than the others' estimator-only replay). Order before the first flight:

1. **Watchdog - done (F15d, 2026-11-13).** Hardware: IWDG, 50 ms nominal
   (LSI, 34-94 ms), fed after every completed control step, so a stalled
   loop resets the board and a stalled USB task does not. The reset cause
   (RCC_CSR) goes to the core as `Config::reset_cause` and into the log
   header (schema 8); after a watchdog or brown-out reset arming is refused
   (`UnexpectedReset`) until a deliberate restart; STATUSTEXT reports it.
   Bench test: `MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN` param1 = 99 spins the
   loop; verified on the GEPRC F405 (`reset: WATCHDOG` after the hang).
   Virtual: `sim-runner` models the same watchdog on simulated time;
   `Sim::hang_core` injects a stall, the autopilot restarts disarmed with
   motors stopped and refuses to arm. Open: in-air restart policy (ArduPilot
   resumes armed after an in-flight watchdog reset) is a later decision.
2. **Estimator rate split - done (F15e, ADR-0012 accepted).** State and
   control at 1 kHz, covariance every 4th sample. F405: typical step
   405 -> 181 us. Worst case (F15i, measured on the board with the boot
   bench): a fusion no longer forces a prediction and never shares a step
   with one; worst step 837 -> 697 us with baro, 800 -> 584 us without.
3. **Bench profile - done (F15j, 2026-11-13, owner's choices).** Parameter
   `BENCH_PROFILE` (disarmed only, takes effect at the next boot, stored in
   flash). `ComplianceConfig::bench()`: regulated geofence, Remote ID not
   required, `bench_profile` recorded in the log header (schema 9). The
   core caps motors at 30 % (`BENCH_MOTOR_MAX`) and disarms after 60 s
   armed (`BENCH_ARM_LIMIT`); the firmware sends a WARNING STATUSTEXT every
   other second while it is on. SITL: arms without Remote ID, full throttle
   stays at 30 % and does not lift off, disarms at 60 s; the regulated
   profile still refuses. Board (2026-11-13): BENCH_PROFILE set and saved,
   after the reset the WARNING STATUSTEXT comes; off again, it stops.
4. **RC input - link proven (2026-11-14).** CRSF on USART2 from the board
   image, 420 kbaud, circular DMA (an interrupt receiver lost bytes: one-byte
   USART buffer vs ~750 us control steps and the ~27 us DShot mask). The FC
   pings the receiver; it answers "BFPV Nano 2G4RX", ExpressLRS 4.0.0,
   every ping, 0 bad frames, without a bound transmitter. Next: channels
   into the core, arm switch, motor order/direction with props off.

VTX over SmartAudio - done (F15l, 2026-11-14): the GEPRC F405's analog
VTX is on USART1 (Betaflight `serial UART1 2048`; the board file said
mavlink2, corrected). One wire, 4800 baud, 2 stop bits, pull-down, DMA
receive. At boot the firmware lowers the power to the lowest listed level:
29 dBm (800 mW) -> 14 dBm (25 mW) on the bench, confirmed by the VTX's own
power LEDs. Betaflight's and INAV's SmartAudio line settings were read
(reading log). F15m: the power follows `VTX_POWER` (mW, default 25, rounded
down to a VTX level, as ArduPilot) and `VTX_LOW_DISARM` (lowest while
disarmed, as Betaflight); live change 14 -> 23 -> 14 dBm verified.
5. **DShot (F15c) - done on the bench (2026-11-13).** DShot600 on the four
   motor pins of the board image, CPU-timed GPIO in the control interrupt
   (~27 us per frame; the encoder's timer + DMA design can replace it).
   One host-tested decision (`esc_frames`): throttle only while armed,
   otherwise stop; only beeps on the disarmed command path. With a battery
   and props off the ESCs recognise the signal and beep on
   `COMMAND_LONG` 31010 (one command, one beep). Worst step ~750 us, 0
   overruns. Open before the first arm: motor order and spin direction.

Baro over I2C - done (F15f, 2026-11-13): register-level F4 I2C master
(400 kHz, bounded waits, reference-manual read endings so the control
interrupt cannot cause an extra ACK) from the board image; the DPS310 is
read at 32 Hz in an async I/O task and handed to the 1 kHz loop through a
`Topic` (ADR-0002). GEPRC F405: 99.4 kPa, 0 errors. The worst step rose to
~930 us with baro fusion (still 0 overruns); fixed in F15i (697 us).
**DPS310 temperature on this chip (2026-11-13):** reads ~7 C with the
IMU at ~29 C. `COEF_SRCE` reads 0x2E (bit 7 = 0: coefficients for the
internal sensor); with the external sensor (one-off experiment) it reads
30 C and pressure is 337 Pa higher. Infineon's fuse-bit workaround (as in
INAV and ArduPilot, now in our driver) and an extra flushed temperature
measurement do not change it. Betaflight, INAV, PX4 and ArduPilot all
follow `COEF_SRCE`, so they would show the same. Flight is not affected:
altitude is relative to the boot reference. Absolute pressure is off by
~340 Pa; an override (e.g. pick the sensor whose temperature agrees with
the IMU) is an open, owner-level choice.

Parameters on the board - done (F15g, 2026-11-13): MAVLink parameter
protocol (list, read, set; same mapping as the SITL link) and storage in
flash sector 10. The F405 has one flash bank, so erasing stalls code fetch
for 1-2 s and the watchdog would fire: `MAV_CMD_PREFLIGHT_STORAGE`
(param1 = 1, refused while armed) puts the encoded table in reset-surviving
RAM and resets; the next boot writes it before the watchdog and the loop
start, then loads it. Verified on the GEPRC F405: a changed value survives
the reset ("params: saved and loaded").

Firmware CRC - done (F15h, 2026-11-13): the firmware carries a stamp
(`oxi_board::fwstamp`); `fwstamp <bin>` writes the image length and CRC-32
after the build, and the board checks its own flash at boot (~20 ms).
A mismatch is a CRITICAL STATUSTEXT and a critical heartbeat; an unstamped
development flash is reported as such. Verified on the GEPRC F405 with a
good and a deliberately corrupted image. Flash flow: build -> objcopy ->
`cargo run -p fwstamp -- <bin>` -> dfu-util.

On-board log, step 1 (ADR-0013 accepted, 2026-11-14): lossless `BLOCK`
frames in `oxi-log` (schema 10) - one framing per block, delta times, a
presence mask. SITL 10 s: inputs 76.5 -> 39 B/step; with outputs at
20 Hz 44.2 KB/s, ~6.3 min on 16 MB; replay identical. `sim-runner
--log-out-every N`. Step 2: writer policy `oxi_log::store` over the HAL
`Storage` (flights, oldest erased first, inputs-off tail ring, `NOTE`
frames), host-tested on the in-memory NOR model. Step 3: W25Q driver
(flash family), `FlashStorage`, SPI2 + `flash0` on the GEPRC board; the
firmware logs from boot (writer in thread mode, I/O tasks on an interrupt
executor). Measured: ~40 KB/s, 0 drops; a bitwise CRC first cost 1.08 ms
per step (overruns), table CRC + opt-level 3 -> feed 311 us, step 823 us
worst, 0 overruns. Next: download over MAVLink, logdec, LOG_MODE.

Serial ports, ADR-0014 (2026-11-14): the board file states what each UART
physically is (pins, `rx_inverted`, `label`), the MCU table whether it can
invert; `oxi_board::ports::check` is the one rule (boardlint, firmware,
ground station). User choice `SER1_FUNC`..`SER6_FUNC` (next boot), board
capability `SERn_ALLOW` (read-only). Board image v2. GEPRC F405: ports 1,
2, 6 allow none/MAVLink/CRSF/UBX/SmartAudio (no SBUS: no inverter, F4
cannot invert); SBUS chosen on port 6 is refused at boot with the reason.
Amended the same day: `SERn_FUNC` is a role (0 none, 1 telemetry, 2 RC,
3 GPS, 4 VTX) and the receiver protocol moved to `RC_PROTO` (0 board
default, 1 CRSF, 2 SBUS), as in Betaflight/INAV; `SERn_ALLOW` stays a
protocol mask, board files and the rule are unchanged. 26 core parameters.
Board: 32 parameters, `RC_PROTO = 2` gives `port 2: sbus needs an inverted
RX`. F405: text 127 164 B, rodata 7 844 B; loop max 786 us, 0 overruns.

Pre-flight review (2026-11-14), a read of firmware, platform layer, core,
estimator, controllers and the main drivers before the first arm. Fixed:
vehicle model from `VEH_MASS`/`VEH_ARM`/`VEH_THRUST_MAX` instead of the
fixed 2 kg reference; DFU reboot and the watchdog test refused while
armed; heartbeat carries the armed flag and flight mode; position modes
need a valid heading; failsafe with attitude but no height levels the
vehicle and does not mistake a meaningless climb rate for a landing; a
panic stops the control loop (watchdog reset blocks arming) instead of
leaving it flying without I/O; status rotation picked the RC lines with
the wrong modulus. F405 after this: text 126 988 B, rodata 7 688 B.
Still open from the review: motor order and direction against the
core's order (props-off test), a mission waypoint is skipped after an RC
hold, home stays in the old local frame after an estimator reset, IMU and
control loop run on unsynchronised 1 kHz clocks, telemetry rates follow
the loop count not time, `Uart::write` timeout is marginal at 4800 baud,
two devices on one SPI bus are not guarded (boardlint should refuse).

Vehicle model without asking the user (owner's decision, 2026-11-14).
Principle: Oxipilot sits between hobby and industry, and setup must not
ask for what the vehicle can find out itself; PX4 and ArduPilot do not
ask for mass, arm or motor thrust (they learn the hover throttle), so
neither do we. `VEH_MASS`, `VEH_ARM` and `VEH_THRUST_MAX` were removed the
same day (23 core parameters); the firmware runs on the reference model
and the learned thrust gain. Board: 29 parameters served, saved
choices kept (stored by name); text 127 492 B, rodata 7 384 B.
Measured in the simulator (core keeps the 2 kg reference model, the
simulated vehicle differs, AltHold climb to 3 m, hold, 15 degree roll step):

| Simulated vehicle | Result |
|---|---|
| 0.6 kg / 0.11 m and 0.25 kg / 0.065 m, same thrust-to-weight (2.4) | as the reference: height within 0.07 m, roll step 11.6 degrees |
| 4 kg / 0.35 m, thrust-to-weight 2.0 | flies; height within 0.03 m |
| reference size, thrust-to-weight 1.6 | flies; slow climb, 8 degrees of tilt on the way up |
| reference size, thrust-to-weight 3.6 and 4.9 | AltHold fails: ends on the ground |
| 0.25 kg, thrust-to-weight 6.5 | runs away to 90 m |

So size does not matter (for geometrically similar frames) and one number
does: thrust-to-weight, that is the hover thrust fraction. Not covered:
frames that are not geometrically similar, other motor time constants.
Done (same day), after reading how PX4 and ArduPilot do it (read log in
`docs/temiz-oda-politikasi.md`):
1. Cause of "ends on the ground": landing detection, not the height loop.
   "Descent wanted and vertical speed about zero for 300 ms" is also true
   at the top of an overshoot, and AltHold then cut the motors in the air.
   Now a suspected touchdown ramps the thrust to zero over 0.7 s first: in
   the air the vehicle sinks, is no longer still and gets its thrust back;
   on the ground it stays still and is landed (`update_landed`).
2. Thrust gain learned in flight (`learn_thrust_gain`): specific force on
   the body z axis over the thrust the model expected, first-order filter
   of 1 s, bounds 0.3 .. 5, not on the ground and not during a suspected
   touchdown. It scales the model's motor thrust, so height loop, INDI
   and allocation all use real newtons.
3. On the ground with an automatic throttle the idle-disarm timer runs
   whatever the climb controller asks (AltHold with the stick at 1100 us
   used to sit armed for ever).
Simulator, AltHold take-off from the ground with nothing learned, hold,
roll step, land (`vehicles_the_model_does_not_describe_fly_and_land_in_althold`):
thrust-to-weight 1.6 to 6.5, 0.25 kg to 4 kg: all hold height within
0.1 m, overshoot under 0.25 m, gain within 5 % of the truth, land and
disarm. F405: text 127 908 B (+744), rodata 7 844 B. Still open here: the gain is not stored across boots (every
flight starts from the model and learns within about a second); frames
that are not geometrically similar and other motor time constants are
not covered by the simulator runs.

Motor outputs, motor test, RC arm and modes (ADR-0015, 2026-11-14):
`OUT1_FUNC`..`OUT8_FUNC` (motor position per output, default Betaflight
numbering; arming refused unless each position has one output),
`MOT_REV` (DShot direction commands every 2 s while disarmed),
`MAV_CMD_DO_MOTOR_TEST` with the owner's limits (no throttle cap; one
output, disarmed, 3 s, stops on link loss, arming, throttle up; OxiDeck
asks for a "propellers removed" switch). RC frames now reach the core:
`RC_MAP_*`, arm switch `RC_ARM_CH`, mode switch `RC_MODE_CH` +
`RC_MODE1..6`. Arm refusals and mode changes are STATUSTEXT. 44 core
parameters. Not yet tested with a battery on the board. Next for other
frames: one firmware, the vehicle type chosen by a parameter (as INAV,
not ArduPilot's separate binaries; ADR-0007/0008 already plan for it):
frame tables (quad +, hexa, octo) for `OUTn_FUNC`, then plane and rover
output roles.

Loop overruns while armed (2026-11-15): with RC arming on the board,
the armed loop reached 1087 us, 88 overruns, log feed ~460 us; the
earlier "board silent, OxiDeck cannot connect" is most likely a loop
that kept overrunning and starved USB. `LOG_MODE` added (ADR-0013
amendment): normal (default, PX4-like rates, outputs encoded by the
writer) and replay (every input). Normal mode then copies the step's
inputs into a queue and an encoder task builds the blocks: feed 331 ->
20 us, log ~13 KB/s, disarmed loop max ~790 us (baro steps), 0 overruns.
Armed with RC (bench profile, no battery): loop max 845 us, 0 overruns over
3 minutes of arm/disarm and mode changes; mode switch gives Stabilize and
AltHold, PositionHold refused without a position ("no position for this
mode"), heartbeat carries armed + mode.

Frame types (ADR-0016, 2026-11-15): one firmware, `FRAME_TYPE` 0 quad X,
1 quad +, 2 hexa X, 3 hexa +, 4 octo X, 5 octo +; geometry tables in core
and sim (Betaflight motor order), least-squares allocation for any
balanced frame, `OUTn_FUNC` defaults per frame, arming refused when a
motor has no output or one beyond the board's outputs. SITL: every frame
takes off in AltHold, holds height within 0.15 m, follows a roll step and
lands. Log schema 11. Not done: tricopter, Y6/X8 coaxial, vehicle
classes (plane, VTOL, rover).

Audit of the code against plan and book (2026-11-15), fixed: the board
took no arm, disarm or mode command from the ground station (now through
`COMMANDS` into the core; disarm no longer depends on RC); parameter
saving would have silently stopped at the 49th parameter (store 1024 ->
2048 B, build-time check, FAILED instead of a false ACCEPTED); in a
height mode a bumped arm switch with the stick at the bottom disarmed in
the air (now only on the ground); a notice could displace a heartbeat;
arming refused when two RC functions share a channel (`RcChannels`).
OxiDeck: frame table self-check, channel clash warning. VTX band and
channel (`VTX_BAND`, `VTX_CHANNEL`, SmartAudio set channel) and the
OxiDeck VTX section. 48 core parameters. Never verified on hardware and
still open: `MOT_REV`, RC-loss failsafe while armed, frames other than
quad X, VTX channel change.
Board: disarm and DO_SET_MODE from the ground get the core's answer
(`refused: already so`, `refused: not armed`), save works with the
larger store, 54 parameters, loop max 773 us, 0 overruns; text 137 092 B,
rodata 12 556 B.

ADR-0017 (2026-11-16): PX4-style switches (`RC_RTL_CH`, `RC_KILL_CH`
added; OxiDeck finds channels by "Detect") and VTX control for any
transmitter: SmartAudio 1/2/2.1 and IRC Tramp (`VTX_PROTO`), power by
level (`VTX_LEVEL`) from the levels the transmitter reports, frequency
(`VTX_FREQ`) besides the standard table, pit mode (`VTX_PIT`); the VTX
table (bands, labels) lives in OxiDeck and imports Betaflight VTX table
files. Board file: every UART of the GEPRC F405 listed (USART3, UART4,
UART5 were missing; platform drives UART4/5 now), status LED (`[board]
led`, image v3, `led.rs` patterns). 54 core parameters. Host-tested only:
Tramp, SmartAudio 1/2, frequency and pit commands, Return and Kill
switches.
Board: image v3 and firmware flashed, 60 parameters, `ports 1:sa 2:crsf
3:off 4:off 5:off 6:ubx-`, all six `SERn_ALLOW` 119, saved settings kept;
text 141 444 B, rodata 13 656 B, bss 28 824 B.

IMU axes, motor response and Manual mode (2026-11-16): the motor response
test on the bench showed roll/pitch answered backwards and the outputs
swinging with the sticks centred; the board's estimate read roll 179 deg
level on the desk. Cause: the IMU chip's z-up frame was never turned into
the core's FRD frame (`platform_embassy::board::rotate`; SITL sensors are
FRD already, so tests could not see it). Fixed and checked by hand: tilt
right roll +94, left -85, nose down pitch -88, up +77. Arming is refused
when not level (`NotLevel`). The bench limit now scales motor commands
into idle..30 % instead of cutting at 30 % (cutting hid every difference
at mid throttle). Motor outputs go out as `SERVO_OUTPUT_RAW`. New mode
Manual (rate, `ACRO_RATE`, mode code 1). Board, after the fix: every stick
in Stabilize and Manual moves the right motors (roll right: left up, right
down; pitch forward: rear up, front down; yaw right: front right and rear
left up). Every earlier board test ran on an upside-down estimate.
Rates and expo for Manual (`ACRO_RATE`, `ACRO_YAW_RATE`, `ACRO_EXPO`,
`ACRO_EXPO_Y`, PX4's curve). 58 core parameters. F405: text 144 700 B,
rodata 14 360 B, bss 29 144 B.

Audit 2 (2026-11-16): a cross-cutting audit of core, firmware and docs,
fixed in one working tree. **None of it has been flashed or verified on
the board yet.**
Core: with a manual throttle (Stabilize, Manual) landing needs the stick
at the bottom and a vertical estimate, and take-off needs the stick above
the bottom plus near-hover thrust, a climb or a 0.5 m rise over the
last idle height (a strong quad at a low hover stick latched "landed" in
the air); Manual is refused while a fence action is forced, as the other
operator modes; the kill switch blocks every arm (ground station too); the
Return switch acts on an edge and its first reading is not one; Manual has
no tilt compensation (the stick is the thrust); Manual flies on the gyro
alone and the failsafe takes over when the gyro is lost (100 ms without a
plausible sample); the arming tilt limit is a fixed 30 degrees, not
`STAB_TILT_MAX`. New: **platform faults block arming** (`PlatformFault`:
firmware CRC mismatch, board setup not `BOOT_OK`, parameter store corrupt
or save failed; `Config::platform_fault`, in the log header, schema 11 ->
12; the parameter case recovers by checking and saving, which restarts
into a valid store) and **a ground-station or onboard disarm in the air is
refused** (`NotLanded`, COMMAND_ACK DENIED) unless forced with param2
21196 (taken as a confirmed emergency stop); the RC arm and kill switches
work in the air as before. Wire codes 19 and 20.
Embedded: rotation codes renamed to Betaflight's `cw0` .. `cw270_flip`
with exactly Betaflight's meanings (board files `cw180`, `cw90`); MAVLink
commands need exact values (param1 1.0/0.0, exact mode integers) and a
matching target system; Land accepted on the board (`DO_SET_MODE` LAND);
save failures reported precisely (erase vs program, which table is in
effect); the log stays off when the log flash shares the IMU's SPI bus
(boardlint rejects it too); the UART TX wait is bounded by the baud rate
(byte time from `BRR`), not a fixed count; SmartAudio 2.1 power list read
with its leading 0 dBm (pit) entry; armed re-checked right before a
parameter save or DFU reboot; a motor test is published in a safe order
(invalidate first, output last) against the control interrupt; the motor
list is not compacted (an output that cannot be driven ends the list, so
output k stays motor k + 1); `UartError` and DMA docs list UART4/5.
Docs: book pages for boot faults, parameter-store recovery, disarm rules
and MAVLink ARM_DISARM force; Turkish rows of this table touched in the
audit are in English. 58 core parameters (unchanged).
Re-verify on the board: arming refused with `firmware CRC mismatch:
reflash` on a stamped image altered after stamping (and armed again after a
proper flash); a corrupt or failed parameter store refuses arming with
`params reset to defaults: check, Save`, and a Save clears it after the
restart; GCS disarm while hovering refused (DENIED, STATUSTEXT) and with
param2 21196 accepted; arm switch and kill switch still cut in the air;
Manual take-off and landing detection with the real thrust-to-weight;
IMU orientation with the renamed `cw180` code (roll right +, nose down
-); SmartAudio 2.1 power levels and the highest level; motor test
output order with every motor connected; the UART TX bound at 4800 baud
(SmartAudio) and 420 kbaud (CRSF); Land from the ground station. F405:
text 146 476 B, rodata 14 464 B, bss 29 144 B.

Gyro calibration on request (2026-11-16): the owner asked for a gyro
calibration area in the ground station. The estimator already measures
the gyro bias at every start and tracks it, so no parameter was added
(nothing the vehicle can learn is asked or stored). New
`Command::CalibrateGyro` (wire tag 9; the note in `command.rs` that
calibration is not a command no longer holds for this one-shot),
`Event::GyroCalibration { ok }` (wire tag 20), `RejectReason::NotDisarmed`
(21), `Estimator::set_gyro_bias`; MAVLink `PREFLIGHT_CALIBRATION` param1 1
on the board and in SITL. OxiDeck: VEHICLE, Sensors: live body rates and
the button. Flashed: "gyro calibration done" on the GEPRC F405. F405:
text 147 596 B, rodata 14 536 B, bss 29 144 B.

Six-side accelerometer calibration (2026-11-16): what the owner meant by
calibration (hold the vehicle on each side, values stored on the
controller, as PX4/QGC, ArduPilot and INAV). `accel_cal.rs` in
`core-autopilot`, `Command::CalibrateAccel` (wire tag 10),
`Event::AccelCalSide` (21) and `Event::AccelCalibration` (22), six new
parameters `ACC_OFF_*` / `ACC_SCALE_*` (64 in all), applied in the
estimator; MAVLink `PREFLIGHT_CALIBRATION` param5 1. OxiDeck: VEHICLE,
Sensors: six tiles the vehicle ticks off, then Save. Board
(GEPRC F405, 2026-11-16): the owner ran all six sides from OxiDeck and
it works. F405: text
150 644 B, rodata 15 784 B, bss 29 192 B. Still open: level trim (board
not mounted flat), compass calibration when a compass is fitted.

Also open: the worst-case step. F15i keeps fusions and the covariance
prediction in separate steps (worst 697 us with baro), but the worst step
is still about three times the typical one (~700 vs ~200 us, armed with
RC and log ~845 us). Its cause is not measured yet; the F15b guess
(numeric Jacobians in the 100 ms pseudo updates) no longer applies as
such, since `numeric_rows` is test-only and the drag rows are analytic.
(The on-board flight log, F15n / ADR-0013, and the firmware CRC check at
boot, F15h, both listed here before, are done.) Design
watch: Betaflight moved from one binary + runtime config to per-board
builds because of flash size; the plan's custom-build path (Faz 2) is the
answer when the driver set outgrows Tier 0 flash.

## Bana kapalı, proje sahibine ait paketler

Bunlar kod işi değildir ve yazılım tarafından tamamlanamaz. Kod tarafındaki
yerleri hazırlanmıştır (dosya ve politika iskeletleri mevcut).

| Paket | Neden dışarıda | Hazırlanan yer |
|---|---|---|
| CLA metninin FSEK uyumlu yazdırılması | Fikri mülkiyet avukatı gerekir; şablon kopyalanmayacak | `CONTRIBUTING.md` (gereksinimler yazılı) |
| Bağlama istisnası (linking exception) metni | Aynı | `docs/lisanslama.md` §5 |
| TÜRKPATENT marka başvurusu (Sınıf 9 + 42) | Resmî başvuru | `docs/lisanslama.md` §6 |
| SHGM ile ilk temas, sertifikasyon test kapsamı sorgusu | Kurumsal yazışma | `core-compliance` izole tutuldu |
| Flight test on the real F405 board | Physical hardware | `crates/firmware` is flashed and bench-tested on the GEPRC F405 (F15b onward); the first flight is the owner's |
| HIL test tezgâhı kurulumu | Fiziksel donanım | `crates/platform-hil` iskeleti |
| Ferrocene ticari lisansı | Satın alma; Faz 3 kalemi | `rust-toolchain.toml` pinli, sürüm uyumu izlenebilir |

## Faz 1'e taşınan açık sorular

Bunlar şimdi karara bağlanmaz, ölçümle kapanır:

1. **Embassy WCET'i yeterli mi?** Faz 1 sonunda ölçülür; yetersizse RTIC'e
   geçilir (ADR-0002 yedek planı).
2. **Tier 0 sürücü paketi kaç sürücü taşıyabilir?** Boyut kapısı ölçtükçe
   netleşir (ADR-0007).
3. **İHATTYS protokolü** yayımlanmadı; adaptör sınırı çizildi, içi boş.
4. **`logdec` lisansı:** GPL'e mi geçecek, şema mı ayrılacak (A6 notları).

## Karara bağlananlar

- **`sim-runner` ve `replay` lisansı (2026-09-25, proje sahibi onayı):** GPL.
  Fizik, sensör ve araç modelleri Apache kalır. ADR-0004'e güncelleme eklendi.
