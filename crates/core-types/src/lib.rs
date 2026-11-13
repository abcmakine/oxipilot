// SPDX-License-Identifier: GPL-3.0-or-later
//! Otopilot çekirdeğinin ortak tipleri.
//!
//! Bu crate, çekirdeğin tüm katmanlarının konuştuğu dili tanımlar: zaman,
//! sensör örnekleri, durum, aktüatör komutları ve `Inputs`/`Outputs`
//! sözleşmesi.
//!
//! # Bağlayıcı kısıtlar
//!
//! - **Sıfır zorunlu bağımlılık.** Yalnızca `core` kullanılır. `serde` bir
//!   opsiyonel özelliktir ve host araçları (log çözücü, senaryo okuyucu) için
//!   açılır; Tier 0 firmware'ine girmez.
//! - **`no_std`, tahsis yok.** Tüm koleksiyonlar sabit boyutludur.
//! - **Zaman argümandır, çağrı değil** (ADR-0003). Bu crate bilinçli olarak
//!   `now()` benzeri bir fonksiyon *sunmaz*: [`Timestamp`] yalnızca dışarıdan
//!   verilebilir. Bu tek kısıt, SITL'i hızlandırılmış koşmayı ve girdi-tam
//!   log replay'i mümkün kılan şeydir.
//! - **`f32` disiplini.** F405 FPU'su tek duyarlıklıdır; çekirdekte `f64`
//!   kullanılmaz. Coğrafi koordinatlar bu yüzden tamsayı ölçekli tutulur
//!   (bkz. [`GnssFix`]).
//!
//! # Birim gösterimi
//!
//! Skaler birimler için newtype sarmalayıcı yerine **alan adı son eki**
//! kullanılır (`gyro_rps`, `accel_mps2`, `pressure_pa`). Bu, gömülü otopilot
//! pratiğiyle uyumludur ve matris/vektör matematiğinde newtype sürtünmesi
//! yaratmaz. Birim, alan adında ve doküman yorumunda daima açıktır.
#![no_std]
#![forbid(unsafe_code)]
#![deny(missing_docs)]

pub mod actuator;
pub mod command;
pub mod compliance;
pub mod event;
pub mod geo;
pub mod io;
pub mod limits;
pub mod mission;
pub mod mode;
pub mod param;
pub mod rc;
pub mod reset;
pub mod sensor;
pub mod state;
pub mod time;
pub mod vec;
pub mod vehicle_spec;

pub use actuator::{ActuatorSet, SaturationFlags};
pub use command::{Command, CommandSource, StampedCommand};
pub use compliance::{
    ComplianceConfig, ComplianceVerdict, FenceAction, GeofenceConfig, GeofenceVerdict,
    RemoteIdReport, RemoteIdStatus, TrafficServiceStatus,
};
pub use event::{Event, EventQueue, RejectReason, SensorKind, Severity};
pub use io::{Inputs, Outputs};
pub use limits::*;
pub use mission::{MissionError, MissionItem};
pub use mode::{ControlMode, FlightMode};
pub use param::{ParamId, ParamUpdate, ParamValue};
pub use rc::{LinkQuality, RcInput};
pub use reset::ResetCause;
pub use sensor::{
    AirspeedSample, BaroSample, GnssFix, GnssFixType, ImuSample, MagSample, RangeSample, SensorId,
};
pub use state::{State, StateFlags};
pub use time::{Duration, Timestamp};
pub use vec::{Quat, Vec3};
pub use vehicle_spec::{DofSpec, Domain, Wrench};
