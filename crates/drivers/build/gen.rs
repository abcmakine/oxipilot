// SPDX-License-Identifier: GPL-3.0-or-later
//! Manifest'ten sürücü enum'larını üreten kod (ADR-0007).
//!
//! `build.rs` bunu çağırır; aynı dosya lib testlerine de dahil edilir ki şema
//! kuralları cargo test ile denenebilsin. Host'ta koşar, `std` kullanır.

use std::collections::BTreeSet;
use std::fmt::Write as _;

use serde::Deserialize;

/// Manifest'in kökü. Bilinmeyen tür anahtarı (ör. `[[imuu]]`) hatadır.
#[derive(Deserialize, Default)]
#[serde(deny_unknown_fields)]
struct Manifest {
    #[serde(default)]
    imu: Vec<Entry>,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct Entry {
    id: String,
    module: String,
    bus: String,
    tier: Option<u8>,
    #[serde(default)]
    test_only: bool,
}

/// Bir sensör türünün üretim tarifi.
struct Kind {
    /// Manifest anahtarı.
    key: &'static str,
    enum_name: &'static str,
    trait_path: &'static str,
    /// Trait metodları: (imza, çağrı). `caps` gibi `&self` alanlar da olur.
    methods: &'static [(&'static str, &'static str)],
}

const IMU: Kind = Kind {
    key: "imu",
    enum_name: "ImuDevice",
    trait_path: "crate::imu::Imu",
    methods: &[
        ("fn init(&mut self) -> Result<(), DriverError>", "init()"),
        (
            "fn read(&mut self, t: Timestamp) -> Result<ImuSample, DriverError>",
            "read(t)",
        ),
        ("fn caps(&self) -> ImuCaps", "caps()"),
    ],
};

/// Desteklenen en yüksek tier. Yeni tier eklemek Cargo.toml'a özellik ister.
const MAX_TIER: u8 = 1;

/// Seçilen tier'lardan hangisinin derleneceği. `None`: hiçbir tier (yalnızca
/// test sürücüleri).
pub fn selected_tier(tier0: bool, tier1: bool) -> Option<u8> {
    if tier1 {
        Some(1)
    } else if tier0 {
        Some(0)
    } else {
        None
    }
}

/// Manifest metnini doğrular ve üretilen Rust kaynağını döndürür.
pub fn generate(manifest: &str, max_tier: Option<u8>) -> Result<String, String> {
    let m: Manifest = toml::from_str(manifest).map_err(|e| format!("manifest.toml: {e}"))?;

    let mut seen = BTreeSet::new();
    for (kind, entries) in [(&IMU, &m.imu)] {
        for e in entries {
            validate(kind, e)?;
            if !seen.insert(e.id.clone()) {
                return Err(format!("manifest.toml: `{}` iki kez tanımlı", e.id));
            }
        }
    }

    let mut out = String::new();
    out.push_str("// manifest.toml'dan build.rs ile üretildi; elle düzenlemeyin.\n\n");
    emit_kind(&mut out, &IMU, &m.imu, max_tier);
    Ok(out)
}

fn validate(kind: &Kind, e: &Entry) -> Result<(), String> {
    let at = format!("manifest.toml [[{}]] `{}`", kind.key, e.id);
    let id_ok = !e.id.is_empty()
        && e.id.starts_with(|c: char| c.is_ascii_lowercase())
        && e.id.split('-').all(|p| {
            !p.is_empty()
                && p.chars()
                    .all(|c| c.is_ascii_lowercase() || c.is_ascii_digit())
        });
    if !id_ok {
        return Err(format!(
            "{at}: id küçük harfle başlamalı, yalnızca [a-z0-9] ve tekil tire içermeli"
        ));
    }
    let module_ok = e.module.split("::").all(|p| {
        p.starts_with(|c: char| c.is_ascii_lowercase() || c == '_')
            && p.chars()
                .all(|c| c.is_ascii_lowercase() || c.is_ascii_digit() || c == '_')
    });
    if !module_ok {
        return Err(format!(
            "{at}: module crate köküne göre yol olmalı (ör. `imu::mock`)"
        ));
    }
    if e.bus != "spi" && e.bus != "i2c" {
        return Err(format!(
            "{at}: bus \"spi\" veya \"i2c\" olmalı, `{}` verildi",
            e.bus
        ));
    }
    match (e.tier, e.test_only) {
        (Some(_), true) => Err(format!("{at}: test_only sürücüye tier verilmez")),
        (None, false) => Err(format!("{at}: tier eksik")),
        (Some(t), false) if t > MAX_TIER => {
            Err(format!("{at}: tier {t} desteklenmiyor (0..={MAX_TIER})"))
        }
        _ => Ok(()),
    }
}

/// `mock-imu` -> `MockImu`, `icm42688p` -> `Icm42688p`.
fn variant_name(id: &str) -> String {
    id.split('-')
        .map(|p| {
            let mut c = p.chars();
            c.next()
                .map(|f| f.to_ascii_uppercase().to_string() + c.as_str())
                .unwrap_or_default()
        })
        .collect()
}

fn emit_kind(out: &mut String, kind: &Kind, entries: &[Entry], max_tier: Option<u8>) {
    // Tier filtresi burada uygulanır; test sürücüleri cfg ile kapılanır
    // çünkü build.rs `cfg(test)`'i göremez.
    let compiled: Vec<&Entry> = entries
        .iter()
        .filter(|e| e.test_only || e.tier.is_some_and(|t| max_tier.is_some_and(|m| t <= m)))
        .collect();
    let gate = |e: &Entry| {
        if e.test_only {
            "#[cfg(any(test, feature = \"mock\"))]\n"
        } else {
            ""
        }
    };
    let en = kind.enum_name;

    let _ = writeln!(
        out,
        "/// Derlemeye giren `{key}` sürücüleri; `S` SPI, `I` I2C cihaz tipidir.\n\
         ///\n\
         /// Varyantlar `manifest.toml`'dan üretilir (ADR-0007): vtable yok, tahsis yok.\n\
         pub enum {en}<S, I> {{",
        key = kind.key
    );
    for e in &compiled {
        let ty = if e.bus == "spi" { "S" } else { "I" };
        let _ = writeln!(
            out,
            "    /// `{id}` (`{bus}`)\n    {g}    {v}(crate::{m}::Driver<{ty}>),",
            id = e.id,
            bus = e.bus,
            g = gate(e),
            v = variant_name(&e.id),
            m = e.module
        );
    }
    out.push_str(
        "    #[doc(hidden)]\n    \
         __Never(core::convert::Infallible, core::marker::PhantomData<(S, I)>),\n}\n\n",
    );

    // Kimlik listeleri ve fabrika.
    let _ = writeln!(
        out,
        "impl<S: SpiDevice, I: I2c> {en}<S, I> {{\n    \
         /// Bu binary'de derli sürücü kimlikleri.\n    \
         pub const IDS: &'static [&'static str] = &["
    );
    for e in &compiled {
        let _ = writeln!(out, "        {}\"{}\",", gate(e).trim_end(), e.id);
    }
    out.push_str(
        "    ];\n\n    \
         /// Manifest'teki tüm kimlikler (tier filtresinden bağımsız).\n    \
         pub const MANIFEST_IDS: &'static [&'static str] = &[",
    );
    for e in entries {
        let _ = write!(out, "\"{}\", ", e.id);
    }
    out.push_str(
        "];\n\n    \
         /// Kimliği verilen sürücüyü verilen bus üzerinde kurar (init etmez).\n    \
         ///\n    \
         /// Hata durumunda bus geri verilir; platform başka bir sürücüyü\n    \
         /// deneyebilir.\n    \
         #[allow(unused_variables)]\n    \
         pub fn create(\n        id: &str,\n        bus: BusHandle<S, I>,\n        \
         sensor: SensorId,\n    ) -> Result<Self, (DriverError, BusHandle<S, I>)> {\n        \
         match (id, bus) {\n",
    );
    for e in &compiled {
        let v = variant_name(&e.id);
        let arm = if e.bus == "spi" {
            format!(
                "BusHandle::Spi(b)) => Ok(Self::{v}(crate::{}::Driver::new(b, sensor)))",
                e.module
            )
        } else {
            format!(
                "BusHandle::I2c(b, addr)) => Ok(Self::{v}(crate::{}::Driver::new(b, addr, sensor)))",
                e.module
            )
        };
        let _ = writeln!(
            out,
            "            {}(\"{}\", {arm},",
            gate(e).trim_end(),
            e.id
        );
    }
    out.push_str(
        "            (id, bus) if Self::IDS.contains(&id) => Err((DriverError::BusMismatch, bus)),\n            \
         (id, bus) if Self::MANIFEST_IDS.contains(&id) => Err((DriverError::NotCompiled, bus)),\n            \
         (_, bus) => Err((DriverError::UnknownDriver, bus)),\n        }\n    }\n}\n\n",
    );

    // Trait impl: her metot için bir match.
    // Varyantsız yapılandırmada (ör. yalnızca tier0, tier0 sürücüsü yok)
    // argümanlar kullanılmaz.
    let _ = writeln!(
        out,
        "#[allow(unused_variables)]
impl<S: SpiDevice, I: I2c> {} for {en}<S, I> {{",
        kind.trait_path
    );
    for (sig, call) in kind.methods {
        let _ = writeln!(out, "    {sig} {{\n        match self {{");
        for e in &compiled {
            let _ = writeln!(
                out,
                "            {}Self::{}(d) => d.{call},",
                gate(e).trim_end(),
                variant_name(&e.id)
            );
        }
        out.push_str("            Self::__Never(n, _) => match *n {},\n        }\n    }\n");
    }
    out.push_str("}\n");
}
