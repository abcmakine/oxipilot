// SPDX-License-Identifier: BSD-3-Clause
//! Parameter updates and the parameter table by name (ADR-0043).

use super::codec::{DecodeError, Reader, Wire, Writer};
use core_types::{ParamId, ParamUpdate, ParamValue};
use oxi_params::Table as _;

wire_struct!(ParamUpdate { t, id, value });

/// Parameters a log names that this build's table does not have
/// (ADR-0043 part 4): the decoder keeps the known values and counts these.
#[derive(Clone, Copy, PartialEq, Eq, Debug, Default)]
pub struct UnknownParams {
    /// How many entries of the log named no parameter of this build.
    pub count: u16,
    /// The first of them, in the log's order.
    pub first: [Option<ParamId>; 4],
}

impl UnknownParams {
    fn note(&mut self, id: ParamId) {
        if let Some(slot) = self.first.iter_mut().find(|s| s.is_none()) {
            *slot = Some(id);
        }
        self.count = self.count.saturating_add(1);
    }
}

/// Decodes the parameter table of a header: names unknown to this build
/// are counted in `unknown` and skipped; a known name with a value its
/// definition refuses (type, range) fails with [`DecodeError::BadParam`].
pub(crate) fn get_params(
    r: &mut Reader<'_>,
    unknown: &mut UnknownParams,
) -> Result<core_autopilot::params::Params, DecodeError> {
    let mut p = core_autopilot::params::Params::DEFAULT;
    let n = u16::get(r)?;
    for _ in 0..n {
        let id = ParamId::get(r)?;
        let v = ParamValue::get(r)?;
        set_param(&mut p, id, v, unknown)?;
    }
    Ok(p)
}

/// Sets one logged entry: a name unknown to this build is counted in
/// `unknown`; a known name with a value its definition refuses (type,
/// range) fails with [`DecodeError::BadParam`].
pub(crate) fn set_param(
    p: &mut core_autopilot::params::Params,
    id: ParamId,
    v: ParamValue,
    unknown: &mut UnknownParams,
) -> Result<(), DecodeError> {
    match p.set(&id, v, false) {
        Ok(_) => Ok(()),
        Err(oxi_params::ParamError::Unknown) => {
            unknown.note(id);
            Ok(())
        }
        Err(_) => Err(DecodeError::BadParam),
    }
}

/// The parameter table as `(name, value)` pairs, so a log stays readable when
/// the table order changes. A name this build does not have is skipped
/// (see [`get_params`] for the count); an invalid value fails decoding.
impl Wire for core_autopilot::params::Params {
    fn put(&self, w: &mut Writer<'_>) {
        u16::try_from(self.len()).unwrap_or(u16::MAX).put(w);
        for (i, d) in Self::DEFS.iter().enumerate() {
            ParamId::from_name(d.param.name).put(w);
            self.get(i).unwrap_or(d.param.default).put(w);
        }
    }
    fn get(r: &mut Reader<'_>) -> Result<Self, DecodeError> {
        get_params(r, &mut UnknownParams::default())
    }
}
