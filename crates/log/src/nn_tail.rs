// SPDX-License-Identifier: BSD-3-Clause
//! Schema 31 (ADR-0054): the neural-network door's records, only in a
//! build with the `nn` feature. A `STEP` payload ends with
//! `Inputs::nn_result` when the step had one; an `OUTPUTS` payload ends
//! with the five ports' status when any port is not off. A payload without
//! the tail is schema 31's, so a log of a board without the door reads the
//! same.
//!
//! ```text
//! NnResult:     port u8, len u8, seq u32, model_hash u32, ood u8, y 8 x f32
//! NnPortStatus: state u8 (0 off, 1 shadow, 2 standby, 3 engaged,
//!               4 latched), events u8, blend f32, term 3 x f32, age u16
//! ```

use core_types::Outputs;
use core_types::nn::{NnPortState, NnPortStatus, NnResult};

use crate::wire::{DecodeError, Reader, Wire, Writer};

impl Wire for NnResult {
    fn put(&self, w: &mut Writer<'_>) {
        self.port.put(w);
        self.len.put(w);
        self.seq.put(w);
        self.model_hash.put(w);
        self.ood.put(w);
        for v in &self.y {
            v.put(w);
        }
    }
    fn get(r: &mut Reader<'_>) -> Result<Self, DecodeError> {
        Ok(Self {
            port: Wire::get(r)?,
            len: Wire::get(r)?,
            seq: Wire::get(r)?,
            model_hash: Wire::get(r)?,
            ood: Wire::get(r)?,
            y: get_array(r)?,
        })
    }
}

fn get_array<const N: usize>(r: &mut Reader<'_>) -> Result<[f32; N], DecodeError> {
    let mut a = [0.0; N];
    for v in &mut a {
        *v = f32::get(r)?;
    }
    Ok(a)
}

impl Wire for NnPortState {
    fn put(&self, w: &mut Writer<'_>) {
        let tag: u8 = match self {
            Self::Off => 0,
            Self::Shadow => 1,
            Self::Standby => 2,
            Self::Engaged => 3,
            Self::Latched => 4,
        };
        tag.put(w);
    }
    fn get(r: &mut Reader<'_>) -> Result<Self, DecodeError> {
        match u8::get(r)? {
            0 => Ok(Self::Off),
            1 => Ok(Self::Shadow),
            2 => Ok(Self::Standby),
            3 => Ok(Self::Engaged),
            4 => Ok(Self::Latched),
            t => Err(DecodeError::BadTag(t)),
        }
    }
}

impl Wire for NnPortStatus {
    fn put(&self, w: &mut Writer<'_>) {
        self.state.put(w);
        self.events.put(w);
        self.blend.put(w);
        for v in &self.term {
            v.put(w);
        }
        self.age.put(w);
    }
    fn get(r: &mut Reader<'_>) -> Result<Self, DecodeError> {
        Ok(Self {
            state: Wire::get(r)?,
            events: Wire::get(r)?,
            blend: Wire::get(r)?,
            term: get_array(r)?,
            age: Wire::get(r)?,
        })
    }
}

/// Writes the ports' status after an `OUTPUTS` payload, when any port is
/// not off.
pub(crate) fn put(w: &mut Writer<'_>, o: &Outputs) {
    if o.nn.iter().any(|p| *p != NnPortStatus::OFF) {
        for p in &o.nn {
            p.put(w);
        }
    }
}

/// Reads the ports' status after an `OUTPUTS` payload, if it is there.
pub(crate) fn get(r: &mut Reader<'_>, mut o: Outputs) -> Result<Outputs, DecodeError> {
    if !r.at_end() {
        for p in &mut o.nn {
            *p = NnPortStatus::get(r)?;
        }
    }
    Ok(o)
}

#[cfg(test)]
mod tests {
    use crate::{LoggedStep, decode_outputs, write_outputs, write_step};
    use core_types::nn::{NN_OUT_MAX, NnPortState, NnPortStatus, NnResult, port_events};
    use core_types::{Inputs, Outputs, Timestamp};

    fn payload(frame: &[u8]) -> &[u8] {
        let n = usize::from(u16::from_le_bytes([frame[3], frame[4]]));
        &frame[5..5 + n]
    }

    #[test]
    fn a_step_with_a_result_round_trips_and_one_without_is_schema_30s() {
        let mut y = [0.0; NN_OUT_MAX];
        y[0] = 0.04;
        y[1] = f32::NAN;
        let r = NnResult {
            port: 1,
            len: 3,
            seq: u32::MAX,
            model_hash: 0xDEAD_BEEF,
            ood: 2,
            y,
        };
        let mut buf = [0u8; 512];
        let n = write_step(
            Timestamp::from_micros(5),
            &Inputs {
                nn_result: Some(r),
                ..Inputs::empty()
            },
            &mut buf,
        )
        .unwrap();
        let s = LoggedStep::decode(payload(&buf[..n])).unwrap();
        let got = s.nn_result.unwrap();
        assert_eq!(
            (got.port, got.seq, got.model_hash, got.ood),
            (1, u32::MAX, 0xDEAD_BEEF, 2)
        );
        assert!(
            got.y
                .iter()
                .zip(y.iter())
                .all(|(a, b)| a.to_bits() == b.to_bits())
        );
        assert_eq!(s.inputs().nn_result.map(|r| r.seq), Some(u32::MAX));
        // Without a result: not one byte more than schema 31.
        let m = write_step(Timestamp::from_micros(5), &Inputs::empty(), &mut buf).unwrap();
        assert_eq!(m + 11 + 4 * NN_OUT_MAX, n);
        assert!(
            LoggedStep::decode(payload(&buf[..m]))
                .unwrap()
                .nn_result
                .is_none()
        );
    }

    #[test]
    fn the_ports_status_round_trips_and_all_off_adds_nothing() {
        let mut o = Outputs::default();
        let mut buf = [0u8; 1024];
        let off = write_outputs(&o, &mut buf).unwrap();
        assert_eq!(decode_outputs(payload(&buf[..off])).unwrap(), o);
        o.nn[3] = NnPortStatus {
            state: NnPortState::Engaged,
            events: port_events::ENGAGED,
            blend: 0.25,
            term: [0.1, -0.2, 0.3],
            age: 4,
        };
        let on = write_outputs(&o, &mut buf).unwrap();
        assert_eq!(on, off + 5 * 20);
        assert_eq!(decode_outputs(payload(&buf[..on])).unwrap(), o);
    }
}
