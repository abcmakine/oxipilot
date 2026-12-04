// SPDX-License-Identifier: BSD-3-Clause
//! `NN_STRICT` 1's arm refusal (ADR-0054 sections 5.2 and 7): what the
//! hobby profile (0, the default) only reports, the strict one refuses an
//! arm for. Only ports in active mode (`NN_<PORT>_MODE` 2) count: a port
//! off or in shadow never acts, so it never holds the vehicle on the
//! ground. With `NN_ENABLE` 0 nothing is checked.
//!
//! An active port refuses, in port order, when:
//! - its boot check fails ([`super::boot::check`]): `NnBudget` for the
//!   budget or the age, `NnModelMismatch` for the model or an input,
//!   `NnNoSource` for a source that does not feed it;
//! - its last refused result was another model's (`NnModelMismatch`);
//! - it has no fresh valid result (`NnNoSource`): the source is silent or
//!   every result is refused. For the monitor this is "nothing watches".

use core_types::RejectReason;
use core_types::nn::NnPort;

use crate::Autopilot;

impl Autopilot {
    /// Why `NN_STRICT` 1 refuses an arm now (`None`: it does not, or the
    /// profile is the hobby one).
    #[inline(never)]
    pub(crate) fn nn_arm_refusal(&self) -> Option<RejectReason> {
        let n = &self.params.nn;
        if n.enable != 1 || n.strict != 1 {
            return None;
        }
        // The ports' state is the last step's: commands come before them
        // in the step, so the age is counted from the step before.
        #[allow(clippy::cast_possible_truncation, reason = "the step counter wraps")]
        let seq = (self.steps as u32).wrapping_sub(1);
        let loop_hz = self.config.loop_rate_hz;
        for (i, p) in NnPort::ALL.into_iter().enumerate() {
            if super::boot::port_mode(&self.params, p) != 2 {
                continue;
            }
            if let Some(off) = self.nn_off(p) {
                return Some(off.reject_reason());
            }
            let port = &self.nn.ports[i];
            if port.mismatched() {
                return Some(RejectReason::NnModelMismatch);
            }
            if !port.fresh(seq, loop_hz) {
                return Some(RejectReason::NnNoSource);
            }
        }
        None
    }
}
