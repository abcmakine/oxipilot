// SPDX-License-Identifier: BSD-3-Clause
//! `model_tests!`: the tests every generated model gets.
//!
//! `tools/nngen` keeps one line per model in `crates/core-nn/tests/models.rs`:
//!
//! ```ignore
//! core_nn::model_tests!(example_mlp);
//! ```
//!
//! which expands to a module of host tests over
//! `core_nn::models::example_mlp`: the trainer's outputs (`GOLDEN_IN`,
//! `GOLDEN_OUT`, from `golden.json`) are matched within [`GOLDEN_ABS`] +
//! [`GOLDEN_REL`] x |expected|, a non-finite input gives `None`, two runs
//! give the same bits, an input outside its training range is counted,
//! and the stored hash is the hash of the tables. Nothing here is linked
//! into a firmware: a macro that is not invoked emits no code.

/// Absolute tolerance of a golden output (the trainer sums in another
/// order, sometimes in another precision).
pub const GOLDEN_ABS: f32 = 1.0e-5;
/// Relative tolerance of a golden output.
pub const GOLDEN_REL: f32 = 1.0e-4;

/// Whether `got` matches the trainer's `want` within the golden tolerance.
#[must_use]
pub fn golden_close(got: f32, want: f32) -> bool {
    let d = got - want;
    let d = if d < 0.0 { -d } else { d };
    let w = if want < 0.0 { -want } else { want };
    d <= GOLDEN_ABS + GOLDEN_REL * w
}

/// The host tests of one generated model (see the module text).
#[macro_export]
macro_rules! model_tests {
    ($name:ident) => {
        mod $name {
            use $crate::Model as _;
            use $crate::models::$name as m;

            #[test]
            fn golden_outputs_match_the_trainer() {
                assert!(!m::GOLDEN_IN.is_empty());
                for (x, want) in m::GOLDEN_IN.iter().zip(m::GOLDEN_OUT.iter()) {
                    let got = m::MODEL.infer(x).expect("a golden input has an answer");
                    for (g, w) in got.iter().zip(want.iter()) {
                        assert!(
                            $crate::testkit::golden_close(*g, *w),
                            "{x:?}: got {g}, want {w}"
                        );
                    }
                }
            }

            #[test]
            fn a_non_finite_input_gives_none() {
                for bad in [f32::NAN, f32::INFINITY, f32::NEG_INFINITY] {
                    for i in 0..m::INPUTS {
                        let mut x = m::GOLDEN_IN[0];
                        x[i] = bad;
                        assert_eq!(m::MODEL.infer(&x), None, "input {i} = {bad}");
                    }
                }
            }

            #[test]
            fn two_runs_give_the_same_bits() {
                for x in &m::GOLDEN_IN {
                    let a = m::MODEL.infer(x).expect("an answer");
                    let b = m::MODEL.infer(x).expect("an answer");
                    assert_eq!(a.map(f32::to_bits), b.map(f32::to_bits));
                }
            }

            #[test]
            fn an_input_outside_its_range_is_counted() {
                let mut x = m::GOLDEN_IN[0];
                x[0] = m::MODEL.norm.in_max[0] + 1.0e3;
                let r = m::MODEL
                    .infer_full(&x)
                    .expect("a clamped input still has an answer");
                assert!(r.ood >= 1);
            }

            #[test]
            fn the_stored_hash_is_the_hash_of_the_tables() {
                assert_eq!(
                    $crate::hash::model_hash(m::MODEL.layers, &m::MODEL.norm),
                    m::MODEL.hash()
                );
            }

            #[test]
            fn the_sizes_are_the_generated_ones() {
                assert_eq!(m::MODEL.macs(), m::MACS);
                assert_eq!(m::GOLDEN_IN.len(), m::GOLDEN_OUT.len());
            }
        }
    };
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_golden_tolerance_is_absolute_near_zero_and_relative_far_from_it() {
        assert!(golden_close(0.0, 0.000_009));
        assert!(!golden_close(0.0, 0.000_02));
        assert!(golden_close(1000.0, 1000.09));
        assert!(!golden_close(1000.0, 1000.2));
    }
}
