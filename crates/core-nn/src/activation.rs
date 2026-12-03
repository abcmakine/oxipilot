// SPDX-License-Identifier: BSD-3-Clause
//! The element-wise functions between layers.
//!
//! Only functions without `exp`: they cost a compare each and give the
//! same bits everywhere. A `NaN` passes through unchanged (every compare
//! with it is false), so the output check of the forward pass still sees
//! it instead of a silent zero.

/// An activation, applied to every output of a layer.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Activation {
    /// `y = x` (the last layer of a regression model).
    Identity,
    /// `y = max(x, 0)`.
    Relu,
    /// `y = x` clamped to `-1..1` (PyTorch `Hardtanh`, ONNX `Clip(-1, 1)`).
    HardTanh,
}

impl Activation {
    /// Every activation, in code order.
    pub const ALL: [Self; 3] = [Self::Identity, Self::Relu, Self::HardTanh];

    /// The code hashed into the model's identity. Never renumbered.
    #[must_use]
    pub const fn code(self) -> u8 {
        match self {
            Self::Identity => 0,
            Self::Relu => 1,
            Self::HardTanh => 2,
        }
    }

    /// The name in a model file (`identity`, `relu`, `hardtanh`).
    #[must_use]
    pub const fn name(self) -> &'static str {
        match self {
            Self::Identity => "identity",
            Self::Relu => "relu",
            Self::HardTanh => "hardtanh",
        }
    }

    /// The activation of a model file's name, `None` if unknown.
    #[must_use]
    pub fn from_name(name: &str) -> Option<Self> {
        Self::ALL.into_iter().find(|a| a.name() == name)
    }

    /// The function at one value.
    #[must_use]
    // `f32::clamp` carries an assertion on its bounds; two compares do not.
    #[allow(clippy::manual_clamp)]
    pub fn apply(self, v: f32) -> f32 {
        match self {
            Self::Identity => v,
            Self::Relu => {
                if v < 0.0 {
                    0.0
                } else {
                    v
                }
            }
            Self::HardTanh => {
                if v < -1.0 {
                    -1.0
                } else if v > 1.0 {
                    1.0
                } else {
                    v
                }
            }
        }
    }

    /// The function over a layer's outputs, in place.
    pub fn apply_all(self, y: &mut [f32]) {
        for v in y.iter_mut() {
            *v = self.apply(*v);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn relu_cuts_below_zero_and_keeps_the_rest() {
        assert_eq!(Activation::Relu.apply(-2.0), 0.0);
        assert_eq!(Activation::Relu.apply(3.5), 3.5);
    }

    #[test]
    fn hardtanh_clamps_to_one() {
        assert_eq!(Activation::HardTanh.apply(-7.0), -1.0);
        assert_eq!(Activation::HardTanh.apply(7.0), 1.0);
        assert_eq!(Activation::HardTanh.apply(0.25), 0.25);
    }

    #[test]
    fn nan_is_not_hidden_as_a_number() {
        for a in Activation::ALL {
            assert!(a.apply(f32::NAN).is_nan(), "{a:?}");
        }
    }

    #[test]
    fn names_and_codes_round_trip() {
        for a in Activation::ALL {
            assert_eq!(Activation::from_name(a.name()), Some(a));
        }
        assert_eq!(Activation::from_name("sigmoid"), None);
    }
}
