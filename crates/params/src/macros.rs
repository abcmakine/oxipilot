// SPDX-License-Identifier: BSD-3-Clause
//! `group!` and `table!` (ADR-0043, mechanism A: declarative macros).

/// Declares a parameter group: a struct of typed values and its
/// [`Group`](crate::Group) implementation.
///
/// ```
/// oxi_params::group! {
///     /// Rate controller.
///     pub struct RateParams in "Rate controller" {
///         /// Roll and pitch rate P.
///         pub rp_p: f32 = 0.15 as "RATE_RP_P", range 0.01..=0.5;
///         /// Arming switch channel, 0 for none.
///         pub arm_ch: i32 = 0 as "RC_ARM_CH", range 0..=16, flags [DISARMED_ONLY];
///         /// Fence on.
///         pub fence: bool = true as "GF_ENABLE";
///         /// Return altitude.
///         pub ret_alt: f32 = 30.0 as "RTL_ALT", range 2.0..=120.0, unit "m",
///             flags [DISARMED_ONLY, MULTIROTOR];
///     }
/// }
/// oxi_params::group! {
///     /// A group only multirotors read: every field is tagged.
///     pub struct HoverParams in "Hover", class MULTIROTOR {
///         /// Hover thrust.
///         pub thr: f32 = 0.5 as "THR_HOVER", range 0.1..=0.9;
///     }
/// }
/// use oxi_params::Group;
/// let mut g = RateParams::DEFAULT;
/// assert_eq!(g.rp_p, 0.15);
/// assert!(g.put(0, oxi_params::ParamValue::F32(0.2)));
/// assert_eq!(g.rp_p, 0.2);
/// assert_eq!(RateParams::DEFS[3].param.unit, "m");
/// assert_eq!(HoverParams::DEFS[0].flags.class_name(), "multirotor");
/// assert_eq!(RateParams::DEFS[0].flags.class_name(), "common");
/// ```
///
/// The header is `struct NAME in "GROUP NAME" [, class CLASS]`: `CLASS`
/// names one vehicle class [`Flags`](crate::Flags) constant
/// (`MULTIROTOR`, `PLANE`, ...) that tags every field of the group
/// (DL71, ADR-0052); without it the group is common to every class. A
/// field of a common group may still carry a class in its own flags.
///
/// One line per field, in this order (the parts in brackets are optional):
///
/// `NAME: TYPE = DEFAULT as "MAVLINK_NAME" [, range MIN..=MAX] [, unit "UNIT"]
/// [, flags [FLAG, ...]] [, convert CONVERT];`
///
/// - `TYPE` is `f32`, `i32` or `bool`; `DEFAULT`, `MIN` and `MAX` are
///   literals of that type. A number needs a range, a `bool` has none.
/// - `FLAG` names a [`Flags`](crate::Flags) constant (`DISARMED_ONLY`,
///   `READ_ONLY`, `REBOOT_REQUIRED`, a vehicle class).
/// - `CONVERT` is a [`Convert`](crate::Convert), how a value saved in an
///   older storage format reads ([`Convert::Same`](crate::Convert::Same)
///   when left out).
/// - The field's `///` comment is the description; it is kept only with
///   the crate's `meta` feature.
///
/// The build fails on a name longer than 16 characters:
///
/// ```compile_fail,E0080
/// oxi_params::group! {
///     pub struct G in "G" {
///         pub a: f32 = 1.0 as "SEVENTEEN_CHARSXX", range 0.0..=2.0;
///     }
/// }
/// ```
///
/// on a default outside its range:
///
/// ```compile_fail,E0080
/// oxi_params::group! {
///     pub struct G in "G" {
///         pub a: i32 = 5 as "A_COUNT", range 0..=4;
///     }
/// }
/// ```
///
/// and on two fields with one name:
///
/// ```compile_fail,E0080
/// oxi_params::group! {
///     pub struct G in "G" {
///         pub a: f32 = 1.0 as "A_GAIN", range 0.0..=2.0;
///         pub b: f32 = 1.0 as "A_GAIN", range 0.0..=2.0;
///     }
/// }
/// ```
#[macro_export]
macro_rules! group {
    (
        $(#[$sattr:meta])*
        $svis:vis struct $name:ident in $gname:literal $(, class $class:ident)? {
            $(
                $(#[doc = $doc:literal])*
                $fvis:vis $field:ident : $ty:ident = $default:literal as $pname:literal
                $(, range $min:literal ..= $max:literal)?
                $(, unit $unit:literal)?
                $(, flags [$($flag:ident),* $(,)?])?
                $(, convert $convert:expr)?
                ;
            )*
        }
    ) => {
        $(#[$sattr])*
        #[derive(Clone, Copy, PartialEq, Debug)]
        $svis struct $name {
            $(
                $(#[doc = $doc])*
                $fvis $field: $ty,
            )*
        }

        impl $crate::Group for $name {
            const NAME: &'static str = $gname;
            const CLASS: $crate::Flags = $crate::Flags::NONE $(.with($crate::Flags::$class))?;
            const DEFS: &'static [$crate::Def] = &[
                $(
                    $crate::__def(
                        $gname,
                        $pname,
                        $crate::__value!($ty, $default),
                        $crate::__range!($ty $(, $min, $max)?),
                        $crate::__or!($($unit)? ; ""),
                        <$name as $crate::Group>::CLASS $($(.with($crate::Flags::$flag))*)?,
                        $crate::__doc!($($doc),*),
                        $crate::__or!($($convert)? ; $crate::Convert::Same),
                    ),
                )*
            ];
            const DEFAULT: Self = Self {
                $($field: $default,)*
            };

            fn get(&self, i: usize) -> ::core::option::Option<$crate::ParamValue> {
                #[allow(non_camel_case_types, dead_code)]
                enum Field { $($field,)* }
                $(
                    if i == Field::$field as usize {
                        return ::core::option::Option::Some(
                            $crate::Field::into_value(self.$field),
                        );
                    }
                )*
                ::core::option::Option::None
            }

            fn put(&mut self, i: usize, v: $crate::ParamValue) -> bool {
                #[allow(non_camel_case_types, dead_code)]
                enum Field { $($field,)* }
                $(
                    if i == Field::$field as usize {
                        return match <$ty as $crate::Field>::from_value(v) {
                            ::core::option::Option::Some(x) => {
                                self.$field = x;
                                true
                            }
                            ::core::option::Option::None => false,
                        };
                    }
                )*
                false
            }
        }

        impl ::core::default::Default for $name {
            fn default() -> Self {
                <Self as $crate::Group>::DEFAULT
            }
        }

        const _: () = $crate::__check_group(<$name as $crate::Group>::DEFS);
        const _: () = ::core::assert!(
            $crate::Flags::CLASSES.contains(<$name as $crate::Group>::CLASS),
            "a group's class must be a vehicle class flag"
        );
    };
}

/// Composes a parameter table from groups: a struct of groups and its
/// [`Table`](crate::Table) implementation (flat index in declaration
/// order, name index sorted at compile time).
///
/// ```
/// oxi_params::group! {
///     pub struct Rate in "Rate" {
///         /// P gain.
///         pub p: f32 = 0.15 as "RATE_P", range 0.0..=1.0;
///     }
/// }
/// oxi_params::group! {
///     pub struct Fence in "Fence" {
///         /// On.
///         pub on: bool = true as "GF_ENABLE";
///     }
/// }
/// oxi_params::table! {
///     /// The table.
///     pub struct Params {
///         /// Rate controller.
///         pub rate: Rate,
///         /// Geofence; a group behind a `cfg` that is off does not exist.
///         #[cfg(all())]
///         pub fence: Fence,
///     }
/// }
/// use oxi_params::{ParamId, ParamValue, Table};
/// let mut p = Params::DEFAULT;
/// assert_eq!(Params::COUNT, 2);
/// assert_eq!(p.set(&ParamId::from_name("GF_ENABLE"), ParamValue::Bool(false), false), Ok(1));
/// assert!(!p.fence.on);
/// ```
///
/// Each line is a field: `[#[cfg(...)]] NAME: GROUP_TYPE`. Two parameters
/// with one name, in different groups, fail the build:
///
/// ```compile_fail,E0080
/// oxi_params::group! {
///     pub struct A in "A" { pub x: bool = true as "SAME_NAME"; }
/// }
/// oxi_params::group! {
///     pub struct B in "B" { pub y: bool = true as "SAME_NAME"; }
/// }
/// oxi_params::table! {
///     pub struct T { pub a: A, pub b: B }
/// }
/// ```
#[macro_export]
macro_rules! table {
    (
        $(#[$sattr:meta])*
        $svis:vis struct $name:ident {
            $(
                $(#[doc = $doc:literal])*
                $(#[cfg($cfg:meta)])*
                $fvis:vis $field:ident : $ty:ty
            ),* $(,)?
        }
    ) => {
        $(#[$sattr])*
        #[derive(Clone, Copy, PartialEq, Debug)]
        $svis struct $name {
            $(
                $(#[doc = $doc])*
                $(#[cfg($cfg)])*
                $fvis $field: $ty,
            )*
        }

        impl $name {
            const GROUPS: &'static [&'static [$crate::Def]] = &[
                $(
                    $(#[cfg($cfg)])*
                    <$ty as $crate::Group>::DEFS,
                )*
            ];
            /// Number of parameters.
            pub const COUNT: usize = $crate::__count($name::GROUPS);
            /// Every parameter at its default.
            pub const DEFAULT: Self = Self {
                $(
                    $(#[cfg($cfg)])*
                    $field: <$ty as $crate::Group>::DEFAULT,
                )*
            };
            const FLAT: [$crate::Def; $name::COUNT] =
                $crate::__flatten::<{ $name::COUNT }>($name::GROUPS);
            const SORTED: [u16; $name::COUNT] = $crate::__sort(&$name::FLAT);
        }

        impl ::core::default::Default for $name {
            fn default() -> Self {
                Self::DEFAULT
            }
        }

        impl $crate::Table for $name {
            const DEFS: &'static [$crate::Def] = &$name::FLAT;
            const INDEX: &'static [u16] = &$name::SORTED;

            fn get(&self, i: usize) -> ::core::option::Option<$crate::ParamValue> {
                let mut base = 0usize;
                $(
                    $(#[cfg($cfg)])*
                    {
                        let n = <$ty as $crate::Group>::DEFS.len();
                        if i < base + n {
                            return $crate::Group::get(&self.$field, i - base);
                        }
                        base += n;
                    }
                )*
                let _ = base;
                ::core::option::Option::None
            }

            fn put(&mut self, i: usize, v: $crate::ParamValue) -> bool {
                let mut base = 0usize;
                $(
                    $(#[cfg($cfg)])*
                    {
                        let n = <$ty as $crate::Group>::DEFS.len();
                        if i < base + n {
                            return $crate::Group::put(&mut self.$field, i - base, v);
                        }
                        base += n;
                    }
                )*
                let _ = base;
                false
            }
        }

        const _: [u16; $name::COUNT] = $name::SORTED;
    };
}

#[doc(hidden)]
#[macro_export]
macro_rules! __value {
    (f32, $d:literal) => {
        $crate::ParamValue::F32($d)
    };
    (i32, $d:literal) => {
        $crate::ParamValue::I32($d)
    };
    (bool, $d:literal) => {
        $crate::ParamValue::Bool($d)
    };
    ($t:ident, $d:literal) => {
        ::core::compile_error!(::core::concat!(
            "a parameter is f32, i32 or bool, not ",
            ::core::stringify!($t)
        ))
    };
}

#[doc(hidden)]
#[macro_export]
macro_rules! __range {
    (bool) => {
        [0.0, 1.0]
    };
    (f32, $a:literal, $b:literal) => {
        [$a, $b]
    };
    (i32, $a:literal, $b:literal) => {
        [$a as f32, $b as f32]
    };
    (bool, $a:literal, $b:literal) => {
        ::core::compile_error!("a bool parameter has no range")
    };
    ($t:ident) => {
        ::core::compile_error!("a numeric parameter needs a range")
    };
    ($t:ident, $a:literal, $b:literal) => {
        [0.0, 0.0]
    };
}

#[doc(hidden)]
#[macro_export]
macro_rules! __or {
    ( ; $d:expr) => {
        $d
    };
    ($x:expr ; $d:expr) => {
        $x
    };
}

/// The description: the field's `///` lines joined, only with `meta`.
#[cfg(feature = "meta")]
#[doc(hidden)]
#[macro_export]
macro_rules! __doc {
    ($($d:literal),*) => {
        ::core::concat!($($d,)* "")
    };
}

/// The description: the field's `///` lines joined, only with `meta`.
#[cfg(not(feature = "meta"))]
#[doc(hidden)]
#[macro_export]
macro_rules! __doc {
    ($($d:literal),*) => {
        ""
    };
}
