// SPDX-License-Identifier: BSD-3-Clause
//! Draws flight data into a [`Screen`] with the layout of the settings.
//!
//! The screen is drawn from blank every time; the chip driver compares it
//! with what the chip shows and writes only the difference, so an element
//! that got shorter needs no padding. Order: horizon, crosshair, then the
//! text elements (text wins where they overlap).

use core_types::FlightMode;

use crate::screen::{BLANK, Font, Line, SYM_AH_BAR9_0, SYM_CROSSHAIR, Screen};
use crate::settings::{self, Element, Table};

/// RC link as the OSD shows it.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Link {
    /// No receiver port and no ground-station sticks.
    None,
    /// A receiver is configured but no frame came recently.
    Lost,
    /// Frames arrive; link quality in percent when the receiver gives it.
    Up(Option<u8>),
}

/// GNSS fix as the OSD shows it.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Fix {
    /// No solution.
    None,
    /// 2D.
    D2,
    /// 3D or better.
    D3,
}

/// The GNSS line.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct Gnss {
    /// Satellites used.
    pub satellites: u8,
    /// Fix.
    pub fix: Fix,
}

/// Attitude, radians (aerospace Euler angles: roll right wing down
/// positive, pitch nose up positive, yaw clockwise from north).
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct Attitude {
    /// Roll.
    pub roll_rad: f32,
    /// Pitch.
    pub pitch_rad: f32,
    /// Yaw.
    pub yaw_rad: f32,
}

/// What the OSD draws, taken from published topics by the firmware.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct Snapshot<'a> {
    /// Armed.
    pub armed: bool,
    /// Flight mode in effect.
    pub mode: FlightMode,
    /// Pack voltage; `None` without a battery reading.
    pub battery_v: Option<f32>,
    /// Cells in series; 0 not known.
    pub cells: u8,
    /// The warning line's text, if any (shown up to its first `(`, `:` or
    /// `,`).
    pub warning: Option<&'a str>,
    /// Armed time so far, seconds.
    pub flight_s: u32,
    /// Height above the origin, m; `None` while the estimate has none.
    pub altitude_m: Option<f32>,
    /// Climb rate, m/s up; `None` with the height.
    pub climb_mps: Option<f32>,
    /// Throttle stick, percent; `None` without RC.
    pub throttle_pct: Option<u8>,
    /// RC link.
    pub link: Link,
    /// GNSS; `None` without a GNSS port (the element stays blank).
    pub gnss: Option<Gnss>,
    /// Attitude; `None` before the estimator has one.
    pub attitude: Option<Attitude>,
}

/// The name element's text.
pub const CRAFT_NAME: &[u8] = b"OXIPILOT";
/// Widest warning text.
pub const WARNING_WIDTH: usize = 28;

/// Draws `s` into `screen` with the layout of `t`.
pub fn render(t: &Table, s: &Snapshot<'_>, screen: &mut Screen) {
    screen.clear();
    let font = settings::font(t);
    let last_row = i32::try_from(screen.rows()).unwrap_or(1) - 1;
    let at = |e: Element| {
        settings::position(t, e).map(|(c, r)| (i32::from(c), i32::from(r).min(last_row)))
    };
    if let (Some((c, r)), Some(a)) = (at(Element::Horizon), s.attitude) {
        horizon(screen, c, r, a, font);
    }
    if let Some((c, r)) = at(Element::Crosshair) {
        let glyphs = match font {
            Font::Betaflight => SYM_CROSSHAIR,
            Font::Ascii => [b'-', b'+', b'-'],
        };
        for (k, g) in (-1..=1).zip(glyphs) {
            screen.put(c + k, r, g);
        }
    }
    for e in settings::ELEMENTS {
        if matches!(e, Element::Horizon | Element::Crosshair) {
            continue;
        }
        let Some((c, r)) = at(e) else { continue };
        let mut l = Line::new();
        text(e, s, &mut l);
        screen.text(c, r, l.as_bytes());
    }
}

/// One text element.
fn text(e: Element, s: &Snapshot<'_>, l: &mut Line) {
    match e {
        Element::Name => {
            l.push(CRAFT_NAME);
        }
        Element::BatteryV => {
            match s.battery_v {
                Some(v) if l.fixed(v, 1) => {}
                _ => {
                    l.push(b"--.-");
                }
            }
            l.push(b"V");
        }
        Element::CellV => {
            match s.battery_v {
                Some(v) if s.cells > 0 && l.fixed(v / f32::from(s.cells), 2) => {}
                _ => {
                    l.push(b"-.--");
                }
            }
            l.push(b"V");
        }
        Element::Mode => {
            if s.armed {
                l.push(mode_name(s.mode));
            }
        }
        Element::Armed => {
            l.push(if s.armed { b"ARMED" } else { b"DISARMED" });
        }
        Element::Warnings => {
            if let Some(w) = s.warning {
                let cut = w
                    .bytes()
                    .position(|b| matches!(b, b'(' | b':' | b','))
                    .unwrap_or(w.len());
                let w = w.as_bytes()[..cut].trim_ascii_end();
                l.push(&w[..w.len().min(WARNING_WIDTH)]);
            }
        }
        Element::FlightTime => {
            let m = (s.flight_s / 60).min(99);
            let sec = if s.flight_s / 60 > 99 {
                59
            } else {
                s.flight_s % 60
            };
            l.uint(m, 2).push(b":").uint(sec, 2);
        }
        Element::Altitude => {
            l.push(b"A ");
            match s.altitude_m {
                Some(a) if a.abs() < 99.95 && l.fixed(a, 1) => {}
                Some(a) if l.fixed(a.clamp(-9999.0, 99999.0), 0) => {}
                _ => {
                    l.push(b"---");
                }
            }
            l.push(b"M");
        }
        Element::VerticalSpeed => {
            l.push(b"VS ");
            match s.climb_mps {
                Some(v) if l.fixed(v.clamp(-99.0, 99.0), 1) => {}
                _ => {
                    l.push(b"--");
                }
            }
        }
        Element::Throttle => {
            l.push(b"THR ");
            match s.throttle_pct {
                Some(p) => {
                    l.uint_width(u32::from(p.min(100)), 3);
                }
                None => {
                    l.push(b"---");
                }
            }
        }
        Element::RcLink => match s.link {
            Link::None => {
                l.push(b"NO RC");
            }
            Link::Lost => {
                l.push(b"RC LOST");
            }
            Link::Up(Some(lq)) => {
                l.push(b"RC ").uint_width(u32::from(lq.min(100)), 3);
            }
            Link::Up(None) => {
                l.push(b"RC OK");
            }
        },
        Element::Gnss => {
            if let Some(g) = s.gnss {
                l.push(b"SAT")
                    .uint_width(u32::from(g.satellites.min(99)), 3);
                l.push(match g.fix {
                    Fix::None => b" NO",
                    Fix::D2 => b" 2D",
                    Fix::D3 => b" 3D",
                });
            }
        }
        Element::Heading => {
            l.push(b"HDG ");
            match s.attitude {
                Some(a) if a.yaw_rad.is_finite() => {
                    // Euler yaw is within -180..180 degrees: no `%` (it
                    // would link a float remainder for one element).
                    let mut d = a.yaw_rad.to_degrees().clamp(-360.0, 360.0);
                    if d < 0.0 {
                        d += 360.0;
                    }
                    #[allow(
                        clippy::cast_possible_truncation,
                        clippy::cast_sign_loss,
                        reason = "0..360"
                    )]
                    let d = ((d + 0.5) as u32) % 360;
                    l.uint(d, 3);
                }
                _ => {
                    l.push(b"---");
                }
            }
        }
        Element::Horizon | Element::Crosshair => {}
    }
}

/// The mode as the OSD names it (at most six characters).
#[must_use]
pub const fn mode_name(m: FlightMode) -> &'static [u8] {
    match m {
        FlightMode::Disarmed => b"",
        FlightMode::Manual => b"MANUAL",
        FlightMode::Stabilize => b"STAB",
        FlightMode::AltHold => b"ALTHLD",
        FlightMode::PositionHold => b"POSHLD",
        FlightMode::Mission => b"MISSN",
        FlightMode::ReturnToLaunch => b"RTL",
        FlightMode::Land => b"LAND",
        FlightMode::SafetyOverride => b"FAILSF",
        FlightMode::Hold => b"HOLD",
        FlightMode::Takeoff => b"TAKEOF",
    }
}

/// Horizon scale: sub-rows (nine per character row) per degree of pitch.
pub const PITCH_SUB_PER_DEG: f32 = 1.25;
/// Pitch beyond this is drawn at it, degrees.
pub const MAX_PITCH_DEG: f32 = 20.0;
/// Roll beyond this is drawn at it, degrees.
pub const MAX_ROLL_DEG: f32 = 40.0;
/// Sub-rows per column per degree of roll (a cell is 12 by 18 pixels).
pub const ROLL_SUB_PER_COL_DEG: f32 = 0.156;

/// The horizon: one mark in each of the nine columns around `(c, r)`,
/// within four rows above and below. Nose up moves it down, roll right
/// lifts its right end (what the camera sees). With the Betaflight font
/// each mark is one of nine bar heights; with ASCII a `-` in the nearest
/// row.
fn horizon(screen: &mut Screen, c: i32, r: i32, a: Attitude, font: Font) {
    if !(a.roll_rad.is_finite() && a.pitch_rad.is_finite()) {
        return;
    }
    let pitch = a
        .pitch_rad
        .to_degrees()
        .clamp(-MAX_PITCH_DEG, MAX_PITCH_DEG);
    let roll = a.roll_rad.to_degrees().clamp(-MAX_ROLL_DEG, MAX_ROLL_DEG);
    for x in -4i32..=4 {
        #[allow(clippy::cast_precision_loss, reason = "-4..=4")]
        let xf = x as f32;
        let y = 40.0 + pitch * PITCH_SUB_PER_DEG - roll * xf * ROLL_SUB_PER_COL_DEG;
        if y < -0.5 {
            continue;
        }
        // Rounded by hand: `libm` here would be a second user of helpers
        // the control step inlines today (ADR-0026).
        #[allow(
            clippy::cast_possible_truncation,
            reason = "bounded by the clamps above"
        )]
        let yi = (y + 0.5) as i32;
        if !(0..=80).contains(&yi) {
            continue;
        }
        let (row, sub) = (yi / 9 - 4, yi % 9);
        let g = match font {
            Font::Betaflight => SYM_AH_BAR9_0 + u8::try_from(sub).unwrap_or(4),
            Font::Ascii => b'-',
        };
        screen.put(c + x, r + row, g);
    }
}

/// Whether a cell is blank (tests and the firmware's status count).
#[must_use]
pub const fn is_blank(code: u8) -> bool {
    code == BLANK
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::screen::COLUMNS;
    use crate::settings::{defaults, pack, set};
    use core_types::{ParamId, ParamValue};

    fn snap() -> Snapshot<'static> {
        Snapshot {
            armed: false,
            mode: FlightMode::Disarmed,
            battery_v: Some(16.44),
            cells: 4,
            warning: Some("throttle not low"),
            flight_s: 0,
            altitude_m: Some(1.25),
            climb_mps: Some(-0.4),
            throttle_pct: Some(0),
            link: Link::Up(Some(100)),
            gnss: Some(Gnss {
                satellites: 12,
                fix: Fix::D3,
            }),
            attitude: Some(Attitude {
                roll_rad: 0.0,
                pitch_rad: 0.0,
                yaw_rad: 0.0,
            }),
        }
    }

    fn row(s: &Screen, r: usize) -> String {
        String::from_utf8_lossy(&s.cells[r * COLUMNS..(r + 1) * COLUMNS]).into_owned()
    }

    #[test]
    fn the_default_layout_on_pal() {
        let mut s = Screen::new(16);
        render(&defaults(), &snap(), &mut s);
        assert_eq!(row(&s, 1), " 16.4V     OXIPILOT     00:00 ");
        assert_eq!(row(&s, 2), " 4.11V                RC 100  ");
        assert_eq!(row(&s, 3), " SAT 12 3D            HDG 000 ");
        assert_eq!(row(&s, 6), "          ----+----           ");
        assert_eq!(row(&s, 9), " THR   0                      ");
        assert_eq!(row(&s, 10), "                      A 1.3M  ");
        assert_eq!(row(&s, 11), " DISARMED             VS -0.4 ");
        assert_eq!(row(&s, 12), " THROTTLE NOT LOW             ");
    }

    #[test]
    fn armed_shows_the_mode_and_the_time() {
        let mut s = Screen::new(13);
        let mut d = snap();
        d.armed = true;
        d.mode = FlightMode::AltHold;
        d.flight_s = 125;
        d.warning = None;
        render(&defaults(), &d, &mut s);
        assert!(row(&s, 10).starts_with(" ALTHLD"));
        assert!(row(&s, 11).starts_with(" ARMED "));
        assert!(row(&s, 1).ends_with("02:05 "));
        assert_eq!(row(&s, 12).trim(), "");
    }

    #[test]
    fn missing_data_is_dashes_not_zeros() {
        let mut s = Screen::new(16);
        let mut d = snap();
        d.battery_v = None;
        d.altitude_m = None;
        d.climb_mps = None;
        d.throttle_pct = None;
        d.link = Link::Lost;
        d.gnss = None;
        d.attitude = None;
        render(&defaults(), &d, &mut s);
        assert!(row(&s, 1).starts_with(" --.-V"));
        assert!(row(&s, 2).starts_with(" -.--V"));
        assert!(row(&s, 2).contains("RC LOST"));
        assert_eq!(row(&s, 3).trim(), "HDG ---");
        assert!(row(&s, 9).starts_with(" THR ---"));
        assert!(row(&s, 10).contains("A ---M"));
        // No horizon without an attitude; the crosshair stays.
        assert_eq!(row(&s, 6).trim(), "-+-");
    }

    #[test]
    fn nose_up_moves_the_horizon_down_and_right_roll_lifts_its_right_end() {
        let mut s = Screen::new(16);
        let mut d = snap();
        let mut t = defaults();
        set(
            &mut t,
            &ParamId::from_name("OSD_CROSS_POS"),
            ParamValue::I32(pack(false, 14, 6)),
        )
        .unwrap();
        d.attitude = Some(Attitude {
            roll_rad: 0.0,
            pitch_rad: 10f32.to_radians(),
            yaw_rad: 0.0,
        });
        render(&t, &d, &mut s);
        // 10 degrees: 12.5 sub-rows, about one row down.
        assert_eq!(row(&s, 7).trim(), "---------");
        d.attitude = Some(Attitude {
            roll_rad: 30f32.to_radians(),
            pitch_rad: 0.0,
            yaw_rad: 0.0,
        });
        render(&t, &d, &mut s);
        let col_of = |c: usize| (0..16).find(|&r| s.at(c, r) == Some(b'-'));
        assert!(col_of(18) < col_of(10), "{:?} {:?}", col_of(18), col_of(10));
    }

    #[test]
    fn the_betaflight_font_uses_its_bar_and_crosshair_symbols() {
        let mut t = defaults();
        set(&mut t, &ParamId::from_name("OSD_FONT"), ParamValue::I32(1)).unwrap();
        let mut s = Screen::new(16);
        render(&t, &snap(), &mut s);
        assert_eq!(s.at(13, 6), Some(0x72));
        assert_eq!(s.at(14, 6), Some(0x73));
        assert_eq!(s.at(15, 6), Some(0x74));
        // Level: the middle bar height of the centre row.
        assert_eq!(s.at(10, 6), Some(SYM_AH_BAR9_0 + 4));
    }

    #[test]
    fn a_hidden_element_is_not_drawn_and_low_rows_clamp_on_ntsc() {
        let mut t = defaults();
        set(
            &mut t,
            &ParamId::from_name("OSD_NAME_POS"),
            ParamValue::I32(pack(false, 11, 1)),
        )
        .unwrap();
        set(
            &mut t,
            &ParamId::from_name("OSD_ARM_POS"),
            ParamValue::I32(pack(true, 1, 15)),
        )
        .unwrap();
        let mut s = Screen::new(13);
        let mut d = snap();
        d.warning = None;
        render(&t, &d, &mut s);
        assert!(!row(&s, 1).contains("OXIPILOT"));
        assert!(row(&s, 12).contains("DISARMED"));
    }

    #[test]
    fn warning_text_stops_at_its_explanation() {
        let mut s = Screen::new(16);
        let mut d = snap();
        d.warning = Some("in the air (force: param2 21196)");
        render(&defaults(), &d, &mut s);
        assert_eq!(row(&s, 12).trim(), "IN THE AIR");
        d.warning = Some("params reset to defaults: check, Save");
        render(&defaults(), &d, &mut s);
        assert_eq!(row(&s, 12).trim(), "PARAMS RESET TO DEFAULTS");
    }

    #[test]
    fn long_flights_and_odd_values_stay_in_their_field() {
        let mut s = Screen::new(16);
        let mut d = snap();
        d.flight_s = 200 * 60;
        d.altitude_m = Some(1234.0);
        d.climb_mps = Some(f32::NAN);
        d.battery_v = Some(f32::INFINITY);
        render(&defaults(), &d, &mut s);
        assert!(row(&s, 1).ends_with("99:59 "));
        assert!(row(&s, 10).contains("A 1234M"));
        assert!(row(&s, 11).contains("VS --"));
        assert!(row(&s, 1).starts_with(" --.-V"));
    }
}
