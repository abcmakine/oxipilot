// SPDX-License-Identifier: GPL-3.0-or-later
//! TBS SmartAudio (analog video transmitter control), versions 1, 2, 2.1.
//!
//! Written from the public SmartAudio description; Betaflight's driver was
//! read for the line settings and frame details (see the reading log in
//! `docs/temiz-oda-politikasi.md`), no code copied.
//!
//! Line: one wire, half duplex, 4800 baud, 8 data bits, 2 stop bits.
//! Request: `AA 55 (cmd << 1 | 1) len payload crc`, CRC-8 (poly 0xD5)
//! over everything from `AA`. Reply: `AA 55 cmd len payload crc`, CRC over
//! `cmd len payload`. On the shared wire our own request comes back too;
//! its odd command byte tells it apart.

use crate::rc::crsf::crc8;

const GET_SETTINGS: u8 = 0x01;
const SET_POWER: u8 = 0x02;
const SET_CHANNEL: u8 = 0x03;
const SET_FREQUENCY: u8 = 0x04;
/// Channels per band, and bands of the standard 5.8 GHz table (A, B, E,
/// F, R).
pub const CHANNELS_PER_BAND: u8 = 8;
/// Bands of the standard table.
pub const BANDS: u8 = 5;
/// Version byte of a v2 / v2.1 settings reply.
const SETTINGS_V2: u8 = 0x09;
const SETTINGS_V21: u8 = 0x11;
/// Longest reply payload accepted.
const MAX_PAYLOAD: usize = 24;

fn request<const N: usize>(cmd: u8, payload: &[u8]) -> [u8; N] {
    // Leading 0x00: a wake-up byte many transmitters need on an idle-low
    // line; not part of the frame.
    let mut f = [0u8; N];
    f[1] = 0xAA;
    f[2] = 0x55;
    f[3] = (cmd << 1) | 1;
    f[4] = u8::try_from(payload.len()).unwrap_or(0);
    f[5..5 + payload.len()].copy_from_slice(payload);
    f[N - 1] = crc8(&f[1..N - 1]);
    f
}

/// "Report your settings".
#[must_use]
pub fn get_settings() -> [u8; 6] {
    request(GET_SETTINGS, &[])
}

/// Set the output power in dBm (SmartAudio 2.1). `0` dBm is pit mode on
/// 2.1 transmitters.
#[must_use]
pub fn set_power_dbm(dbm: u8) -> [u8; 7] {
    request(SET_POWER, &[dbm | 0x80])
}

/// Select a channel of the standard 5.8 GHz table by index
/// (`band * 8 + channel`, both 0-based; bands A, B, E, F, R). The reply's
/// command byte is odd like our own echo, so it is not parsed: the next
/// settings query shows the channel in effect.
#[must_use]
pub fn set_channel(index: u8) -> [u8; 7] {
    request(SET_CHANNEL, &[index])
}

/// The table index of `band` (1 = A .. 5 = R) and `channel` (1..=8), as
/// the parameters give them; `None` outside the table.
#[must_use]
pub fn channel_index(band: i32, channel: i32) -> Option<u8> {
    let b = u8::try_from(band - 1).ok().filter(|b| *b < BANDS)?;
    let c = u8::try_from(channel - 1)
        .ok()
        .filter(|c| *c < CHANNELS_PER_BAND)?;
    Some(b * CHANNELS_PER_BAND + c)
}

/// Set the frequency directly, MHz (any band table; some transmitters
/// need user frequencies unlocked first).
#[must_use]
pub fn set_frequency(mhz: u16) -> [u8; 8] {
    request(SET_FREQUENCY, &mhz.to_be_bytes())
}

/// Set the power by its wire value from [`Settings::levels`]: a table
/// value on version 1, an index on version 2, dBm with bit 7 on 2.1.
#[must_use]
pub fn set_power_raw(raw: u16) -> [u8; 7] {
    request(SET_POWER, &[u8::try_from(raw & 0xFF).unwrap_or(0)])
}

/// A transmitter's settings.
#[derive(Clone, Copy, PartialEq, Eq, Debug, Default)]
pub struct Settings {
    /// SmartAudio version: 1, 2 or 3 (= 2.1).
    pub version: u8,
    /// Channel index (band * 8 + channel).
    pub channel: u8,
    /// Power as the transmitter reports it (index, or dBm on 2.1).
    pub power: u8,
    /// Mode flags (pit mode, ...).
    pub mode: u8,
    /// Frequency, MHz.
    pub freq_mhz: u16,
    /// Current power, dBm (2.1 only).
    pub dbm: Option<u8>,
    /// Supported power levels, dBm (2.1 only), first `n_levels` valid.
    pub levels: [u8; 8],
    /// Number of valid `levels`.
    pub n_levels: u8,
}

impl Settings {
    /// The power levels of this transmitter. 2.1 lists its own (dBm);
    /// versions 1 and 2 have the four classic levels, selected by a table
    /// value (v1) or an index (v2).
    #[must_use]
    pub fn power_levels(&self) -> super::Levels {
        const CLASSIC_MW: [u16; 4] = [25, 200, 500, 800];
        const V1_RAW: [u16; 4] = [7, 16, 25, 40];
        let mut pairs = [(0u16, 0u16); 8];
        let n = match self.version {
            3 => {
                let n = usize::from(self.n_levels).min(8);
                for (slot, dbm) in pairs.iter_mut().zip(&self.levels[..n]) {
                    *slot = (dbm_to_mw(*dbm), u16::from(*dbm | 0x80));
                }
                n
            }
            v => {
                for (i, slot) in pairs.iter_mut().take(4).enumerate() {
                    *slot = (
                        CLASSIC_MW[i],
                        if v == 1 {
                            V1_RAW[i]
                        } else {
                            u16::try_from(i).unwrap_or(0)
                        },
                    );
                }
                4
            }
        };
        // 2.1 lists 0 dBm (pit mode) as a level: it is not a power.
        let mut l = super::Levels::default();
        for (mw, raw) in pairs[..n].iter().filter(|(_, raw)| *raw != 0x80) {
            let i = usize::from(l.n);
            l.mw[i] = *mw;
            l.raw[i] = *raw;
            l.n += 1;
        }
        l
    }

    /// The level (index into [`Self::power_levels`]) in effect, when it is
    /// one of them.
    #[must_use]
    pub fn level_now(&self) -> Option<usize> {
        let l = self.power_levels();
        let now = match (self.version, self.dbm) {
            (3, Some(d)) => u16::from(d | 0x80),
            (3, None) => return None,
            _ => u16::from(self.power),
        };
        l.raw[..usize::from(l.n)].iter().position(|r| *r == now)
    }

    /// Pit mode (2.1 reports it as 0 dBm; older versions as a mode flag).
    #[must_use]
    pub fn pit(&self) -> bool {
        self.dbm == Some(0) || self.mode & 0x02 != 0
    }

    /// The highest supported level (dBm) whose power is at most `mw`, or the
    /// lowest level when even that is above `mw` (2.1).
    #[must_use]
    pub fn level_for_mw(&self, mw: u16) -> Option<u8> {
        let levels = &self.levels[..usize::from(self.n_levels).min(8)];
        levels
            .iter()
            .copied()
            .filter(|&d| d > 0 && dbm_to_mw(d) <= mw)
            .max()
            .or_else(|| self.lowest_dbm())
    }

    /// Lowest supported power above pit mode, dBm (2.1).
    #[must_use]
    pub fn lowest_dbm(&self) -> Option<u8> {
        self.levels[..usize::from(self.n_levels).min(8)]
            .iter()
            .copied()
            .filter(|&d| d > 0)
            .min()
    }
}

/// dBm to mW, rounded (`10^(dBm/10)`), for 0..=30 dBm; above, 1000.
#[must_use]
pub fn dbm_to_mw(dbm: u8) -> u16 {
    const MW: [u16; 31] = [
        1, 1, 2, 2, 3, 3, 4, 5, 6, 8, 10, 13, 16, 20, 25, 32, 40, 50, 63, 79, 100, 126, 158, 200,
        251, 316, 398, 501, 631, 794, 1000,
    ];
    MW.get(usize::from(dbm)).copied().unwrap_or(1000)
}

/// What a reply said.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Reply {
    /// Answer to [`get_settings`].
    Settings(Settings),
    /// Answer to [`set_power_dbm`]: the power now set.
    Power(u8),
}

/// Byte-stream reply parser.
#[derive(Clone, Copy, Debug, Default)]
pub struct Parser {
    state: u8,
    cmd: u8,
    len: u8,
    buf: [u8; MAX_PAYLOAD],
    n: usize,
    /// Replies with a bad CRC.
    pub bad_crc: u32,
}

impl Parser {
    /// A parser waiting for a frame.
    #[must_use]
    pub const fn new() -> Self {
        Self {
            state: 0,
            cmd: 0,
            len: 0,
            buf: [0; MAX_PAYLOAD],
            n: 0,
            bad_crc: 0,
        }
    }

    /// Feeds one byte; returns a decoded reply when one is complete.
    pub fn push(&mut self, b: u8) -> Option<Reply> {
        match self.state {
            0 => self.state = u8::from(b == 0xAA),
            1 => self.state = if b == 0x55 { 2 } else { u8::from(b == 0xAA) },
            2 => {
                self.cmd = b;
                self.state = 3;
            }
            3 => {
                self.len = b;
                self.n = 0;
                self.state = if usize::from(b) > MAX_PAYLOAD {
                    0
                } else if b == 0 {
                    5
                } else {
                    4
                };
            }
            4 => {
                self.buf[self.n] = b;
                self.n += 1;
                if self.n == usize::from(self.len) {
                    self.state = 5;
                }
            }
            _ => {
                self.state = 0;
                return self.finish(b);
            }
        }
        None
    }

    fn finish(&mut self, crc: u8) -> Option<Reply> {
        let p = &self.buf[..self.n];
        // Our own request echoed on the wire (odd command byte, CRC over
        // the header too): ignore without counting it as an error.
        if self.cmd & 1 == 1 && self.cmd != SETTINGS_V2 && self.cmd != SETTINGS_V21 {
            return None;
        }
        let mut body = [0u8; MAX_PAYLOAD + 2];
        body[0] = self.cmd;
        body[1] = self.len;
        body[2..2 + p.len()].copy_from_slice(p);
        if crc8(&body[..2 + p.len()]) != crc {
            if self.cmd & 1 == 0 || p.len() >= 5 {
                self.bad_crc = self.bad_crc.saturating_add(1);
            }
            return None;
        }
        match self.cmd {
            GET_SETTINGS | SETTINGS_V2 | SETTINGS_V21 if p.len() >= 5 => {
                let mut s = Settings {
                    version: match self.cmd {
                        GET_SETTINGS => 1,
                        SETTINGS_V2 => 2,
                        _ => 3,
                    },
                    channel: p[0],
                    power: p[1],
                    mode: p[2],
                    freq_mhz: u16::from_be_bytes([p[3], p[4]]),
                    ..Settings::default()
                };
                if s.version == 3 && p.len() >= 7 {
                    s.dbm = Some(p[5]);
                    // The count byte is one less than the levels that
                    // follow: the list starts with 0 dBm (pit mode), which
                    // is not a power and is left out here.
                    let listed = (usize::from(p[6]) + 1).min(p.len() - 7);
                    let mut n = 0;
                    for &dbm in p[7..7 + listed].iter().filter(|&&d| d != 0) {
                        if n == s.levels.len() {
                            break;
                        }
                        s.levels[n] = dbm;
                        n += 1;
                    }
                    s.n_levels = u8::try_from(n).unwrap_or(0);
                }
                Some(Reply::Settings(s))
            }
            SET_POWER if !p.is_empty() => Some(Reply::Power(p[0])),
            _ => None,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn reply(cmd: u8, payload: &[u8]) -> Vec<u8> {
        let mut body = vec![cmd, u8::try_from(payload.len()).unwrap()];
        body.extend_from_slice(payload);
        let mut f = vec![0xAA, 0x55];
        f.extend_from_slice(&body);
        f.push(crc8(&body));
        f
    }

    fn feed(p: &mut Parser, bytes: &[u8]) -> Vec<Reply> {
        bytes.iter().filter_map(|&b| p.push(b)).collect()
    }

    #[test]
    fn requests_carry_the_header_crc_and_a_wake_up_byte() {
        let g = get_settings();
        assert_eq!(g[..5], [0x00, 0xAA, 0x55, 0x03, 0x00]);
        assert_eq!(g[5], crc8(&g[1..5]));
        let p = set_power_dbm(14);
        assert_eq!(p[..6], [0x00, 0xAA, 0x55, 0x05, 0x01, 14 | 0x80]);
    }

    #[test]
    fn a_v21_settings_reply_gives_power_levels() {
        // channel 0, power 29 dBm index, mode 0, 5865 MHz, current 29 dBm,
        // count 4 then 4 + 1 levels as a 2.1 transmitter sends them: 0 (pit
        // mode) 14 23 27 29 dBm (25/200/500/800 mW).
        let f = reply(
            SETTINGS_V21,
            &[0, 3, 0, 0x16, 0xE9, 29, 4, 0, 14, 23, 27, 29],
        );
        let r = feed(&mut Parser::new(), &f);
        let Some(Reply::Settings(s)) = r.first().copied() else {
            panic!("{r:?}");
        };
        assert_eq!(s.version, 3);
        assert_eq!(s.freq_mhz, 5865);
        assert_eq!(s.dbm, Some(29));
        assert_eq!(&s.levels[..usize::from(s.n_levels)], &[14, 23, 27, 29]);
        assert_eq!(s.lowest_dbm(), Some(14));
        assert_eq!(s.level_for_mw(800), Some(29), "the highest level is kept");
        assert_eq!(s.level_now(), Some(3));
    }

    #[test]
    fn band_and_channel_give_the_table_index_and_the_request_carries_it() {
        assert_eq!(channel_index(1, 1), Some(0)); // A1
        assert_eq!(channel_index(5, 8), Some(39)); // R8
        assert_eq!(channel_index(4, 4), Some(27)); // F4
        assert_eq!(channel_index(0, 1), None);
        assert_eq!(channel_index(6, 1), None);
        assert_eq!(channel_index(1, 9), None);
        let f = set_channel(27);
        assert_eq!(&f[1..6], &[0xAA, 0x55, 0x07, 0x01, 27]);
        assert_eq!(f[6], crc8(&f[1..6]));
    }

    #[test]
    fn every_version_has_levels_and_tells_which_one_is_in_effect() {
        // 2.1 with levels 0 (pit), 14, 20, 26 dBm, now at 20 dBm.
        let mut s = Settings {
            version: 3,
            dbm: Some(20),
            n_levels: 4,
            ..Settings::default()
        };
        s.levels[..4].copy_from_slice(&[0, 14, 20, 26]);
        let l = s.power_levels();
        assert_eq!(&l.mw[..usize::from(l.n)], &[25, 100, 398]);
        assert_eq!(l.raw[0], 14 | 0x80);
        assert_eq!(s.level_now(), Some(1));
        assert!(!s.pit());
        s.dbm = Some(0);
        assert!(s.pit());
        // Version 2: index. Version 1: table value.
        let v2 = Settings {
            version: 2,
            power: 2,
            ..Settings::default()
        };
        assert_eq!(v2.power_levels().mw[..4], [25, 200, 500, 800]);
        assert_eq!(v2.level_now(), Some(2));
        let v1 = Settings {
            version: 1,
            power: 16,
            ..Settings::default()
        };
        assert_eq!(v1.power_levels().raw[..4], [7, 16, 25, 40]);
        assert_eq!(v1.level_now(), Some(1));
        assert_eq!(set_power_raw(16)[5], 16);
        assert_eq!(&set_frequency(5800)[4..7], &[2, 0x16, 0xA8]);
    }

    #[test]
    fn a_power_in_mw_rounds_down_to_a_level_the_vtx_has() {
        let mut s = Settings {
            n_levels: 4,
            ..Settings::default()
        };
        s.levels[..4].copy_from_slice(&[14, 23, 27, 29]);
        assert_eq!(s.level_for_mw(25), Some(14));
        assert_eq!(s.level_for_mw(400), Some(23));
        assert_eq!(s.level_for_mw(800), Some(29));
        assert_eq!(s.level_for_mw(5), Some(14), "below every level: the lowest");
    }

    #[test]
    fn our_own_echo_is_ignored_and_the_reply_after_it_is_read() {
        let mut bytes = get_settings()[1..].to_vec();
        bytes.extend(reply(SET_POWER, &[14]));
        let mut p = Parser::new();
        assert_eq!(feed(&mut p, &bytes), vec![Reply::Power(14)]);
        assert_eq!(p.bad_crc, 0);
    }

    #[test]
    fn a_corrupted_reply_is_counted() {
        let mut f = reply(SET_POWER, &[14]);
        let last = f.len() - 1;
        f[last] ^= 0x55;
        let mut p = Parser::new();
        assert!(feed(&mut p, &f).is_empty());
        assert_eq!(p.bad_crc, 1);
    }
}
