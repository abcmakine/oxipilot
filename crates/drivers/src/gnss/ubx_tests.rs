// SPDX-License-Identifier: GPL-3.0-or-later
//! UBX parser and setup tests: constructed byte streams, and a simulated
//! receiver of each generation for the baud-rate search.

use super::*;

/// A 3D fix at 41.0082 N 28.9784 E (Istanbul), 120.5 m, moving north at
/// 1.5 m/s, 14 satellites, 2026-11-10 12:30:15.25 UTC.
fn nav_pvt() -> [u8; NAV_PVT_LEN] {
    let mut p = [0u8; NAV_PVT_LEN];
    p[4..6].copy_from_slice(&2026u16.to_le_bytes());
    p[6] = 11;
    p[7] = 10;
    p[8] = 12;
    p[9] = 30;
    p[10] = 15;
    p[11] = 0x07;
    p[16..20].copy_from_slice(&250_000_000i32.to_le_bytes());
    p[20] = 3;
    p[21] = 0x01;
    p[23] = 14;
    p[24..28].copy_from_slice(&289_784_000i32.to_le_bytes());
    p[28..32].copy_from_slice(&410_082_000i32.to_le_bytes());
    p[32..36].copy_from_slice(&120_500i32.to_le_bytes());
    p[36..40].copy_from_slice(&82_300i32.to_le_bytes());
    p[40..44].copy_from_slice(&1_200u32.to_le_bytes());
    p[44..48].copy_from_slice(&2_500u32.to_le_bytes());
    p[48..52].copy_from_slice(&1_500i32.to_le_bytes());
    p[56..60].copy_from_slice(&(-200i32).to_le_bytes());
    p[68..72].copy_from_slice(&300u32.to_le_bytes());
    p[76..78].copy_from_slice(&135u16.to_le_bytes());
    p
}

fn frame(class: u8, id: u8, payload: &[u8]) -> Vec<u8> {
    let mut out = vec![0u8; payload.len() + 8];
    let n = encode(class, id, payload, &mut out);
    assert_eq!(n, out.len());
    out
}

fn frame_of(payload: &[u8]) -> Vec<u8> {
    frame(CLASS_NAV, ID_NAV_PVT, payload)
}

fn feed(d: &mut Driver, bytes: &[u8]) -> Vec<GnssFix> {
    bytes
        .iter()
        .filter_map(|&b| d.push(b, Timestamp::from_micros(42)))
        .collect()
}

fn messages(d: &mut Driver, bytes: &[u8]) -> Vec<Message> {
    bytes
        .iter()
        .filter_map(|&b| d.push_message(b, Timestamp::from_micros(42)))
        .collect()
}

/// NMEA sentence with its checksum.
fn nmea(body: &str) -> Vec<u8> {
    let x = body.bytes().fold(0u8, |x, c| x ^ c);
    format!("${body}*{x:02X}\r\n").into_bytes()
}

/// Deterministic xorshift for the random-byte tests.
struct Rng(u64);
impl Rng {
    fn next(&mut self) -> u64 {
        self.0 ^= self.0 << 13;
        self.0 ^= self.0 >> 7;
        self.0 ^= self.0 << 17;
        self.0
    }
    fn byte(&mut self) -> u8 {
        self.next().to_le_bytes()[0]
    }
}

#[test]
fn nav_pvt_becomes_a_fix_in_si_units() {
    let mut d = Driver::new(SensorId(1));
    let fixes = feed(&mut d, &frame_of(&nav_pvt()));
    assert_eq!(fixes.len(), 1);
    let f = fixes[0];
    assert_eq!(f.fix_type, GnssFixType::Fix3d);
    assert_eq!(
        (f.lat_1e7, f.lon_1e7, f.alt_mm),
        (410_082_000, 289_784_000, 120_500)
    );
    assert!((f.vel_ned_mps - Vec3::new(1.5, 0.0, -0.2)).max_abs() < 1e-6);
    assert!((f.h_acc_m - 1.2).abs() < 1e-6 && (f.v_acc_m - 2.5).abs() < 1e-6);
    assert!((f.s_acc_mps - 0.3).abs() < 1e-6);
    assert_eq!(
        (f.satellites, f.id, f.t),
        (14, SensorId(1), Timestamp::from_micros(42))
    );
    // 2026-11-10T12:30:15.25Z
    assert_eq!(f.utc_us, 1_794_313_815_250_000);
    assert_eq!(
        d.extras(),
        PvtExtras {
            alt_msl_mm: 82_300,
            pdop_x100: 135,
            satellites: 14
        }
    );
}

#[test]
fn every_fix_type_maps_to_the_core_solution_type() {
    // (fixType, flags) -> solution. flags: bit 0 gnssFixOK, bit 1 diffSoln,
    // bits 6..7 carrier solution.
    let cases = [
        (0, 0x01, GnssFixType::NoFix),
        (1, 0x01, GnssFixType::NoFix), // dead reckoning only
        (2, 0x01, GnssFixType::Fix2d),
        (3, 0x01, GnssFixType::Fix3d),
        (4, 0x01, GnssFixType::Fix3d), // GNSS + dead reckoning
        (5, 0x01, GnssFixType::NoFix), // time only
        (3, 0x03, GnssFixType::Dgps),
        (3, 0x41, GnssFixType::RtkFloat),
        (3, 0x81, GnssFixType::RtkFixed),
        (3, 0x00, GnssFixType::NoFix), // gnssFixOK not set
        (2, 0x00, GnssFixType::NoFix),
    ];
    for (fix, flags, want) in cases {
        let mut p = nav_pvt();
        p[20] = fix;
        p[21] = flags;
        let f = feed(&mut Driver::new(SensorId(0)), &frame_of(&p))[0];
        assert_eq!(f.fix_type, want, "fixType {fix} flags {flags:#x}");
    }
}

#[test]
fn unresolved_time_gives_no_utc() {
    let mut p = nav_pvt();
    p[11] = 0x03;
    assert_eq!(
        feed(&mut Driver::new(SensorId(0)), &frame_of(&p))[0].utc_us,
        0
    );
}

#[test]
fn corrupted_frame_is_dropped_and_the_next_one_decoded() {
    let mut d = Driver::new(SensorId(0));
    let mut bad = frame_of(&nav_pvt());
    bad[30] ^= 0x01;
    let mut stream = vec![0x00, 0xB5, 0x13];
    stream.extend_from_slice(&bad);
    stream.extend_from_slice(&frame_of(&nav_pvt()));
    assert_eq!(feed(&mut d, &stream).len(), 1);
    assert_eq!(d.bad_checksums(), 1);
}

#[test]
fn a_frame_split_across_reads_is_decoded_once() {
    // The UART hands bytes over in DMA chunks of any size; the parser keeps
    // its state between them.
    let mut d = Driver::new(SensorId(0));
    let mut stream = frame_of(&nav_pvt());
    stream.extend(frame_of(&nav_pvt()));
    let mut fixes = 0;
    for chunk in stream.chunks(7) {
        fixes += feed(&mut d, chunk).len();
    }
    assert_eq!(fixes, 2);
    for split in 1..100 {
        let f = frame_of(&nav_pvt());
        let mut d = Driver::new(SensorId(0));
        let (a, b) = f.split_at(split);
        assert_eq!(
            feed(&mut d, a).len() + feed(&mut d, b).len(),
            1,
            "split {split}"
        );
    }
}

#[test]
fn interleaved_nmea_is_recognised_and_does_not_break_ubx() {
    let mut d = Driver::new(SensorId(0));
    let mut stream = nmea("GPGGA,123015.25,4100.492,N,02858.704,E,1,14,0.9,82.3,M,38.2,M,,");
    stream.extend(frame_of(&nav_pvt()));
    stream.extend(nmea(
        "GNRMC,123015.25,A,4100.492,N,02858.704,E,2.9,0.0,101126,,,A",
    ));
    // A sentence cut off by a UBX frame, then a corrupted one.
    stream.extend(b"$GPGSV,3,1,12,01,40");
    stream.extend(frame_of(&nav_pvt()));
    let mut bad = nmea("GPVTG,0.0,T,,M,2.9,N,5.4,K,A");
    let k = bad.len() - 3;
    bad[k] ^= 0x01;
    stream.extend(bad);
    let m = messages(&mut d, &stream);
    assert_eq!(m.iter().filter(|m| matches!(m, Message::Fix(_))).count(), 2);
    assert_eq!(m.iter().filter(|m| matches!(m, Message::Nmea)).count(), 2);
    assert_eq!(d.counters().bad_checksums, 0);
}

#[test]
fn other_messages_are_skipped_even_when_long() {
    let mut d = Driver::new(SensorId(0));
    let mut stream = frame(0x0A, 0x09, &[0x55; 300]);
    stream.extend_from_slice(&frame_of(&nav_pvt()));
    assert_eq!(feed(&mut d, &stream).len(), 1);
    assert_eq!(d.bad_checksums(), 0);
    assert_eq!(d.counters().frames, 2);
}

#[test]
fn an_oversize_length_is_garbage_and_the_next_frame_still_decodes() {
    // A header announcing 65535 bytes would otherwise swallow 6 s of
    // fixes at 10 Hz.
    let mut d = Driver::new(SensorId(0));
    let mut stream = vec![SYNC1, SYNC2, 0x01, 0x07, 0xFF, 0xFF];
    stream.extend(frame_of(&nav_pvt()));
    assert_eq!(feed(&mut d, &stream).len(), 1);
    assert_eq!(d.counters().oversize, 1);
    // A NAV-PVT with a wrong length is not a fix.
    let mut d = Driver::new(SensorId(0));
    assert!(feed(&mut d, &frame_of(&nav_pvt()[..91])).is_empty());
    assert_eq!(d.counters().frames, 1);
}

#[test]
fn ack_nak_and_version_are_decoded() {
    let mut d = Driver::new(SensorId(0));
    let mut stream = frame(CLASS_ACK, ID_ACK_ACK, &[CLASS_CFG, ID_CFG_VALSET]);
    stream.extend(frame(CLASS_ACK, ID_ACK_NAK, &[CLASS_CFG, ID_CFG_RATE]));
    for hw in [b"00080000", b"00190000", b"000A0000", b"00200000"] {
        let mut v = vec![0u8; 40];
        v[..12].copy_from_slice(b"ROM SPG 5.10");
        v[30..38].copy_from_slice(hw);
        stream.extend(frame(CLASS_MON, ID_MON_VER, &v));
    }
    assert_eq!(
        messages(&mut d, &stream),
        [
            Message::Ack {
                class: CLASS_CFG,
                id: ID_CFG_VALSET
            },
            Message::Nak {
                class: CLASS_CFG,
                id: ID_CFG_RATE
            },
            Message::Version(Generation::M8),
            Message::Version(Generation::Gen9),
            Message::Version(Generation::M10),
            Message::Version(Generation::Unknown),
        ]
    );
}

#[test]
fn random_bytes_never_panic_and_valid_frames_survive_them() {
    for seed in 1..=8u64 {
        let mut rng = Rng(seed.wrapping_mul(0x9E37_79B9_7F4A_7C15));
        let mut d = Driver::new(SensorId(0));
        for _ in 0..200_000 {
            let _ = d.push_message(rng.byte(), Timestamp::ZERO);
        }
        // Biased garbage: many sync bytes and dollars.
        for _ in 0..100_000 {
            let b = match rng.next() % 6 {
                0 => SYNC1,
                1 => SYNC2,
                2 => b'$',
                3 => b'*',
                _ => rng.byte(),
            };
            let _ = d.push_message(b, Timestamp::ZERO);
        }
        // Whatever state the garbage left, a run of good frames gets
        // through: at most MAX_LEN bytes can be swallowed.
        let mut good = Vec::new();
        for _ in 0..12 {
            good.extend(frame_of(&nav_pvt()));
        }
        assert!(!feed(&mut d, &good).is_empty(), "seed {seed}");
    }
}

#[test]
fn configuration_is_three_valid_cfg_frames() {
    let d = Driver::new(SensorId(0));
    let mut out = [0u8; 128];
    let n = d.configure(&mut out);
    // VALSET (30 bytes payload), CFG-MSG (3), CFG-RATE (6), 8 bytes framing each.
    assert_eq!(n, 38 + 11 + 14);
    let mut i = 0;
    for (id, len) in [(0x8A, 30), (0x01, 3), (0x08, 6)] {
        let f = &out[i..i + len + 8];
        assert_eq!(&f[..4], &[SYNC1, SYNC2, CLASS_CFG, id]);
        assert_eq!(checksum(&f[2..len + 6]), (f[len + 6], f[len + 7]));
        i += len + 8;
    }
    // NAV-PVT on UART1 enabled at rate 1 (the fourth key).
    assert_eq!(&out[6 + 4 + 15..6 + 4 + 20], &[0x07, 0x00, 0x91, 0x20, 1]);
    assert_eq!(d.configure(&mut [0u8; 40]), 0);
}

#[test]
fn checksum_matches_a_hand_computed_value() {
    // class 0x06 id 0x01, len 3: 01 07 01
    assert_eq!(
        checksum(&[0x06, 0x01, 0x03, 0x00, 0x01, 0x07, 0x01]),
        (0x13, 0x51)
    );
}

#[test]
fn pubx41_carries_its_nmea_checksum() {
    let mut out = [0u8; 64];
    let n = write_pubx41(115_200, &mut out);
    assert_eq!(&out[..n], b"$PUBX,41,1,0003,0001,115200,0*1E\r\n");
    let n = write_pubx41(9600, &mut out);
    let s = core::str::from_utf8(&out[..n]).unwrap();
    let body = &s[1..s.find('*').unwrap()];
    let x = body.bytes().fold(0u8, |x, c| x ^ c);
    assert!(s.ends_with(&format!("*{x:02X}\r\n")), "{s}");
    assert_eq!(write_pubx41(115_200, &mut [0u8; 10]), 0);
}

// ---------------------------------------------------------------------
// Simulated receiver for the setup.

#[derive(Clone, Copy, PartialEq)]
enum Kind {
    M8,
    M9,
    M10,
}

struct Receiver {
    kind: Kind,
    baud: u32,
    nmea_out: bool,
    ubx_out: bool,
    pvt: bool,
    rate_ms: u16,
    /// Shortest navigation period it accepts.
    min_rate_ms: u16,
    /// Takes no baud change.
    fixed_baud: bool,
    /// Answers nothing at all (absent).
    absent: bool,
    rx: Vec<u8>,
    next_nmea: u32,
    next_pvt: u32,
    configured_bytes: usize,
}

impl Receiver {
    fn factory(kind: Kind) -> Self {
        Self {
            kind,
            baud: if kind == Kind::M8 { 9600 } else { 38_400 },
            nmea_out: true,
            ubx_out: true,
            pvt: false,
            rate_ms: 1000,
            min_rate_ms: if kind == Kind::M8 { 100 } else { 50 },
            fixed_baud: false,
            absent: false,
            rx: Vec::new(),
            next_nmea: 0,
            next_pvt: 0,
            configured_bytes: 0,
        }
    }

    fn hw(&self) -> &'static [u8; 8] {
        match self.kind {
            Kind::M8 => b"00080000",
            Kind::M9 => b"00190000",
            Kind::M10 => b"000A0000",
        }
    }

    fn ack(&self, ok: bool, id: u8) -> Vec<u8> {
        let a = if ok { ID_ACK_ACK } else { ID_ACK_NAK };
        frame(CLASS_ACK, a, &[CLASS_CFG, id])
    }

    /// Bytes from the flight controller at `baud`; returns the reply.
    fn receive(&mut self, bytes: &[u8], baud: u32) -> Vec<u8> {
        if self.absent || baud != self.baud {
            return Vec::new();
        }
        self.configured_bytes += bytes.len();
        self.rx.extend_from_slice(bytes);
        let mut out = Vec::new();
        loop {
            let Some(start) = self.rx.iter().position(|&b| b == SYNC1 || b == b'$') else {
                self.rx.clear();
                break;
            };
            self.rx.drain(..start);
            if self.rx[0] == b'$' {
                let Some(end) = self.rx.windows(2).position(|w| w == b"\r\n") else {
                    break;
                };
                let line: Vec<u8> = self.rx.drain(..end + 2).collect();
                let s = String::from_utf8_lossy(&line).to_string();
                if let Some(rest) = s.strip_prefix("$PUBX,41,1,") {
                    let f: Vec<&str> = rest.split(',').collect();
                    if !self.fixed_baud {
                        self.baud = f[2].parse().unwrap();
                    }
                    self.nmea_out = u16::from_str_radix(f[1], 16).unwrap() & 2 != 0;
                    self.ubx_out = u16::from_str_radix(f[1], 16).unwrap() & 1 != 0;
                }
                continue;
            }
            if self.rx.len() < 8 {
                break;
            }
            let len = usize::from(u16::from_le_bytes([self.rx[4], self.rx[5]]));
            if self.rx.len() < len + 8 {
                break;
            }
            let f: Vec<u8> = self.rx.drain(..len + 8).collect();
            let (class, id, p) = (f[2], f[3], &f[6..6 + len]);
            assert_eq!(checksum(&f[2..6 + len]), (f[6 + len], f[7 + len]));
            let legacy = self.kind != Kind::M10;
            let keys = self.kind != Kind::M8;
            match (class, id) {
                (CLASS_MON, ID_MON_VER) => {
                    let mut v = vec![0u8; 40];
                    v[30..38].copy_from_slice(self.hw());
                    out.extend(frame(CLASS_MON, ID_MON_VER, &v));
                }
                (CLASS_CFG, ID_CFG_PRT) if legacy => {
                    out.extend(self.ack(true, id));
                    if !self.fixed_baud {
                        self.baud = u32::from_le_bytes([p[8], p[9], p[10], p[11]]);
                    }
                    self.ubx_out = p[14] & 1 != 0;
                    self.nmea_out = p[14] & 2 != 0;
                }
                (CLASS_CFG, ID_CFG_MSG) if legacy => {
                    self.pvt = p[2] > 0;
                    out.extend(self.ack(true, id));
                }
                (CLASS_CFG, ID_CFG_RATE) if legacy => {
                    let r = u16::from_le_bytes([p[0], p[1]]);
                    let ok = r >= self.min_rate_ms;
                    if ok {
                        self.rate_ms = r;
                    }
                    out.extend(self.ack(ok, id));
                }
                (CLASS_CFG, ID_CFG_VALSET) if keys => {
                    let mut ok = true;
                    let mut i = 4;
                    let mut new_baud = None;
                    while i + 4 <= p.len() {
                        let key = u32::from_le_bytes([p[i], p[i + 1], p[i + 2], p[i + 3]]);
                        let size = match key >> 28 {
                            1 | 2 => 1,
                            3 => 2,
                            4 => 4,
                            _ => 8,
                        };
                        let v = &p[i + 4..i + 4 + size];
                        match key {
                            KEY_RATE_MEAS => {
                                let r = u16::from_le_bytes([v[0], v[1]]);
                                if r < self.min_rate_ms {
                                    ok = false;
                                } else {
                                    self.rate_ms = r;
                                }
                            }
                            KEY_MSGOUT_NAV_PVT_UART1 => self.pvt = v[0] > 0,
                            KEY_UART1_OUT_UBX => self.ubx_out = v[0] > 0,
                            KEY_UART1_OUT_NMEA => self.nmea_out = v[0] > 0,
                            KEY_UART1_BAUDRATE => {
                                new_baud = Some(u32::from_le_bytes([v[0], v[1], v[2], v[3]]));
                            }
                            _ => {}
                        }
                        i += 4 + size;
                    }
                    out.extend(self.ack(ok, id));
                    if let (Some(b), false) = (new_baud, self.fixed_baud) {
                        self.baud = b;
                    }
                }
                (CLASS_CFG, _) => out.extend(self.ack(false, id)),
                _ => {}
            }
        }
        out
    }

    /// What it sends on its own in millisecond `now`.
    fn tick(&mut self, now: u32) -> Vec<u8> {
        let mut out = Vec::new();
        if self.absent {
            return out;
        }
        if self.nmea_out && now >= self.next_nmea {
            self.next_nmea = now + 1000;
            out.extend(nmea(
                "GPGGA,123015.25,4100.492,N,02858.704,E,1,14,0.9,82.3,M,38.2,M,,",
            ));
            out.extend(nmea(
                "GPRMC,123015.25,A,4100.492,N,02858.704,E,2.9,0.0,101126,,,A",
            ));
        }
        if self.ubx_out && self.pvt && now >= self.next_pvt {
            self.next_pvt = now + u32::from(self.rate_ms);
            out.extend(frame_of(&nav_pvt()));
        }
        out
    }
}

/// Flight-controller side: the setup, the parser and the UART rate.
struct Link {
    setup: Setup,
    driver: Driver,
    uart_baud: u32,
    fixes: u32,
    sent: usize,
    /// Fixes per second over the last full second.
    fixes_in_last_s: u32,
    garbage: Rng,
}

impl Link {
    fn new() -> Self {
        Self {
            setup: Setup::new(),
            driver: Driver::new(SensorId(0)),
            uart_baud: 0,
            fixes: 0,
            sent: 0,
            fixes_in_last_s: 0,
            garbage: Rng(77),
        }
    }

    /// Runs `ms` milliseconds against `r` starting at `t0`.
    fn run(&mut self, r: &mut Receiver, t0: u32, ms: u32) {
        let mut out = [0u8; 128];
        let mut second_count = 0;
        for now in t0..t0 + ms {
            let step = self.setup.poll(now, true, &mut out);
            assert!(step.send <= out.len());
            if let Some(b) = step.baud {
                self.uart_baud = b;
            }
            self.sent += step.send;
            let mut from_rx = r.receive(&out[..step.send], self.uart_baud);
            from_rx.extend(r.tick(now));
            for b in from_rx {
                // At the wrong rate the UART reads noise.
                let b = if self.uart_baud == r.baud {
                    b
                } else {
                    self.garbage.byte()
                };
                if let Some(m) = self.driver.push_message(b, Timestamp::ZERO) {
                    if matches!(m, Message::Fix(_)) {
                        self.fixes += 1;
                        second_count += 1;
                    }
                    self.setup.on_message(&m, now);
                }
            }
            if (now - t0) % 1000 == 999 {
                self.fixes_in_last_s = second_count;
                second_count = 0;
            }
        }
    }
}

#[test]
fn an_m8_at_factory_settings_ends_at_115200_and_10_hz_by_legacy_messages() {
    let mut r = Receiver::factory(Kind::M8);
    let mut l = Link::new();
    l.run(&mut r, 0, 12_000);
    let s = l.setup.status();
    assert_eq!(s.phase, Phase::Running);
    assert_eq!((s.baud, r.baud, l.uart_baud), (115_200, 115_200, 115_200));
    assert_eq!(
        (s.generation, s.keys, s.rate_hz),
        (Generation::M8, false, 10)
    );
    assert!(!r.nmea_out && r.pvt && r.rate_ms == 100);
    assert_eq!(l.fixes_in_last_s, 10);
}

#[test]
fn an_m10_at_factory_settings_ends_at_115200_and_10_hz_by_keys() {
    let mut r = Receiver::factory(Kind::M10);
    let mut l = Link::new();
    l.run(&mut r, 0, 8_000);
    let s = l.setup.status();
    assert_eq!(s.phase, Phase::Running);
    assert_eq!((s.baud, r.baud), (115_200, 115_200));
    assert_eq!(
        (s.generation, s.keys, s.rate_hz),
        (Generation::M10, true, 10)
    );
    assert!(!r.nmea_out && r.pvt && r.rate_ms == 100);
    assert_eq!(l.fixes_in_last_s, 10);
}

#[test]
fn a_receiver_already_at_115200_is_found_in_the_first_dwell() {
    let mut r = Receiver::factory(Kind::M9);
    r.baud = 115_200;
    let mut l = Link::new();
    l.run(&mut r, 0, 1_500);
    let s = l.setup.status();
    assert_eq!(
        (s.phase, s.generation, s.keys),
        (Phase::Running, Generation::Gen9, true)
    );
}

#[test]
fn a_receiver_with_its_output_off_is_found_by_the_version_poll() {
    let mut r = Receiver::factory(Kind::M10);
    r.nmea_out = false;
    r.ubx_out = true;
    let mut l = Link::new();
    l.run(&mut r, 0, 8_000);
    assert_eq!(l.setup.status().phase, Phase::Running);
    assert!(l.fixes > 0);
}

#[test]
fn a_receiver_that_keeps_its_baud_is_used_where_it_was_found() {
    let mut r = Receiver::factory(Kind::M10);
    r.fixed_baud = true;
    let mut l = Link::new();
    l.run(&mut r, 0, 12_000);
    let s = l.setup.status();
    assert_eq!((s.phase, s.baud, s.rate_hz), (Phase::Running, 38_400, 10));
    assert_eq!(l.fixes_in_last_s, 10);
}

#[test]
fn a_slow_link_starts_at_a_rate_it_can_carry() {
    let mut r = Receiver::factory(Kind::M8);
    r.fixed_baud = true;
    let mut l = Link::new();
    l.run(&mut r, 0, 15_000);
    let s = l.setup.status();
    // 9600 baud carries 960 B/s: 1 Hz NAV-PVT with half the line free.
    assert_eq!((s.phase, s.baud, s.rate_hz), (Phase::Running, 9600, 1));
    assert_eq!(r.rate_ms, 1000);
}

#[test]
fn a_refused_10_hz_falls_back_to_5_hz() {
    for kind in [Kind::M8, Kind::M10] {
        let mut r = Receiver::factory(kind);
        r.min_rate_ms = 200;
        let mut l = Link::new();
        l.run(&mut r, 0, 12_000);
        let s = l.setup.status();
        assert_eq!((s.phase, s.rate_hz), (Phase::Running, 5));
        assert_eq!(r.rate_ms, 200);
        assert_eq!(l.fixes_in_last_s, 5);
    }
}

#[test]
fn no_receiver_is_harmless_and_the_search_goes_on() {
    let mut r = Receiver::factory(Kind::M8);
    r.absent = true;
    let mut l = Link::new();
    l.run(&mut r, 0, 60_000);
    let s = l.setup.status();
    assert_eq!(s.phase, Phase::Detecting);
    assert!(s.restarts >= 2, "{}", s.restarts);
    // Polls and blind changes only: a cycle of about 10 s sends 14 polls
    // and 7 baud changes, some 4 kB a minute in all.
    assert!(l.sent < 5000, "{}", l.sent);
    // It is found when it is plugged in later.
    r.absent = false;
    l.run(&mut r, 60_000, 20_000);
    assert_eq!(l.setup.status().phase, Phase::Running);
}

#[test]
fn a_power_cycled_receiver_is_found_and_configured_again() {
    let mut r = Receiver::factory(Kind::M8);
    let mut l = Link::new();
    l.run(&mut r, 0, 12_000);
    assert_eq!(l.setup.status().phase, Phase::Running);
    // RAM settings lost: back at 9600, NMEA, 1 Hz, no NAV-PVT.
    r = Receiver::factory(Kind::M8);
    l.run(&mut r, 12_000, 20_000);
    let s = l.setup.status();
    assert_eq!(
        (s.phase, s.baud, s.rate_hz, s.restarts),
        (Phase::Running, 115_200, 10, 1)
    );
    assert_eq!(l.fixes_in_last_s, 10);
}

#[test]
fn the_time_may_wrap_during_the_setup() {
    let mut r = Receiver::factory(Kind::M10);
    let mut l = Link::new();
    let t0 = u32::MAX - 3_000;
    let mut out = [0u8; 128];
    // Same as `run`, with wrapping time.
    for k in 0..10_000u32 {
        let now = t0.wrapping_add(k);
        let step = l.setup.poll(now, true, &mut out);
        if let Some(b) = step.baud {
            l.uart_baud = b;
        }
        let mut from_rx = r.receive(&out[..step.send], l.uart_baud);
        from_rx.extend(r.tick(k));
        for b in from_rx {
            if l.uart_baud == r.baud
                && let Some(m) = l.driver.push_message(b, Timestamp::ZERO)
            {
                l.setup.on_message(&m, now);
            }
        }
    }
    assert_eq!(l.setup.status().phase, Phase::Running);
}

#[test]
fn nothing_is_sent_or_timed_while_the_uart_is_still_sending() {
    let mut s = Setup::new();
    let mut out = [0u8; 128];
    let first = s.poll(0, true, &mut out);
    assert_eq!(first.baud, Some(115_200));
    assert!(first.send > 0, "a version poll with the first rate");
    for now in 1..5_000 {
        assert_eq!(s.poll(now, false, &mut out), Step::default());
    }
    assert_eq!(s.status().baud, 115_200);
}
