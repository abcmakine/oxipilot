// SPDX-License-Identifier: BSD-3-Clause
//! Builds a board image from a linted board (host, `std`).

use std::format;
use std::string::{String, ToString};
use std::vec::Vec;

use crate::board::BoardDef;
use crate::lint::Report;
use crate::mcu::McuDef;

use super::{
    MAGIC, NONE, OSD_MAX7456, S1_ALTERNATIVES, S1_HEATER, S1_IDLE_CS, S1_MAGIC, S1_POWER,
    S1_STORAGE, S1_SUPPLY, S1_UART_RX_DMA, S1_VERSION, TAG_APP_OFFSET, TAG_BDSHOT_CAPTURE,
    TAG_CLASSES, TAG_LOG_DEST, TAG_LOOP_HZ, TAG_MOTOR_LAYOUT, TAG_OSD, TAG_OUTPUT_HZ,
    TAG_UART_EXTRA, VERSION, crc32, protocol_code, rotation_code,
};

fn name(out: &mut Vec<u8>, s: &str) -> Result<(), String> {
    if s.len() > 16 || !s.is_ascii() {
        return Err(format!("`{s}`: names are at most 16 ASCII characters"));
    }
    out.push(u8::try_from(s.len()).unwrap_or(0));
    out.extend_from_slice(s.as_bytes());
    Ok(())
}

/// A pin's image code: the port form's, or a named pad's index in the
/// MCU table ([`McuDef::pin_code`]).
fn pin_of(mcu: &McuDef, s: &str) -> Result<u8, String> {
    mcu.pin_code(s).ok_or(format!("bad pin `{s}`"))
}

fn opt_pin(mcu: &McuDef, p: Option<&str>) -> Result<u8, String> {
    p.map_or(Ok(NONE), |s| pin_of(mcu, s))
}

/// Pin byte plus the AF number of `signal` on it (from the MCU table).
fn pin_af(out: &mut Vec<u8>, mcu: &McuDef, p: Option<&str>, signal: &str) -> Result<(), String> {
    let Some(p) = p else {
        out.extend_from_slice(&[NONE, NONE]);
        return Ok(());
    };
    let af = mcu
        .pin
        .get(p)
        .and_then(|c| c.af.get(signal))
        .copied()
        .ok_or(format!("{p}: no `{signal}` in the MCU table"))?;
    out.extend_from_slice(&[pin_of(mcu, p)?, af]);
    Ok(())
}

/// `tim3_ch2` -> (3, 2); an EPWM output (ADR-0059, the K3 family)
/// `epwm1_a` -> (1, 1), `epwm1_b` -> (1, 2).
fn timer_channel(af: &str) -> Option<(u8, u8)> {
    if let Some((t, c)) = af.strip_prefix("tim").and_then(|r| r.split_once("_ch")) {
        return Some((t.parse().ok()?, c.parse().ok()?));
    }
    let (t, c) = af.strip_prefix("epwm")?.split_once('_')?;
    let ch = match c {
        "a" => 1,
        "b" => 2,
        _ => return None,
    };
    Some((t.parse().ok()?, ch))
}

fn instance(key: &str) -> Result<u8, String> {
    // Trailing digits: `i2c2` -> 2, `usart6` -> 6.
    let start = key
        .rfind(|c: char| !c.is_ascii_digit())
        .map_or(0, |i| i + 1);
    key[start..]
        .parse()
        .map_err(|_| format!("`{key}`: no instance number"))
}

/// `dmaD.sS.cC` (fixed slot: channel) or `dmaD.sS.rR` (multiplexer:
/// request number) from a solver label; the image's DMA byte triple
/// carries the channel or the request number in its third byte.
fn dma_of(label: &str) -> Option<[u8; 3]> {
    let d = label.split_whitespace().find(|t| t.starts_with("dma"))?;
    let mut it = d.split('.');
    let c = it.next()?.strip_prefix("dma")?.parse().ok()?;
    let s = it.next()?.strip_prefix('s')?.parse().ok()?;
    let line = it.next()?;
    let ch = line
        .strip_prefix('c')
        .or_else(|| line.strip_prefix('r'))?
        .parse()
        .ok()?;
    Some([c, s, ch])
}

fn solved<'a>(report: &'a Report, request: &str) -> Option<&'a str> {
    report
        .assignment
        .iter()
        .find(|(q, _)| q == request)
        .map(|(_, c)| c.as_str())
}

/// Builds the image of a board that passed lint (`report` from
/// [`crate::lint::lint`] without errors).
///
/// # Errors
/// The board was rejected by lint, or a value does not fit the format.
pub fn build(board: &BoardDef, mcu: &McuDef, report: &Report) -> Result<Vec<u8>, String> {
    if report.has_errors() {
        return Err("the board did not pass boardlint".into());
    }
    let mut p = Vec::new();
    name(&mut p, &board.board.uid)?;
    name(&mut p, &mcu.mcu.name)?;
    p.push(board.board.hse_mhz.unwrap_or(NONE));
    p.push(opt_pin(mcu, board.board.led.as_deref())?);
    p.push(u8::from(board.board.led_active_low));

    let buses: Vec<(&String, _)> = board.bus.iter().collect();
    p.push(u8::try_from(buses.len()).map_err(|e| e.to_string())?);
    for (key, b) in &buses {
        let n = instance(key)?;
        if key.starts_with("spi") {
            p.extend_from_slice(&[0, n]);
            pin_af(&mut p, mcu, b.sck.as_deref(), &format!("{key}_sck"))?;
            pin_af(&mut p, mcu, b.miso.as_deref(), &format!("{key}_miso"))?;
            pin_af(&mut p, mcu, b.mosi.as_deref(), &format!("{key}_mosi"))?;
            for dir in ["rx", "tx"] {
                let d = solved(report, &format!("{key}_{dir}")).and_then(dma_of);
                p.extend_from_slice(&d.unwrap_or([NONE; 3]));
            }
        } else {
            p.extend_from_slice(&[1, n]);
            pin_af(&mut p, mcu, b.scl.as_deref(), &format!("{key}_scl"))?;
            pin_af(&mut p, mcu, b.sda.as_deref(), &format!("{key}_sda"))?;
            p.extend_from_slice(&[NONE; 2 + 6]);
        }
    }

    p.push(u8::try_from(board.uart.len()).map_err(|e| e.to_string())?);
    for (key, u) in &board.uart {
        p.push(instance(key)?);
        pin_af(&mut p, mcu, u.tx.as_deref(), &format!("{key}_tx"))?;
        pin_af(&mut p, mcu, u.rx.as_deref(), &format!("{key}_rx"))?;
        name(&mut p, u.default.as_deref().unwrap_or(""))?;
        p.push(u8::from(u.rx_inverted) | (u8::from(mcu.mcu.uart_invert) << 1));
    }

    p.push(u8::try_from(board.sensor.len()).map_err(|e| e.to_string())?);
    for (key, s) in &board.sensor {
        name(&mut p, crate::drivers::family_of(key))?;
        name(&mut p, &s.kind)?;
        let bus = buses
            .iter()
            .position(|(k, _)| **k == s.bus)
            .ok_or(format!("sensor.{key}: unknown bus"))?;
        p.push(u8::try_from(bus).map_err(|e| e.to_string())?);
        p.push(opt_pin(mcu, s.cs.as_deref())?);
        p.push(opt_pin(mcu, s.int.as_deref())?);
        p.push(s.addr.and_then(|a| u8::try_from(a).ok()).unwrap_or(NONE));
        p.push(rotation_code(s.rotation));
    }

    // Motors first, then servos; order inside a group = pin order.
    let mut outs = Vec::new();
    let mut out_hz: Vec<u32> = Vec::new();
    for (group, key) in [(0u8, "motor"), (1, "servo")] {
        if let Some(o) = board.out.get(key) {
            for (i, pn) in o.pins.iter().enumerate() {
                let label = solved(report, &format!("out.{key}[{i}] {pn}"))
                    .ok_or(format!("out.{key}[{i}]: no solver assignment"))?;
                let tim = label.split_whitespace().next().unwrap_or("");
                let (t, ch) =
                    timer_channel(tim).ok_or(format!("out.{key}[{i}]: bad timer `{tim}`"))?;
                let mut e = Vec::new();
                e.extend_from_slice(&[group, protocol_code(o.protocol)]);
                pin_af(&mut e, mcu, Some(pn), tim)?;
                e.extend_from_slice(&[t, ch]);
                e.extend_from_slice(&dma_of(label).unwrap_or([NONE; 3]));
                outs.push(e);
                out_hz.push(o.pwm_hz.unwrap_or(0));
            }
        }
    }
    p.push(u8::try_from(outs.len()).map_err(|e| e.to_string())?);
    for e in outs {
        p.extend(e);
    }

    let adc = board.adc.as_ref();
    for text in [
        adc.and_then(|a| a.battery.as_deref()),
        adc.and_then(|a| a.current.as_deref()),
    ] {
        match text {
            Some(t) => {
                let ch = mcu
                    .pin
                    .get(t)
                    .and_then(|c| c.adc)
                    .ok_or(format!("adc {t}: no ADC channel"))?;
                p.extend_from_slice(&[pin_of(mcu, t)?, ch]);
            }
            None => p.extend_from_slice(&[NONE, NONE]),
        }
    }

    // Optional records, each only when the board uses it: a board
    // without them keeps the bytes it had before they existed.
    let mut record = |tag: u8, data: &[u8]| -> Result<(), String> {
        p.push(tag);
        p.push(u8::try_from(data.len()).map_err(|_| "record too long".to_string())?);
        p.extend_from_slice(data);
        Ok(())
    };
    if let Some(off) = board.board.app_offset.filter(|&o| o != 0) {
        record(TAG_APP_OFFSET, &off.to_le_bytes())?;
    }
    if let Some(hz) = board.board.loop_hz {
        record(TAG_LOOP_HZ, &hz.to_le_bytes())?;
    }
    // The classes (ADR-0052), only when not multirotor alone.
    let (classes, default) = (board.board.class_mask(), board.board.default_class());
    if (classes, default) != (crate::classes::DEFAULT, crate::classes::DEFAULT) {
        if classes == 0 || default == 0 {
            return Err("board.classes: no known class".to_string());
        }
        record(TAG_CLASSES, &[classes, default])?;
    }
    if out_hz.iter().any(|&hz| hz != 0) {
        let data: Vec<u8> = out_hz.iter().flat_map(|hz| hz.to_le_bytes()).collect();
        record(TAG_OUTPUT_HZ, &data)?;
    }
    for (i, u) in board.uart.values().enumerate() {
        if u.flow.is_none() && u.baud.is_none() {
            continue;
        }
        let mut data = std::vec![
            u8::try_from(i).map_err(|e| e.to_string())?,
            opt_pin(mcu, u.flow.as_deref())?,
            u8::from(u.flow_pull_up),
        ];
        data.extend_from_slice(&u.baud.unwrap_or(0).to_le_bytes());
        record(TAG_UART_EXTRA, &data)?;
    }
    // Bidirectional DShot capture, one entry per motor port, only when
    // boardlint placed it (ADR-0025).
    let mut cap = Vec::new();
    for (q, label) in &report.assignment {
        let Some(port) = q
            .strip_prefix("capture.port")
            .and_then(|p| p.bytes().next())
        else {
            continue;
        };
        let req = label.split_whitespace().next().unwrap_or("");
        let (tim, kind) = req
            .strip_prefix("tim")
            .and_then(|t| t.split_once('_'))
            .ok_or(format!("{q}: bad request `{req}`"))?;
        let timer: u8 = tim.parse().map_err(|_| format!("{q}: bad timer `{req}`"))?;
        let request: u8 = match kind {
            "up" => 0,
            k => k
                .strip_prefix("ch")
                .and_then(|c| c.parse().ok())
                .ok_or(format!("{q}: bad request `{req}`"))?,
        };
        let d = dma_of(label).ok_or(format!("{q}: no DMA slot in `{label}`"))?;
        cap.extend_from_slice(&[port - b'A', timer, request]);
        cap.extend_from_slice(&d);
    }
    if !cap.is_empty() {
        record(TAG_BDSHOT_CAPTURE, &cap)?;
    }
    // The OSD chip (ADR-0027), only on a board that has one.
    if let Some(o) = &board.osd {
        let bus = buses
            .iter()
            .position(|(k, _)| **k == o.bus)
            .ok_or(format!("osd.bus `{}`: unknown bus", o.bus))?;
        let chip = match o.kind.as_str() {
            "max7456" => OSD_MAX7456,
            k => return Err(format!("osd.type `{k}`: unknown chip")),
        };
        let khz = o.spi_hz.unwrap_or(crate::board::OSD_SPI_HZ_MAX) / 1000;
        let mut data = std::vec![
            u8::try_from(bus).map_err(|e| e.to_string())?,
            pin_of(mcu, &o.cs)?,
            chip,
        ];
        data.extend_from_slice(&u16::try_from(khz).map_err(|e| e.to_string())?.to_le_bytes());
        record(TAG_OSD, &data)?;
    }
    // The motor layout (ADR-0030), only when the board file gives it.
    if let Some(m) = board.out.get("motor")
        && (m.positions.is_some() || m.spin.is_some())
    {
        let mut data = std::vec![u8::from(m.spin == Some(crate::board::Spin::Reversed))];
        for i in 0..m.pins.len() {
            data.push(
                m.positions
                    .as_ref()
                    .and_then(|p| p.get(i))
                    .copied()
                    .unwrap_or(0),
            );
        }
        record(TAG_MOTOR_LAYOUT, &data)?;
    }
    // The log destinations (ADR-0028), in destination-number order.
    if let Some(log) = &board.log {
        let only = (log.dest.len() == 1)
            .then(|| log.dest.keys().next().cloned())
            .flatten();
        let default = log.default.clone().or(only);
        let mut dests: Vec<(u8, &String, _)> = Vec::new();
        for (n, d) in &log.dest {
            let kind =
                crate::logdest::kind_of(n).ok_or(format!("log.dest.{n}: unknown destination"))?;
            dests.push((kind, n, d));
        }
        dests.sort_by_key(|(k, _, _)| *k);
        for (kind, n, d) in dests {
            let mut data = std::vec![
                kind,
                d.max_mode.unwrap_or(crate::logdest::MODE_MAX),
                u8::from(default.as_deref() == Some(n.as_str())),
            ];
            data.extend_from_slice(&d.address.unwrap_or(0).to_le_bytes());
            data.extend_from_slice(&d.size.unwrap_or(0).to_le_bytes());
            record(TAG_LOG_DEST, &data)?;
        }
    }

    let len = u16::try_from(p.len()).map_err(|_| "image too large".to_string())?;
    let mut img = Vec::with_capacity(p.len() + 12);
    img.extend_from_slice(&MAGIC);
    img.extend_from_slice(&VERSION.to_le_bytes());
    img.extend_from_slice(&len.to_le_bytes());
    img.extend(p);
    let crc = crc32(&img);
    img.extend_from_slice(&crc.to_le_bytes());
    let s1 = s1_records(board, mcu, &buses, report)?;
    if !s1.is_empty() {
        let len = u16::try_from(s1.len()).map_err(|_| "S1 block too large".to_string())?;
        let start = img.len();
        img.extend_from_slice(&S1_MAGIC);
        img.extend_from_slice(&S1_VERSION.to_le_bytes());
        img.extend_from_slice(&len.to_le_bytes());
        img.extend(s1);
        let crc = crc32(&img[start..]);
        img.extend_from_slice(&crc.to_le_bytes());
    }
    img.extend(crate::image::boot::block(board)?);
    Ok(img)
}

/// The schema-S1 records of a board (ADR-0033); empty when it has none.
fn s1_records(
    board: &BoardDef,
    mcu: &McuDef,
    buses: &[(&String, &crate::board::BusDef)],
    report: &Report,
) -> Result<Vec<u8>, String> {
    let mut p = Vec::new();
    let mut record = |tag: u8, data: &[u8]| -> Result<(), String> {
        p.push(tag);
        p.push(u8::try_from(data.len()).map_err(|_| "record too long".to_string())?);
        p.extend_from_slice(data);
        Ok(())
    };
    let index = |what: &str, i: Option<usize>| -> Result<u8, String> {
        i.and_then(|i| u8::try_from(i).ok())
            .ok_or(format!("{what}: not in the image"))
    };
    let bus_index = |key: &str| index(key, buses.iter().position(|(k, _)| *k == key));
    if let Some(s) = &board.board.supply {
        let code = crate::board::SUPPLIES
            .iter()
            .position(|x| x == s)
            .ok_or(format!("board.supply `{s}`: unknown"))?;
        record(S1_SUPPLY, &[index("board.supply", Some(code))?])?;
    }
    for sw in &board.power {
        let mut data = std::vec![pin_of(mcu, &sw.pin)?, u8::from(sw.active_low)];
        data.extend_from_slice(&sw.settle_ms.to_le_bytes());
        record(S1_POWER, &data)?;
    }
    for (key, b) in buses.iter().filter(|(_, b)| !b.idle_cs.is_empty()) {
        let mut data = std::vec![bus_index(key)?];
        for c in &b.idle_cs {
            data.push(pin_of(mcu, c)?);
        }
        record(S1_IDLE_CS, &data)?;
    }
    for (i, (key, s)) in board.sensor.iter().enumerate() {
        if s.alternatives.is_empty() {
            continue;
        }
        let mut data = std::vec![index(key, Some(i))?];
        for a in &s.alternatives {
            name(&mut data, a)?;
        }
        record(S1_ALTERNATIVES, &data)?;
    }
    for (key, s) in &board.storage {
        let kind = crate::board::STORAGE_KINDS
            .iter()
            .position(|k| *k == s.kind)
            .ok_or(format!("storage.{key}.kind `{}`: unknown", s.kind))?;
        let mut data = std::vec![
            index("storage kind", Some(kind))?,
            bus_index(&s.bus)?,
            pin_of(mcu, &s.cs)?,
        ];
        data.extend_from_slice(&s.size.unwrap_or(0).to_le_bytes());
        record(S1_STORAGE, &data)?;
    }
    if let Some(h) = &board.heater {
        let flags = u8::from(h.active_low == Some(true)) | (u8::from(h.coprocessor) << 1);
        let code = opt_pin(mcu, h.pin.as_deref())?;
        record(S1_HEATER, &[code, flags, h.target_c.unwrap_or(0)])?;
    }
    for (i, key) in board.uart.keys().enumerate() {
        if let Some(d) = solved(report, &format!("{key}_rx")).and_then(dma_of) {
            let mut data = std::vec![index(key, Some(i))?];
            data.extend_from_slice(&d);
            record(S1_UART_RX_DMA, &data)?;
        }
    }
    Ok(p)
}
