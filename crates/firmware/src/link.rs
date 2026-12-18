// SPDX-License-Identifier: BSD-3-Clause
//! MAVLink link handling, the same on every transport: the link loop,
//! the telemetry stream, log download, parameters and the frame
//! dispatch. The transports are the target's (`targets/stm32/transport.rs`,
//! `targets/k3/transport.rs`).

mod download;
mod frame;
mod parameters;
mod stream;

use core::fmt::Write as _;
use core::sync::atomic::Ordering;

use oxi_log::download::Request;
use oxi_mavlink::{
    Endpoint, MAX_FRAME_LEN, Parser, StatusText, Text50, cmd, encode, result, severity,
};

#[cfg(oxi_traffic)]
use crate::adsb;
use crate::boot::FW_CRC;
use crate::commands::{is_armed, send_ack};
#[cfg(feature = "nn")]
use crate::nn;
#[cfg(any(oxi_family = "stm32h7", oxi_family = "k3"))]
use crate::sensors;
use crate::shared::{
    BARO_STEP_MAX_US, BENCH, GCS_HEARTBEATS, IMU_ERRORS, MOTOR_COUNT, NO_RID, OUTPUTS,
    PLAIN_STEP_MAX_US, RADIO_UP_BYTES, WANT_DFU, WANT_REBOOT,
};
use crate::target::firmware_line;
use crate::target::reset::reboot;
use crate::target::transport::{RX_CHUNK, RX_LINES, Transport, write};
use crate::telemetry::{
    TextBuf, attitude, baro_status, extra_text, heartbeat, height_message, load_text,
    prearm_refusal, status, sys_status, timing, worst_text, yaw_osc_text,
};
use crate::{
    bdshot, bench, escid, gnss, log, mag, motors, notices, osd, params, plans, ports, rc, syslink,
    vtx,
};

use download::send_log_replies;
use frame::handle_frame;
use stream::send_stream;

pub(crate) const VEHICLE: Endpoint = Endpoint {
    sysid: 1,
    compid: 1,
};

/// Downlink queue fill, bytes, under which the radio link has capacity to
/// spare for attitude: less than one tunnel piece waiting.
pub(crate) const RADIO_SPARE_BELOW: usize = 18;

/// How long a half-received frame may wait for its rest, ms. A host write
/// reaches the board in back-to-back packets; a pause this long means the
/// rest was lost (the host gave up on the write).
pub(crate) const STALE_FRAME_MS: u64 = 500;

/// MAVLink on a [`Transport`]: heartbeat 1 Hz, attitude 25 Hz, boot status
/// 1 Hz, reboot-to-bootloader command. On the radio the pace fits its few
/// hundred bytes a second (ADR-0024 §4): attitude at a third of the rate
/// at most and only into spare capacity,
/// no RC, servo or GPS streams, no log download; and `MANUAL_CONTROL` from
/// either transport becomes the virtual sticks of a board without a
/// receiver (`rc::virtual_sticks`).
pub(crate) async fn mavlink_link(mut class: Transport) -> ! {
    let mut seq: u8 = 0;
    let mut parser = Parser::new();
    let mut rx = [0u8; RX_CHUNK];
    // When the last byte came in, ms: a frame left half-received this long
    // can no longer be completed (see `STALE_FRAME_MS`).
    let mut last_rx_ms: u64 = 0;
    // Diagnostic lines still to send after a USB receive event (re-arm,
    // read error, stale cut), and the event count they answer.
    let mut usb_show: u8 = 0;
    let mut usb_events_seen = class.rx_events();
    let radio = class.is_radio();
    // The log stream (ADR-0028) only ever on USB: the radio carries a few
    // hundred bytes a second.
    let stream = !radio && log::stream_selected();
    let mut tx = log::StreamTx::new();
    // The observation vector to a companion (ADR-0054 NNc).
    #[cfg(feature = "nn")]
    let mut nn_tx = nn::LinkTx::new();
    // The `NN off:` lines already sent (ADR-0054 NNe).
    #[cfg(feature = "nn")]
    let mut nn_off = nn::OffTold::new();
    // The stack peak this link last sent (DL-new): a deeper one is sent
    // once, between the rotation's lines.
    #[cfg(oxi_stack_paint)]
    let mut stack_told: u32 = 0;
    loop {
        class.wait_connection().await;
        let mut tick: u32 = 0;
        // ADS-B traffic for this connection: reports from now on only.
        #[cfg(oxi_traffic)]
        let mut traffic = adsb::Forward::new();
        let mut imu_errors_seen = IMU_ERRORS.load(Ordering::Relaxed);
        if stream {
            // A host (again): the stream starts over at the header, so a
            // capture started now decodes.
            tx.restart();
        }
        // A refused or lowered log choice (ADR-0028), once per connection.
        for k in 0..2 {
            let mut t = TextBuf { b: [0; 50], n: 0 };
            if log::choice_warning(k, &mut t) {
                let st = StatusText {
                    severity: severity::WARNING,
                    text: Text50(t.b),
                };
                let mut b = [0u8; MAX_FRAME_LEN];
                let n = encode(&st, seq, VEHICLE, &mut b);
                seq = seq.wrapping_add(1);
                let _ = write(&mut class, &b[..n]).await;
            }
        }
        // Which firmware on which board, at once on every connection and
        // again when the first ground station heartbeat of it arrives (a
        // ground station that opened the port before listening).
        send_version_text(&mut class, &mut seq).await;
        let mut gcs_heard = GCS_HEARTBEATS.load(Ordering::Relaxed);
        let mut version_resent = false;
        let mut next_tick = embassy_time::Instant::now();
        loop {
            if !version_resent && GCS_HEARTBEATS.load(Ordering::Relaxed) != gcs_heard {
                version_resent = true;
                gcs_heard = GCS_HEARTBEATS.load(Ordering::Relaxed);
                send_version_text(&mut class, &mut seq).await;
            }
            // With the stream the loop turns every few milliseconds to
            // send it; the telemetry keeps its 40 ms pace by the clock.
            let now = embassy_time::Instant::now();
            // Sending snapshots to a companion turns the loop as often as
            // the stream does: the telemetry is paced by the clock then too.
            #[cfg(feature = "nn")]
            let paced = stream || nn_tx.active();
            #[cfg(not(feature = "nn"))]
            let paced = stream;
            let due = !paced || now >= next_tick;
            if due && paced {
                next_tick = if now > next_tick + TELEMETRY_TICK {
                    now + TELEMETRY_TICK
                } else {
                    next_tick + TELEMETRY_TICK
                };
            }
            // One slot per stream (0 attitude, 1 heartbeat, 2 text, 3 RC,
            // 4 servo, 5 GPS, 6 SYS_STATUS, 7 height, 8 ESC status), so no
            // stream overwrites another on a tick they share.
            let mut frames: [Option<[u8; MAX_FRAME_LEN]>; 9] = [None; 9];
            let mut lens = [0usize; 9];
            #[cfg(oxi_traffic)]
            let traffic_due = due && tick % if radio { 25 } else { 5 } == 1;
            if due {
                // On the radio the attitude only fills what the link has to
                // spare: at most a third of the rate, and only while the
                // downlink queue is nearly empty (Bluetooth carried about
                // 470 B/s on the first Crazyflie run, less than the streams).
                let o = OUTPUTS.latest().filter(|_| {
                    !radio
                        // A guaranteed share (2.5 Hz), so the ground always
                        // sees the attitude: at 15 packets a second down
                        // the filler never found room (Bluetooth,
                        // 2026-11-19: one ATTITUDE in a whole session).
                        || tick % 10 == 1
                        || (tick.is_multiple_of(3) && syslink::backlog() < RADIO_SPARE_BELOW)
                });
                let mut add =
                    |k: usize, m: &dyn Fn(&mut [u8; MAX_FRAME_LEN], u8) -> usize, seq: &mut u8| {
                        let mut b = [0u8; MAX_FRAME_LEN];
                        lens[k] = m(&mut b, *seq);
                        *seq = seq.wrapping_add(1);
                        frames[k] = Some(b);
                    };
                if let Some(o) = o {
                    add(0, &|b, s| encode(&attitude(&o), s, VEHICLE, b), &mut seq);
                }
                if !radio && tick.is_multiple_of(3) {
                    let rc = rc::channels_message();
                    add(3, &|b, s| encode(&rc, s, VEHICLE, b), &mut seq);
                }
                if !radio && tick % 3 == 1 {
                    let so = motors::output_message();
                    add(4, &|b, s| encode(&so, s, VEHICLE, b), &mut seq);
                }
                if !radio
                    && tick % 5 == 3
                    && let Some(e) = bdshot::status_message()
                {
                    // ESC_STATUS at 5 Hz while bidirectional DShot replies run
                    // (motor rpm, ADR-0025).
                    add(8, &|b, s| encode(&e, s, VEHICLE, b), &mut seq);
                }
                if !radio
                    && tick % 5 == 2
                    && let Some(g) = gnss::raw_message()
                {
                    // GPS_RAW_INT at 5 Hz while a GPS port runs.
                    add(5, &|b, s| encode(&g, s, VEHICLE, b), &mut seq);
                }
                if tick.is_multiple_of(25) {
                    let hb = heartbeat();
                    add(1, &|b, s| encode(&hb, s, VEHICLE, b), &mut seq);
                }
                if tick % 25 == 12 {
                    // Battery voltage (B1), 1 Hz; no current sensor read yet.
                    // B7a: the sensor, estimate and pre-arm bits and the load.
                    // Its own slot: tick 12 is also a GPS_RAW_INT tick.
                    let st = sys_status(&mut imu_errors_seen);
                    add(6, &|b, s| encode(&st, s, VEHICLE, b), &mut seq);
                }
                if tick % if radio { 20 } else { 5 } == 4
                    && let Some(h) = height_message()
                {
                    // The estimator's height, 5 Hz on USB and 1.25 Hz on
                    // the radio (the attitude's guaranteed share comes out
                    // of it there), only while the height estimate is
                    // valid (40 B a frame).
                    add(7, &|b, s| encode(&h, s, VEHICLE, b), &mut seq);
                }
                #[cfg(feature = "nn")]
                let nn_line = (tick % 50 == 42 && nn::on()).then(|| {
                    let mut t = TextBuf { b: [0; 50], n: 0 };
                    nn::text(&mut t, (tick / 50) % nn::LINES);
                    StatusText {
                        severity: severity::INFO,
                        text: Text50(t.b),
                    }
                });
                // A port its source cannot feed: once, when it is found
                // (checked once a second).
                #[cfg(feature = "nn")]
                let nn_line = nn_line.or_else(|| {
                    let mut t = TextBuf { b: [0; 50], n: 0 };
                    (tick % 50 == 17 && nn_off.next(&mut t)).then_some(StatusText {
                        severity: severity::WARNING,
                        text: Text50(t.b),
                    })
                });
                #[cfg(not(feature = "nn"))]
                let nn_line: Option<StatusText> = None;
                #[cfg(oxi_stack_paint)]
                let stack_line = if tick % 25 == 12 {
                    crate::target::stack::new_peak(&mut stack_told)
                } else {
                    None
                };
                #[cfg(not(oxi_stack_paint))]
                let stack_line: Option<StatusText> = None;
                if let Some(st) = notices::take() {
                    // An arm refusal or a mode change at once, not in the 1 Hz
                    // rotation; only the rotation's text slot gives way, never
                    // the heartbeat.
                    add(2, &|b, s| encode(&st, s, VEHICLE, b), &mut seq);
                } else if let Some((text, warn)) = escid::take_notice() {
                    // ESC identification results, one per ESC (ADR-0018).
                    let st = StatusText {
                        severity: if warn {
                            severity::WARNING
                        } else {
                            severity::INFO
                        },
                        text: Text50(text),
                    };
                    add(2, &|b, s| encode(&st, s, VEHICLE, b), &mut seq);
                } else if tick % 50 == 30
                    && let Some(code) = prearm_refusal()
                {
                    // B7a: every 2 s, between the rotation's lines, while
                    // disarmed and an arm request would be refused.
                    let st = notices::prearm_text(code);
                    add(2, &|b, s| encode(&st, s, VEHICLE, b), &mut seq);
                } else if let Some(st) = nn_line {
                    // The neural-network door's lines (ADR-0054), every
                    // 2 s in turn, while NN_ENABLE is 1.
                    add(2, &|b, s| encode(&st, s, VEHICLE, b), &mut seq);
                } else if let Some(st) = stack_line {
                    // A new stack high-water mark, once (DL-new).
                    add(2, &|b, s| encode(&st, s, VEHICLE, b), &mut seq);
                } else if !radio && tick % 25 == 18 && (usb_show > 0 || tick % 375 == 18) {
                    // The USB receive lines (bench 2026-11-21), one a second
                    // between the rotation's: all of them after a receive
                    // event, and every 15 s.
                    if usb_show == 0 {
                        usb_show = RX_LINES;
                    }
                    let st = class.rx_text(RX_LINES - usb_show);
                    usb_show -= 1;
                    add(2, &|b, s| encode(&st, s, VEHICLE, b), &mut seq);
                } else if tick.is_multiple_of(25) {
                    // Rotate the boot status, the loop timing and the baro.
                    // While the bench profile is on, every other message says
                    // so and the rotation runs at half speed, so every slot is
                    // still sent (odd seconds used to replace slots 1, 3, 5).
                    let second = tick / 25;
                    // The same holds while Remote ID is not required (ADR-0039).
                    let no_rid = NO_RID.load(Ordering::Relaxed);
                    let bench = BENCH.load(Ordering::Relaxed) || no_rid;
                    let bench_warning = bench && second % 2 == 1;
                    // One more slot while a syslink port runs, one while
                    // bidirectional DShot is asked for (`MOT_BIDIR` 1), one for
                    // the output timer groups and one on a board with an OSD
                    // chip, in that order after slot 19.
                    let sys = syslink::running();
                    let bd = bdshot::requested();
                    let og = motors::has_groups();
                    let osd_on = osd::present();
                    let slots =
                        20 + u32::from(sys) + u32::from(bd) + u32::from(og) + u32::from(osd_on);
                    // The ADS-B line, once a receiver was heard (a silent
                    // port says nothing).
                    // The stack's high-water mark (DL-new).
                    #[cfg(oxi_stack_paint)]
                    let stack_slot = slots;
                    #[cfg(oxi_stack_paint)]
                    let slots = slots + 1;
                    #[cfg(oxi_traffic)]
                    let traffic_slot = adsb::heard().then_some(slots);
                    #[cfg(oxi_traffic)]
                    let slots = slots + u32::from(traffic_slot.is_some());
                    // The sensor bring-up lines (ADR-0033 BC7f; not the F4).
                    #[cfg(not(oxi_family = "stm32f4"))]
                    let sensors_first = slots;
                    #[cfg(not(oxi_family = "stm32f4"))]
                    let slots = slots + sensors::LINES;
                    // A two-core MCU: the option bytes' word on the M4.
                    #[cfg(oxi_dual_core)]
                    let cores_slot = slots;
                    #[cfg(oxi_dual_core)]
                    let slots = slots + crate::target::dual_core::LINES;
                    // Feature `plain-bench`: the bus lane costs, last.
                    #[cfg(feature = "plain-bench")]
                    let slots = slots + crate::plainbench::LINES;
                    let turn = if bench { second / 2 } else { second };
                    let slot = turn % slots;
                    let st = match slot {
                        #[cfg(feature = "plain-bench")]
                        s if s + crate::plainbench::LINES >= slots => {
                            let mut t = TextBuf { b: [0; 50], n: 0 };
                            crate::plainbench::text(&mut t, s + crate::plainbench::LINES - slots);
                            StatusText {
                                severity: severity::INFO,
                                text: Text50(t.b),
                            }
                        }
                        #[cfg(not(oxi_family = "stm32f4"))]
                        s if s >= sensors_first && s < sensors_first + sensors::LINES => {
                            sensors::text(s - sensors_first)
                        }
                        #[cfg(oxi_dual_core)]
                        s if s >= cores_slot
                            && s < cores_slot + crate::target::dual_core::LINES =>
                        {
                            crate::target::dual_core::text(s - cores_slot)
                        }
                        #[cfg(oxi_stack_paint)]
                        s if s == stack_slot => crate::target::stack::text(),
                        #[cfg(oxi_traffic)]
                        s if Some(s) == traffic_slot => {
                            let mut t = TextBuf { b: [0; 50], n: 0 };
                            adsb::text(&mut t);
                            StatusText {
                                severity: severity::INFO,
                                text: Text50(t.b),
                            }
                        }
                        s if s >= 20 => extra_text(s - 20, sys, bd, og),
                        19 => {
                            let mut t = TextBuf { b: [0; 50], n: 0 };
                            mag::text(&mut t);
                            StatusText {
                                severity: severity::INFO,
                                text: Text50(t.b),
                            }
                        }
                        18 => {
                            let mut t = TextBuf { b: [0; 50], n: 0 };
                            gnss::text(&mut t);
                            StatusText {
                                severity: severity::INFO,
                                text: Text50(t.b),
                            }
                        }
                        16 => load_text(),
                        17 => yaw_osc_text(),
                        _ if bench_warning && no_rid => {
                            let mut t = TextBuf { b: [0; 50], n: 0 };
                            let _ = write!(t, "REMOTE ID NOT REQUIRED (RID_REQUIRED 0)");
                            StatusText {
                                severity: severity::WARNING,
                                text: Text50(t.b),
                            }
                        }
                        _ if bench_warning => {
                            // From the core's constants: "BENCH PROFILE: no
                            // Remote ID, motors 50%, 60 s".
                            let mut t = TextBuf { b: [0; 50], n: 0 };
                            let _ = write!(
                                t,
                                "BENCH PROFILE: no Remote ID, motors {}%, {} s",
                                core_autopilot::BENCH_MOTOR_MAX_PCT,
                                core_autopilot::BENCH_ARM_LIMIT.as_micros() / 1_000_000
                            );
                            StatusText {
                                severity: severity::WARNING,
                                text: Text50(t.b),
                            }
                        }
                        15 => StatusText {
                            severity: severity::INFO,
                            text: Text50(escid::rotation_text()),
                        },
                        13 => {
                            let mut t = TextBuf { b: [0; 50], n: 0 };
                            vtx::levels_text(&mut t);
                            StatusText {
                                severity: severity::INFO,
                                text: Text50(t.b),
                            }
                        }
                        12 => {
                            let mut t = TextBuf { b: [0; 50], n: 0 };
                            ports::text(&mut t);
                            StatusText {
                                severity: severity::INFO,
                                text: Text50(t.b),
                            }
                        }
                        11 => {
                            let mut t = TextBuf { b: [0; 50], n: 0 };
                            log::text(&mut t);
                            StatusText {
                                severity: severity::INFO,
                                text: Text50(t.b),
                            }
                        }
                        10 => {
                            let mut t = TextBuf { b: [0; 50], n: 0 };
                            vtx::text(&mut t);
                            StatusText {
                                severity: severity::INFO,
                                text: Text50(t.b),
                            }
                        }
                        8 | 9 => {
                            let mut t = TextBuf { b: [0; 50], n: 0 };
                            if slot == 8 {
                                rc::link_text(&mut t);
                            } else {
                                rc::device_text(&mut t);
                            }
                            StatusText {
                                severity: severity::INFO,
                                text: Text50(t.b),
                            }
                        }
                        7 => {
                            let mut t = TextBuf { b: [0; 50], n: 0 };
                            let _ = write!(
                                t,
                                "motors {} frames {} edge spread {} ua {}",
                                MOTOR_COUNT.load(Ordering::Relaxed),
                                motors::FRAMES.load(Ordering::Relaxed),
                                motors::EDGE_SPREAD_MAX.load(Ordering::Relaxed),
                                class.tx_aborts()
                            );
                            StatusText {
                                severity: severity::INFO,
                                text: Text50(t.b),
                            }
                        }
                        5 => {
                            let mut t = TextBuf { b: [0; 50], n: 0 };
                            bench::text(&mut t);
                            StatusText {
                                severity: severity::INFO,
                                text: Text50(t.b),
                            }
                        }
                        6 => {
                            let mut t = TextBuf { b: [0; 50], n: 0 };
                            let _ = write!(
                                t,
                                "step max us baro {} plain {} notices lost {}",
                                BARO_STEP_MAX_US.load(Ordering::Relaxed),
                                PLAIN_STEP_MAX_US.load(Ordering::Relaxed),
                                notices::dropped()
                            );
                            StatusText {
                                severity: severity::INFO,
                                text: Text50(t.b),
                            }
                        }
                        0 => status(),
                        1 => timing(),
                        14 => worst_text(),
                        2 => baro_status(),
                        3 => {
                            // Every other round: the stored values not
                            // applied at boot, when there are any.
                            let mut t = TextBuf { b: [0; 50], n: 0 };
                            params::boot_status(&mut t, (turn / slots) % 2 == 1);
                            StatusText {
                                severity: severity::INFO,
                                text: Text50(t.b),
                            }
                        }
                        _ => StatusText {
                            severity: if FW_CRC.load(Ordering::Relaxed) == 2 {
                                severity::CRITICAL
                            } else {
                                severity::INFO
                            },
                            text: {
                                let mut t = TextBuf { b: [0; 50], n: 0 };
                                firmware_line(&mut t);
                                Text50(t.b)
                            },
                        },
                    };
                    add(2, &|b, s| encode(&st, s, VEHICLE, b), &mut seq);
                }
                tick = tick.wrapping_add(1);
            }
            let mut broken = false;
            for (f, n) in frames.iter().zip(lens) {
                // After a failed write the host is not taking packets: the
                // others would each wait out their timeout too.
                if !broken
                    && let Some(f) = f
                    && write(&mut class, &f[..n]).await.is_err()
                {
                    broken = true;
                }
            }
            // The observation vector to a companion, at NN_TX_HZ.
            #[cfg(feature = "nn")]
            if !broken && let Some(m) = nn_tx.due() {
                let mut b = [0u8; MAX_FRAME_LEN];
                let n = encode(&m, seq, VEHICLE, &mut b);
                seq = seq.wrapping_add(1);
                broken = write(&mut class, &b[..n]).await.is_err();
            }
            // ADS-B traffic after the telemetry, a bounded number per pass;
            // what the ring dropped meanwhile is lost (the next reports
            // are newer).
            #[cfg(oxi_traffic)]
            if !broken && traffic_due {
                let most = if radio {
                    adsb::PER_PASS_RADIO
                } else {
                    adsb::PER_PASS_USB
                };
                for _ in 0..most {
                    let Some(r) = traffic.next() else {
                        break;
                    };
                    let mut b = [0u8; MAX_FRAME_LEN];
                    let n = encode(&r, seq, VEHICLE, &mut b);
                    seq = seq.wrapping_add(1);
                    if write(&mut class, &b[..n]).await.is_err() {
                        broken = true;
                        break;
                    }
                }
            }
            // Log download replies, for most of the 40 ms pace: the writer
            // reads them from the flash in thread mode.
            let streaming = log::download_active();
            if !broken && !radio && (streaming || log::download_pending()) {
                broken = send_log_replies(&mut class, &mut seq).await.is_err();
            }
            // The log stream (ADR-0028): what is queued, for a bounded
            // time, after the telemetry; a slow host leaves frames in the
            // ring, which then drops whole frames, never this loop's.
            if stream && !broken {
                match log::take_stream_command() {
                    Some(true) => tx.restart(),
                    Some(false) => tx.pause(true),
                    None => {}
                }
                if tx.on() {
                    broken = send_stream(&mut class, &mut seq, &mut tx).await.is_err();
                }
            }
            broken |= !class.alive();
            if broken {
                motors::stop_test();
                // The host is gone: the log must not stay paused (the
                // radio never serves the download).
                if !radio {
                    let _ = log::download_request(Request::End);
                }
                if stream {
                    // Nothing queued for a host that is not there.
                    tx.pause(false);
                }
                break;
            }
            // The ESC link session ends when this stops advancing.
            escid::LINK_SEEN_MS.store(
                u32::try_from(embassy_time::Instant::now().as_millis()).unwrap_or(u32::MAX),
                Ordering::Relaxed,
            );
            // Incoming: wait briefly so the 25 Hz pace holds (a download
            // spent most of it sending; the stream turns the loop often).
            // On USB the bytes come from `usb_rx`, which keeps the endpoint
            // read whatever this loop is doing; ending the wait here
            // cancels nothing in the USB driver.
            let poll_ms = if streaming || stream { 5 } else { 40 };
            #[cfg(feature = "nn")]
            let poll_ms = nn_tx.poll_ms(poll_ms);
            let now_ms = embassy_time::Instant::now().as_millis();
            if let Ok(n) = embassy_time::with_timeout(
                embassy_time::Duration::from_millis(poll_ms),
                class.read(&mut rx),
            )
            .await
            {
                last_rx_ms = embassy_time::Instant::now().as_millis();
                if radio {
                    let _ =
                        RADIO_UP_BYTES.fetch_add(u32::try_from(n).unwrap_or(0), Ordering::Relaxed);
                }
                for &b in rx.get(..n).unwrap_or(&[]) {
                    let mut next = parser.push(b);
                    // One byte can complete more than one frame (a resync
                    // finds the ones already buffered): take them all.
                    while let Some(f) = next {
                        handle_frame(&f, radio, &mut class, &mut seq).await;
                        next = parser.poll();
                    }
                }
            } else if parser.pending() > 0 && now_ms.saturating_sub(last_rx_ms) >= STALE_FRAME_MS {
                // A frame started and nothing came for a long pause: its
                // rest is lost (bench 2026-11-21: a host write the host gave
                // up on). A wrong length read from it would hold back
                // everything after it, so drop it and take what it hid.
                if !radio {
                    class.note_stale_cut();
                }
                while let Some(f) = parser.end_of_datagram() {
                    handle_frame(&f, radio, &mut class, &mut seq).await;
                }
            }
            // The plans' transfer: the core's answer to a mission, an item
            // asked for again.
            plans::poll(radio, &mut class, &mut seq).await;
            if !radio {
                class.note_parser(parser.dropped(), parser.pending());
                let ev = class.rx_events();
                if ev != usb_events_seen {
                    usb_events_seen = ev;
                    usb_show = RX_LINES;
                }
            }
            let dfu = WANT_DFU.load(Ordering::Relaxed);
            if dfu != 0 || WANT_REBOOT.load(Ordering::Relaxed) {
                // The ACK went out with the command; give it time to leave.
                embassy_time::Timer::after_millis(50).await;
                // Re-checked right before the reboot: armed since the
                // command arrived (RC switch) or an ESC link session
                // started cancels it.
                if is_armed() || escid::busy() {
                    WANT_DFU.store(0, Ordering::Relaxed);
                    WANT_REBOOT.store(false, Ordering::Relaxed);
                    send_ack(
                        cmd::PREFLIGHT_REBOOT_SHUTDOWN,
                        result::DENIED,
                        &mut class,
                        &mut seq,
                    )
                    .await;
                } else {
                    reboot(dfu);
                }
            }
        }
    }
}

/// The telemetry pace of the link loop.
pub(crate) const TELEMETRY_TICK: embassy_time::Duration = embassy_time::Duration::from_millis(40);

/// The version line ([`crate::version::text`]), written at once.
async fn send_version_text(class: &mut Transport, seq: &mut u8) {
    let st = crate::version::text();
    let mut b = [0u8; MAX_FRAME_LEN];
    let n = encode(&st, *seq, VEHICLE, &mut b);
    *seq = seq.wrapping_add(1);
    let _ = write(class, &b[..n]).await;
}
