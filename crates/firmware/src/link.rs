// SPDX-License-Identifier: BSD-3-Clause
//! MAVLink link handling, the same on USB and the radio tunnel: the
//! link loop, the telemetry stream, log download, parameters, the
//! transport and the frame dispatch.

use super::*;

/// MAVLink over the syslink co-processor's radio (ADR-0024 D4).
#[embassy_executor::task]
pub(crate) async fn radio_link() -> ! {
    mavlink_link(Transport::Radio(syslink::Tunnel)).await
}

pub(crate) const VEHICLE: Endpoint = Endpoint {
    sysid: 1,
    compid: 1,
};

/// Downlink queue fill, bytes, under which the radio link has capacity to
/// spare for attitude: less than one tunnel piece waiting.
pub(crate) const RADIO_SPARE_BELOW: usize = 18;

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
    let mut rx = [0u8; USB_PACKET];
    // When the last byte came in, ms: a frame left half-received this long
    // can no longer be completed (see `STALE_FRAME_MS`).
    let mut last_rx_ms: u64 = 0;
    // Diagnostic lines still to send after a USB receive event (re-arm,
    // read error, stale cut), and the event count they answer.
    let mut usb_show: u8 = 0;
    let mut usb_events_seen = USB_RX.events();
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
                } else if !radio && tick % 25 == 18 && (usb_show > 0 || tick % 375 == 18) {
                    // The USB receive lines (bench 2026-11-21), one a second
                    // between the rotation's: all of them after a receive
                    // event, and every 15 s.
                    if usb_show == 0 {
                        usb_show = USB_LINES;
                    }
                    let st = usb_rx_text(USB_LINES - usb_show);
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
                    #[cfg(oxi_traffic)]
                    let traffic_slot = adsb::heard().then_some(slots);
                    #[cfg(oxi_traffic)]
                    let slots = slots + u32::from(traffic_slot.is_some());
                    // The H7: the sensor bring-up lines (ADR-0033 BC7f).
                    #[cfg(oxi_family = "stm32h7")]
                    let h7_first = slots;
                    #[cfg(oxi_family = "stm32h7")]
                    let slots = slots + sensors_h7::LINES;
                    // A two-core MCU: the option bytes' word on the M4.
                    #[cfg(oxi_dual_core)]
                    let cores_slot = slots;
                    #[cfg(oxi_dual_core)]
                    let slots = slots + dual_core::LINES;
                    // Feature `plain-bench`: the bus lane costs, last.
                    #[cfg(feature = "plain-bench")]
                    let slots = slots + plainbench::LINES;
                    let turn = if bench { second / 2 } else { second };
                    let slot = turn % slots;
                    let st = match slot {
                        #[cfg(feature = "plain-bench")]
                        s if s + plainbench::LINES >= slots => {
                            let mut t = TextBuf { b: [0; 50], n: 0 };
                            plainbench::text(&mut t, s + plainbench::LINES - slots);
                            StatusText {
                                severity: severity::INFO,
                                text: Text50(t.b),
                            }
                        }
                        #[cfg(oxi_family = "stm32h7")]
                        s if s >= h7_first && s < h7_first + sensors_h7::LINES => {
                            sensors_h7::text(s - h7_first)
                        }
                        #[cfg(oxi_dual_core)]
                        s if s >= cores_slot && s < cores_slot + dual_core::LINES => {
                            dual_core::text(s - cores_slot)
                        }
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
                                USB_ABORTS.load(Ordering::Relaxed)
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
                    USB_RX.stale_cuts.fetch_add(1, Ordering::Relaxed);
                }
                while let Some(f) = parser.end_of_datagram() {
                    handle_frame(&f, radio, &mut class, &mut seq).await;
                }
            }
            // The plans' transfer: the core's answer to a mission, an item
            // asked for again.
            plans::poll(radio, &mut class, &mut seq).await;
            if !radio {
                USB_RX.note_parser(parser.dropped(), parser.pending());
                let ev = USB_RX.events();
                if ev != usb_events_seen {
                    usb_events_seen = ev;
                    usb_show = USB_LINES;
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

/// How long one link iteration sends the log stream at most (ADR-0028):
/// with the 5 ms poll the telemetry is never more than about 20 ms late.
pub(crate) const STREAM_SEND_WINDOW: embassy_time::Duration =
    embassy_time::Duration::from_millis(15);

/// Sends the queued log stream as LOGGING_DATA for up to
/// [`STREAM_SEND_WINDOW`] (ADR-0028), timing each write.
pub(crate) async fn send_stream(
    class: &mut Transport,
    seq: &mut u8,
    tx: &mut log::StreamTx,
) -> Result<(), EndpointError> {
    let until = embassy_time::Instant::now() + STREAM_SEND_WINDOW;
    while embassy_time::Instant::now() < until {
        let Some(m) = tx.next() else {
            break;
        };
        let mut b = [0u8; MAX_FRAME_LEN];
        let n = encode(&m, *seq, VEHICLE, &mut b);
        *seq = seq.wrapping_add(1);
        let t0 = embassy_time::Instant::now();
        write(class, &b[..n]).await?;
        tx.sent(
            &m,
            u32::try_from(t0.elapsed().as_micros()).unwrap_or(u32::MAX),
        );
    }
    Ok(())
}

/// How long one link iteration sends log download replies.
pub(crate) const LOG_SEND_WINDOW: embassy_time::Duration = embassy_time::Duration::from_millis(35);

/// LOG_REQUEST_LIST / LOG_REQUEST_DATA / LOG_REQUEST_END: queued for the
/// log writer, which answers from the flash (`log.rs`). While armed only
/// the end is taken; a list request gets a warning instead. False when the
/// frame is none of these.
pub(crate) async fn handle_log(f: &Frame, class: &mut Transport, seq: &mut u8) -> bool {
    let r = if let Some(m) = f.parse::<LogRequestList>() {
        Request::List {
            start: m.start,
            end: m.end,
        }
    } else if let Some(m) = f.parse::<LogRequestData>() {
        Request::Data {
            id: m.id,
            ofs: m.ofs,
            count: m.count,
        }
    } else if f.parse::<LogRequestEnd>().is_some() {
        Request::End
    } else {
        return false;
    };
    if r != Request::End && is_armed() {
        if matches!(r, Request::List { .. }) {
            let st = StatusText {
                severity: severity::WARNING,
                text: Text50::from_text("log download: not while armed"),
            };
            let mut b = [0u8; MAX_FRAME_LEN];
            let n = encode(&st, *seq, VEHICLE, &mut b);
            *seq = seq.wrapping_add(1);
            let _ = write(class, &b[..n]).await;
        }
        return true;
    }
    // A full queue drops the request: the ground asks again.
    let _ = log::download_request(r);
    true
}

/// Sends the writer's download replies for up to [`LOG_SEND_WINDOW`].
pub(crate) async fn send_log_replies(
    class: &mut Transport,
    seq: &mut u8,
) -> Result<(), EndpointError> {
    let until = embassy_time::Instant::now() + LOG_SEND_WINDOW;
    let mut idle = 0;
    while embassy_time::Instant::now() < until {
        let Some(r) = log::download_reply() else {
            // The writer fills the queue every millisecond; a few empty
            // looks mean there is nothing to send now.
            idle += 1;
            if idle > 3 {
                break;
            }
            embassy_time::Timer::after_millis(1).await;
            continue;
        };
        idle = 0;
        let mut b = [0u8; MAX_FRAME_LEN];
        let n = match r {
            Reply::Entry {
                id,
                num_logs,
                last_log_num,
                size,
            } => encode(
                &LogEntry {
                    time_utc: 0,
                    size,
                    id,
                    num_logs,
                    last_log_num,
                },
                *seq,
                VEHICLE,
                &mut b,
            ),
            Reply::Data {
                id,
                ofs,
                count,
                data,
            } => encode(
                &LogData {
                    ofs,
                    id,
                    count,
                    data: Data90(data),
                },
                *seq,
                VEHICLE,
                &mut b,
            ),
        };
        *seq = seq.wrapping_add(1);
        write(class, &b[..n]).await?;
    }
    Ok(())
}

/// The OSD settings' MAVLink identity (ADR-0027): same system, component
/// 157. It sends only `PARAM_VALUE` (no heartbeat).
pub(crate) const OSD_ENDPOINT: Endpoint = Endpoint {
    sysid: VEHICLE.sysid,
    compid: osd::COMPONENT,
};

/// PARAM_REQUEST_LIST / PARAM_REQUEST_READ / PARAM_SET, to the autopilot
/// or, addressed exactly to component 157, to the OSD settings (a
/// broadcast is answered by the autopilot alone, ADR-0027).
pub(crate) async fn handle_params(f: &Frame, class: &mut Transport, seq: &mut u8) {
    let (osd, reply) = if let Some(m) = f.parse::<ParamRequestList>() {
        let osd = m.target_component == osd::COMPONENT;
        let n = if osd { osd::count() } else { params::count() };
        for i in 0..n {
            send_param(osd, i, class, seq).await;
        }
        (osd, None)
    } else if let Some(r) = f.parse::<ParamRequestRead>() {
        let osd = r.target_component == osd::COMPONENT;
        let by_name = if osd {
            osd::index_of(r.param_id)
        } else {
            params::index_of(r.param_id)
        };
        (osd, usize::try_from(r.param_index).ok().or(by_name))
    } else if let Some(s) = f.parse::<ParamSet>() {
        if s.target_component == osd::COMPONENT {
            // Applied at once (the OSD task reads the table each frame).
            (true, osd::request_set(s.param_id, s.param_value))
        } else {
            let i = params::request_set(s.param_id, s.param_value);
            // The answer carries the value in effect: let the loop apply it.
            embassy_time::Timer::after_millis(5).await;
            (false, i)
        }
    } else {
        return;
    };
    if let Some(i) = reply {
        send_param(osd, i, class, seq).await;
    }
}

/// `PARAM_VALUE` of index `i`: the autopilot's, or the OSD settings' sent
/// as component 157.
pub(crate) async fn send_param(osd: bool, i: usize, class: &mut Transport, seq: &mut u8) {
    let (m, from) = if osd {
        (osd::value(i), OSD_ENDPOINT)
    } else {
        (params::value(i), VEHICLE)
    };
    let Some(m) = m else { return };
    let mut b = [0u8; MAX_FRAME_LEN];
    let n = encode(&m, *seq, from, &mut b);
    *seq = seq.wrapping_add(1);
    let _ = write(class, &b[..n]).await;
}

/// Writes a frame: in 64-byte USB packets, or into the radio tunnel
/// (which never fails: a frame the radio has no room for is dropped).
pub(crate) async fn write(class: &mut Transport, bytes: &[u8]) -> Result<(), EndpointError> {
    let class = match class {
        Transport::Usb(c) => c,
        Transport::Radio(t) => {
            t.send(bytes).await;
            return Ok(());
        }
    };
    for chunk in bytes.chunks(USB_PACKET) {
        write_packet(class, chunk).await?;
    }
    if bytes.len().is_multiple_of(USB_PACKET) {
        write_packet(class, &[]).await?;
    }
    Ok(())
}

/// The send half of the USB serial class MAVLink runs on (the receive half
/// is `usb_rx`'s).
pub(crate) type Usb =
    embassy_usb::class::cdc_acm::Sender<'static, usb::Driver<'static, peripherals::USB_OTG_FS>>;

/// A MAVLink transport (ADR-0024 D4): the same handling serves USB and the
/// radio tunnel of a syslink co-processor; only the bytes' way in and out
/// and the telemetry pace differ.
pub(crate) enum Transport {
    /// USB CDC (the bench and ground-station cable).
    Usb(UsbTx),
    /// MAVLink 2 in CRTP over syslink (`syslink::Tunnel`).
    Radio(syslink::Tunnel),
}

impl Transport {
    async fn wait_connection(&mut self) {
        match self {
            Self::Usb(c) => c.class.wait_connection().await,
            Self::Radio(t) => t.wait_connection().await,
        }
    }

    /// Received bytes: from `usb_rx` on USB, from the tunnel on the radio.
    async fn read(&mut self, buf: &mut [u8]) -> usize {
        match self {
            Self::Usb(_) => USB_RX_BYTES.read(buf).await,
            Self::Radio(t) => t.read(buf).await,
        }
    }

    pub(crate) const fn is_radio(&self) -> bool {
        matches!(self, Self::Radio(_))
    }

    /// Whether the link is still there (USB notices a lost host by its
    /// write timeout instead).
    fn alive(&self) -> bool {
        match self {
            Self::Usb(_) => true,
            Self::Radio(_) => syslink::alive(),
        }
    }
}

/// One received frame, handled the same on both transports.
/// The version line ([`crate::version::text`]), written at once.
async fn send_version_text(class: &mut Transport, seq: &mut u8) {
    let st = crate::version::text();
    let mut b = [0u8; MAX_FRAME_LEN];
    let n = encode(&st, *seq, VEHICLE, &mut b);
    *seq = seq.wrapping_add(1);
    let _ = write(class, &b[..n]).await;
}

pub(crate) async fn handle_frame(f: &Frame, radio: bool, class: &mut Transport, seq: &mut u8) {
    if radio {
        let _ = RADIO_UP_FRAMES.fetch_add(1, Ordering::Relaxed);
    } else {
        USB_RX.frames.fetch_add(1, Ordering::Relaxed);
    }
    // A companion's result (ADR-0054 NNc): result instance 1.
    #[cfg(feature = "nn")]
    if nn::companion_frame(f) {
        return;
    }
    if let Some(c) = f.parse::<CommandLong>() {
        handle_command(&c, None, class, seq).await;
    } else if let Some(m) = f.parse::<SetMode>() {
        // The same handler and rules as `DO_SET_MODE` (answered with its
        // COMMAND_ACK, as PX4 does).
        let c = CommandLong::from_set_mode(&m);
        handle_command(&c, None, class, seq).await;
    } else if let Some(i) = f.parse::<CommandInt>() {
        // The same handler, the integer point kept for the guided
        // commands (ADR-0057 NP4).
        handle_command(&i.to_long(), Some(&i), class, seq).await;
    } else if let Some(m) = f.parse::<ManualControl>() {
        let _ = rc::virtual_sticks(m.sticks(), syslink::rssi_dbm());
    } else if let Some(h) = f.parse::<Heartbeat>() {
        if h.mav_type == MAV_TYPE_GCS {
            let _ = GCS_HEARTBEATS.fetch_add(1, Ordering::Relaxed);
        }
    } else if plans::handle(f, radio, class, seq).await {
        // The mission, fence and rally plans (ADR-0057 NP1).
    } else if radio || !handle_log(f, class, seq).await {
        handle_params(f, class, seq).await;
    }
}
