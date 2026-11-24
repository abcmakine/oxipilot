// SPDX-License-Identifier: BSD-3-Clause
//! Flight-log download over MAVLink.
//!
//! ```text
//! logget --port COM7 --list                  the logs on the vehicle
//! logget --port COM7 --last [--out FILE]     the newest log (this boot)
//! logget --port COM7 --id N [--out FILE]     log N (default FILE: log-N.oxl)
//!        [--timeout-ms 500] [--retries 20]
//! logget --port COM7 --stream [--out FILE] [--seconds N] [--status]
//!        [--gcs] [--do T:CMD[:p1,p2,..]]...  bench: a ground station's
//!                                            heartbeat and timed COMMAND_LONGs
//!                                            the live log stream (ADR-0028)
//! logget --port COM7 --watch [--seconds N]   the stream stopped, STATUSTEXT
//!                                            and telemetry rates shown
//! logget --tlog FILE.tlog [--out FILE]       the log stream a ground station
//!                                            recorded in its .tlog
//! ```
//!
//! Download: the vehicle answers only while disarmed and does not log while
//! a download runs; `logget` ends the session (LOG_REQUEST_END) when it is
//! done or fails. The file is the flight's log frames as `logdec` reads
//! them. Exit code: 0 done, 1 the vehicle did not answer or the log stayed
//! incomplete, 2 bad arguments or the port could not be opened.
//!
//! Stream (`LOG_DEST` 2 on the vehicle): `logget` asks for a start
//! (MAV_CMD_LOGGING_START: the vehicle sends the header again), then
//! writes the LOGGING_DATA it receives as `.oxl` frames until Enter is
//! pressed or `--seconds` have passed (default FILE: `stream.oxl`; a
//! vehicle that reboots meanwhile continues in `stream.2.oxl`, ...). It
//! reports bytes, frames, sequence gaps and the vehicle's own drop notes
//! every second; `--status` also prints every STATUSTEXT (the bench timing
//! test reads the `log usb`, `loop` and `worst` lines there) and the
//! ATTITUDE and HEARTBEAT rates. `--watch` stops the stream instead
//! (MAV_CMD_LOGGING_STOP; the control loop's log feed runs as before) and
//! shows the same lines: the timing test's baseline. Exit code 1 when a
//! capture received nothing.

use std::fs::{File, OpenOptions};
use std::io::{self, Read, Write};
use std::process::ExitCode;
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, Ordering};
use std::time::{Duration, Instant};

use logget::stream::{Assembler, StreamStats, tlog_logging_data};
use logget::{Client, GROUND, Link, Settings, Stats};
use oxi_mavlink::{
    Attitude, CommandAck, CommandLong, Heartbeat, LoggingData, MAX_FRAME_LEN, Message, Parser,
    StatusText, cmd, encode,
};

const USAGE: &str = "usage: logget --port PORT (--list | --last | --id N) [--out FILE] [--timeout-ms MS] [--retries N]
       logget --port PORT --stream [--out FILE] [--seconds N] [--status] [--gcs] [--do T:CMD[:p1,p2,..]]...
       logget --port PORT --watch [--seconds N]
       logget --tlog FILE.tlog [--out FILE]";

/// A serial port (USB CDC) opened as a file. One thread writes and reads
/// in turn: on Windows a pending read on a synchronous handle blocks
/// writes on it. Small reads, so a read returns with the telemetry stream.
struct Serial(File);

impl Link for Serial {
    fn send(&mut self, bytes: &[u8]) -> io::Result<()> {
        self.0.write_all(bytes)?;
        self.0.flush()
    }
    fn recv(&mut self, buf: &mut [u8]) -> io::Result<usize> {
        let n = buf.len().min(64);
        self.0.read(&mut buf[..n])
    }
}

fn open(port: &str) -> io::Result<File> {
    #[cfg(windows)]
    let path = if port.starts_with(r"\\.\") {
        port.to_owned()
    } else {
        format!(r"\\.\{port}")
    };
    #[cfg(not(windows))]
    let path = {
        // Raw bytes, no echo: a tty's line discipline would change them.
        let flag = if cfg!(target_os = "macos") {
            "-f"
        } else {
            "-F"
        };
        let _ = std::process::Command::new("stty")
            .args([flag, port, "raw", "-echo"])
            .status();
        port.to_owned()
    };
    OpenOptions::new().read(true).write(true).open(path)
}

enum What {
    List,
    Last,
    Id(u16),
    Stream,
    Watch,
    Tlog(String),
}

struct Args {
    port: Option<String>,
    what: What,
    out: Option<String>,
    set: Settings,
    seconds: Option<u64>,
    status: bool,
    /// `--gcs`: send a ground station's HEARTBEAT twice a second.
    gcs: bool,
    /// `--do T:CMD[:p1,p2,..]`: COMMAND_LONGs to send T seconds in.
    script: Vec<(f32, CommandLong)>,
}

/// `T:CMD[:p1,p2,...]`: a COMMAND_LONG `CMD` with up to seven parameters,
/// sent `T` seconds into a capture (bench use: arm, a hop, a stop).
fn scripted(s: &str) -> Result<(f32, CommandLong), String> {
    let bad = || format!("--do {s}: expected T:CMD[:p1,p2,...]");
    let mut it = s.split(':');
    let at: f32 = it.next().and_then(|v| v.parse().ok()).ok_or_else(bad)?;
    let command: u16 = it.next().and_then(|v| v.parse().ok()).ok_or_else(bad)?;
    let mut p = [0f32; 7];
    if let Some(list) = it.next() {
        for (k, v) in list.split(',').enumerate() {
            *p.get_mut(k).ok_or_else(bad)? = v.parse().map_err(|_| bad())?;
        }
    }
    Ok((
        at,
        CommandLong {
            command,
            target_system: 1,
            target_component: 1,
            param1: p[0],
            param2: p[1],
            param3: p[2],
            param4: p[3],
            param5: p[4],
            param6: p[5],
            param7: p[6],
            ..CommandLong::default()
        },
    ))
}

fn args() -> Result<Args, String> {
    let mut port = None;
    let mut what = None;
    let mut out = None;
    let mut set = Settings::default();
    let mut seconds = None;
    let mut status = false;
    let mut gcs = false;
    let mut script = Vec::new();
    let mut it = std::env::args().skip(1);
    while let Some(a) = it.next() {
        let mut val = |name: &str| it.next().ok_or(format!("{name}: expected a value"));
        match a.as_str() {
            "--port" => port = Some(val("--port")?),
            "--list" => what = Some(What::List),
            "--last" => what = Some(What::Last),
            "--id" => {
                what = Some(What::Id(
                    val("--id")?
                        .parse()
                        .map_err(|_| "--id: expected 0..65535")?,
                ));
            }
            "--out" => out = Some(val("--out")?),
            "--stream" => what = Some(What::Stream),
            "--watch" => what = Some(What::Watch),
            "--tlog" => what = Some(What::Tlog(val("--tlog")?)),
            "--status" => status = true,
            "--gcs" => gcs = true,
            "--do" => script.push(scripted(&val("--do")?)?),
            "--seconds" => {
                seconds = Some(
                    val("--seconds")?
                        .parse()
                        .map_err(|_| "--seconds: expected whole seconds")?,
                );
            }
            "--timeout-ms" => {
                let ms: u64 = val("--timeout-ms")?
                    .parse()
                    .map_err(|_| "--timeout-ms: expected milliseconds")?;
                set.timeout = Duration::from_millis(ms.max(10));
            }
            "--retries" => {
                set.retries = val("--retries")?
                    .parse()
                    .map_err(|_| "--retries: expected a count")?;
            }
            _ => return Err(format!("unexpected argument: {a}")),
        }
    }
    let what = what.ok_or("one of --list, --last, --id N, --stream, --watch, --tlog FILE")?;
    if port.is_none() && !matches!(what, What::Tlog(_)) {
        return Err("--port is required".into());
    }
    Ok(Args {
        port,
        what,
        out,
        set,
        seconds,
        status,
        gcs,
        script,
    })
}

fn main() -> ExitCode {
    let a = match args() {
        Ok(a) => a,
        Err(e) => {
            eprintln!("logget: {e}\n{USAGE}");
            return ExitCode::from(2);
        }
    };
    if let What::Tlog(path) = &a.what {
        return report(from_tlog(path, a.out.as_deref()));
    }
    let name = a.port.clone().unwrap_or_default();
    let port = match open(&name) {
        Ok(p) => p,
        Err(e) => {
            eprintln!("logget: {name}: {e}");
            return ExitCode::from(2);
        }
    };
    match a.what {
        What::Stream => {
            return report(capture(
                Serial(port),
                Some(a.out.as_deref().unwrap_or("stream.oxl")),
                a.seconds,
                a.status,
                a.gcs,
                &a.script,
            ));
        }
        What::Watch => {
            return report(capture(
                Serial(port),
                None,
                a.seconds,
                true,
                a.gcs,
                &a.script,
            ));
        }
        _ => {}
    }
    let mut c = Client::new(Serial(port), a.set);
    let r = run(&mut c, &a);
    // Always end the session: the vehicle logs again.
    let _ = c.end();
    match r {
        Ok(()) => ExitCode::SUCCESS,
        Err(e) => {
            eprintln!("logget: {e}");
            ExitCode::from(1)
        }
    }
}

fn run(c: &mut Client<Serial>, a: &Args) -> io::Result<()> {
    let list = c.list()?;
    if let What::List = a.what {
        if list.is_empty() {
            println!("no logs (disarmed? flash present?)");
        }
        for e in &list {
            let last = if e.id as usize + 1 == list.len() {
                "  (this boot)"
            } else {
                ""
            };
            println!("log {:>3}  {:>9} B{last}", e.id, e.size);
        }
        return Ok(());
    }
    let e = match a.what {
        What::Id(id) => list.iter().find(|e| e.id == id).copied(),
        _ => list.last().copied(),
    }
    .ok_or_else(|| io::Error::new(io::ErrorKind::NotFound, "no such log on the vehicle"))?;
    let out = a.out.clone().unwrap_or_else(|| format!("log-{}.oxl", e.id));
    let t0 = Instant::now();
    let mut shown = 0u64;
    let mut st = Stats::default();
    let bytes = c.download(
        e.id,
        e.size,
        |r, total| {
            if r * 20 / total.max(1) != shown {
                shown = r * 20 / total.max(1);
                eprint!("\r{:>9} / {total} B", r);
            }
        },
        &mut st,
    )?;
    eprintln!();
    std::fs::write(&out, &bytes)?;
    let s = t0.elapsed().as_secs_f32().max(0.001);
    #[allow(clippy::cast_precision_loss, reason = "a display value")]
    let rate = bytes.len() as f32 / 1024.0 / s;
    println!(
        "log {} -> {out}: {} B in {s:.1} s ({rate:.1} KB/s), {} requests, {} repeats ignored",
        e.id,
        bytes.len(),
        st.requests,
        st.ignored
    );
    Ok(())
}

fn report(r: io::Result<()>) -> ExitCode {
    match r {
        Ok(()) => ExitCode::SUCCESS,
        Err(e) => {
            eprintln!("logget: {e}");
            ExitCode::from(1)
        }
    }
}

/// The `.oxl` files of a stream: `stream.oxl`, then `stream.2.oxl`, ...
/// for each further log (the vehicle rebooted).
struct Files {
    base: String,
    n: u32,
    file: Option<File>,
    names: Vec<String>,
}

impl Files {
    fn new(base: &str) -> Self {
        Self {
            base: base.to_owned(),
            n: 0,
            file: None,
            names: Vec::new(),
        }
    }

    fn write(&mut self, frame: &[u8], new_log: bool) -> io::Result<()> {
        if self.file.is_none() || new_log {
            self.n += 1;
            let name = if self.n == 1 {
                self.base.clone()
            } else {
                let stem = self.base.strip_suffix(".oxl").unwrap_or(&self.base);
                format!("{stem}.{}.oxl", self.n)
            };
            self.file = Some(File::create(&name)?);
            self.names.push(name);
        }
        match self.file.as_mut() {
            Some(f) => f.write_all(frame),
            None => Ok(()),
        }
    }
}

fn summary(st: &StreamStats, files: &Files) -> String {
    format!(
        "{} B, {} frames in {} messages; gaps {} ({} messages lost, {} frames cut); \
         vehicle drop notes {}; skipped before the header {}, repeated headers {} -> {}",
        st.bytes,
        st.frames,
        st.messages,
        st.gaps,
        st.lost,
        st.cut,
        st.notes,
        st.before_header,
        st.repeated_headers,
        if files.names.is_empty() {
            "no file".to_owned()
        } else {
            files.names.join(", ")
        }
    )
}

/// `--tlog`: the LOGGING_DATA a ground station recorded, as `.oxl`.
fn from_tlog(path: &str, out: Option<&str>) -> io::Result<()> {
    let data = std::fs::read(path)?;
    let (msgs, ts) = tlog_logging_data(&data);
    let base = out.map_or_else(
        || {
            let stem = path.strip_suffix(".tlog").unwrap_or(path);
            format!("{stem}.oxl")
        },
        str::to_owned,
    );
    let mut files = Files::new(&base);
    let mut asm = Assembler::new();
    let mut err = Ok(());
    for m in &msgs {
        asm.feed(m, &mut |f, new| {
            if err.is_ok() {
                err = files.write(f, new);
            }
        });
    }
    err?;
    println!(
        "{path}: {} records, {} LOGGING_DATA, {} bytes skipped",
        ts.records, ts.logging_data, ts.skipped
    );
    println!("{}", summary(&asm.stats(), &files));
    if files.names.is_empty() {
        return Err(io::Error::new(
            io::ErrorKind::NotFound,
            "no log header in the stream (was the vehicle's LOG_DEST the USB stream?)",
        ));
    }
    Ok(())
}

/// `--stream` (`out` given): asks for a start, then writes the stream
/// until Enter or `seconds`. `--watch` (no `out`): asks for a stop (the
/// board's control loop keeps logging, nothing is queued or sent: the
/// baseline of the bench timing test) and only reports.
fn capture(
    mut link: Serial,
    out: Option<&str>,
    seconds: Option<u64>,
    status: bool,
    gcs: bool,
    script: &[(f32, CommandLong)],
) -> io::Result<()> {
    let ask = CommandLong {
        command: if out.is_some() {
            cmd::LOGGING_START
        } else {
            cmd::LOGGING_STOP
        },
        target_system: 1,
        target_component: 1,
        ..CommandLong::default()
    };
    let mut b = [0u8; MAX_FRAME_LEN];
    let n = encode(&ask, 0, GROUND, &mut b);
    link.send(&b[..n])?;
    let stop = Arc::new(AtomicBool::new(false));
    if seconds.is_none() {
        let s = stop.clone();
        let _ = std::thread::spawn(move || {
            let mut line = String::new();
            let _ = io::stdin().read_line(&mut line);
            s.store(true, Ordering::Relaxed);
        });
        match out {
            Some(o) => eprintln!("capturing the log stream into {o}; press Enter to stop"),
            None => eprintln!("stream stopped, watching; press Enter to stop"),
        }
    }
    let t0 = Instant::now();
    let until = seconds.map(|s| t0 + Duration::from_secs(s));
    let mut files = Files::new(out.unwrap_or(""));
    let mut asm = Assembler::new();
    let mut parser = Parser::new();
    let mut rx = [0u8; 512];
    let mut shown = t0;
    let mut err = Ok(());
    // Telemetry heard in the running second: ATTITUDE, HEARTBEAT.
    let (mut att, mut hb) = (0u32, 0u32);
    // Bench script: a ground station's heartbeat and timed commands.
    let mut beat = t0;
    let mut seq: u8 = 1;
    let mut sent = vec![false; script.len()];
    while !stop.load(Ordering::Relaxed) && until.is_none_or(|u| Instant::now() < u) {
        if gcs && beat.elapsed() >= Duration::from_millis(500) {
            beat = Instant::now();
            let h = Heartbeat {
                mav_type: 6,
                autopilot: 8,
                system_status: 4,
                mavlink_version: 3,
                ..Heartbeat::default()
            };
            let n = encode(&h, seq, GROUND, &mut b);
            seq = seq.wrapping_add(1);
            link.send(&b[..n])?;
        }
        for (k, (at, c)) in script.iter().enumerate() {
            if !sent[k] && t0.elapsed().as_secs_f32() >= *at {
                sent[k] = true;
                let n = encode(c, seq, GROUND, &mut b);
                seq = seq.wrapping_add(1);
                link.send(&b[..n])?;
                eprintln!(
                    "  -> command {} ({}, {}, {})",
                    c.command, c.param1, c.param2, c.param3
                );
            }
        }
        let k = link.0.read(&mut rx)?;
        for &byte in &rx[..k] {
            let Some(f) = parser.push(byte) else {
                continue;
            };
            if let Some(m) = f.parse::<LoggingData>() {
                if out.is_some() {
                    asm.feed(&m, &mut |fr, new| {
                        if err.is_ok() {
                            err = files.write(fr, new);
                        }
                    });
                }
            } else if f.msgid == Attitude::ID {
                att += 1;
            } else if f.msgid == Heartbeat::ID {
                hb += 1;
            } else if let Some(a) = f.parse::<CommandAck>() {
                if a.command != ask.command {
                    eprintln!("  <- ack {} result {}", a.command, a.result);
                }
                if a.command == ask.command && a.result != 0 {
                    eprintln!(
                        "logget: the vehicle refused the stream {} (result {}): \
                         is LOG_DEST the USB stream (2) and LOG_MODE not 0?",
                        if out.is_some() { "start" } else { "stop" },
                        a.result
                    );
                }
            } else if let Some(t) = f.parse::<StatusText>()
                && status
            {
                eprintln!("  {}", t.text.as_str().unwrap_or("?"));
            }
        }
        std::mem::replace(&mut err, Ok(()))?;
        if shown.elapsed() >= Duration::from_secs(1) {
            shown = Instant::now();
            let st = asm.stats();
            eprintln!(
                "{:>5.0} s  {} B  {} frames  gaps {}  drop notes {}  attitude {att}/s heartbeat {hb}/s",
                t0.elapsed().as_secs_f32(),
                st.bytes,
                st.frames,
                st.gaps,
                st.notes
            );
            (att, hb) = (0, 0);
        }
    }
    if out.is_none() {
        return Ok(());
    }
    if let Some(f) = files.file.as_mut() {
        f.flush()?;
    }
    let st = asm.stats();
    let s = t0.elapsed().as_secs_f32().max(0.001);
    #[allow(clippy::cast_precision_loss, reason = "a display value")]
    let rate = st.bytes as f32 / s;
    println!("{} ({rate:.0} B/s over {s:.1} s)", summary(&st, &files));
    if st.messages == 0 {
        return Err(io::Error::new(
            io::ErrorKind::TimedOut,
            "no LOGGING_DATA received (LOG_DEST 2 on the vehicle? another program on the port?)",
        ));
    }
    Ok(())
}
