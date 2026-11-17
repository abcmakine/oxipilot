// SPDX-License-Identifier: Apache-2.0
//! Flight-log download over MAVLink.
//!
//! ```text
//! logget --port COM7 --list                  the logs on the vehicle
//! logget --port COM7 --last [--out FILE]     the newest log (this boot)
//! logget --port COM7 --id N [--out FILE]     log N (default FILE: log-N.oxl)
//!        [--timeout-ms 500] [--retries 20]
//! ```
//!
//! The vehicle answers only while disarmed and does not log while a
//! download runs; `logget` ends the session (LOG_REQUEST_END) when it is
//! done or fails. The file is the flight's log frames as `logdec` reads
//! them. Exit code: 0 done, 1 the vehicle did not answer or the log stayed
//! incomplete, 2 bad arguments or the port could not be opened.

use std::fs::{File, OpenOptions};
use std::io::{self, Read, Write};
use std::process::ExitCode;
use std::time::{Duration, Instant};

use logget::{Client, Link, Settings, Stats};

const USAGE: &str = "usage: logget --port PORT (--list | --last | --id N) [--out FILE] [--timeout-ms MS] [--retries N]";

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
}

struct Args {
    port: String,
    what: What,
    out: Option<String>,
    set: Settings,
}

fn args() -> Result<Args, String> {
    let mut port = None;
    let mut what = None;
    let mut out = None;
    let mut set = Settings::default();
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
    Ok(Args {
        port: port.ok_or("--port is required")?,
        what: what.ok_or("one of --list, --last, --id N")?,
        out,
        set,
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
    let port = match open(&a.port) {
        Ok(p) => p,
        Err(e) => {
            eprintln!("logget: {}: {e}", a.port);
            return ExitCode::from(2);
        }
    };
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
