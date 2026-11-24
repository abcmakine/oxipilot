// SPDX-License-Identifier: BSD-3-Clause
//! The bridge started from the mapping window: this same program run
//! again as `run`, with what it prints kept for the window to show.
//!
//! A second process and not a thread: the bridge stays the one thing it
//! is on the command line, and closing the window ends it. Ending it
//! sends nothing: a vehicle still armed is left to its RC-loss rule.
//!
//! Every line is also appended, with the seconds since the start, to
//! `stick-bridge.log` beside the mapping file: what the window shows is
//! gone a second later, and a link fault is read from the whole run.

use std::collections::VecDeque;
use std::fs::File;
use std::io::{BufRead, BufReader, Read, Write};
use std::path::Path;
use std::process::{Child, Command, Stdio};
use std::sync::{Arc, Mutex, PoisonError};
use std::time::Instant;

use crate::bridge::LinkSpec;

/// How many of the bridge's lines are kept.
const KEPT: usize = 8;

type Lines = Arc<Mutex<VecDeque<String>>>;
/// The log file, if it could be opened, and when the bridge started.
type Log = Arc<(Mutex<Option<File>>, Instant)>;

pub struct Bridge {
    child: Child,
    lines: Lines,
}

impl Bridge {
    /// Starts `run --map MAP --link LINK`; the link is checked first.
    pub fn start(map: &Path, link: &str) -> Result<Self, String> {
        let _ = LinkSpec::parse(link)?;
        let exe = std::env::current_exe().map_err(|e| format!("where am I: {e}"))?;
        let mut child = Command::new(exe)
            .arg("run")
            .arg("--map")
            .arg(map)
            .args(["--link", link])
            .stdin(Stdio::null())
            .stdout(Stdio::piped())
            .stderr(Stdio::piped())
            .spawn()
            .map_err(|e| format!("the bridge did not start: {e}"))?;
        let lines = Lines::default();
        let file = File::options()
            .create(true)
            .append(true)
            .open(map.with_file_name("stick-bridge.log"))
            .ok();
        let log: Log = Arc::new((Mutex::new(file), Instant::now()));
        note(&log, &format!("---- bridge started, link {link}"));
        if let Some(out) = child.stdout.take() {
            keep(out, lines.clone(), log.clone());
        }
        if let Some(err) = child.stderr.take() {
            keep(err, lines.clone(), log);
        }
        Ok(Self { child, lines })
    }

    /// Whether the bridge is still running.
    pub fn running(&mut self) -> bool {
        matches!(self.child.try_wait(), Ok(None))
    }

    /// The last lines it printed, oldest first.
    pub fn lines(&self) -> Vec<String> {
        self.lines
            .lock()
            .unwrap_or_else(PoisonError::into_inner)
            .iter()
            .cloned()
            .collect()
    }
}

impl Drop for Bridge {
    fn drop(&mut self) {
        let _ = self.child.kill();
        let _ = self.child.wait();
    }
}

/// Appends one line to the log file with the seconds since the start.
fn note(log: &Log, line: &str) {
    let mut file = log.0.lock().unwrap_or_else(PoisonError::into_inner);
    if let Some(f) = file.as_mut() {
        let _ = writeln!(f, "{:8.2} {line}", log.1.elapsed().as_secs_f32());
    }
}

/// Reads a pipe to its end on a thread of its own.
fn keep(pipe: impl Read + Send + 'static, lines: Lines, log: Log) {
    let _ = std::thread::spawn(move || {
        for line in BufReader::new(pipe).lines().map_while(Result::ok) {
            note(&log, &line);
            let mut kept = lines.lock().unwrap_or_else(PoisonError::into_inner);
            if kept.len() == KEPT {
                let _ = kept.pop_front();
            }
            kept.push_back(line);
        }
    });
}
