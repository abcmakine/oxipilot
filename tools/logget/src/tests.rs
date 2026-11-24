// SPDX-License-Identifier: BSD-3-Clause
//! Client tests against a scripted vehicle that loses messages. The
//! end-to-end test against the real vehicle side (`oxi_log::download`
//! over a flash image) is in `logdec`'s tests.

use super::*;
use oxi_mavlink::Data90;

const VEHICLE: Endpoint = Endpoint {
    sysid: 1,
    compid: 1,
};

/// A vehicle with logs in memory; `lose(n)` says whether its `n`th
/// LOG_ENTRY or LOG_DATA is lost on the way.
struct Fake {
    logs: Vec<Vec<u8>>,
    parser: Parser,
    out: Vec<u8>,
    list: Vec<u16>,
    stream: Option<(u16, usize, usize)>,
    sent: u32,
    lose: fn(u32) -> bool,
    ended: bool,
    silent: bool,
}

impl Fake {
    fn new(logs: Vec<Vec<u8>>, lose: fn(u32) -> bool) -> Self {
        Self {
            logs,
            parser: Parser::new(),
            out: Vec::new(),
            list: Vec::new(),
            stream: None,
            sent: 0,
            lose,
            ended: false,
            silent: false,
        }
    }

    fn emit<M: Message>(&mut self, m: &M) {
        self.sent += 1;
        if (self.lose)(self.sent) {
            return;
        }
        let mut b = [0u8; MAX_FRAME_LEN];
        let n = encode(m, 0, VEHICLE, &mut b);
        self.out.extend_from_slice(&b[..n]);
    }
}

impl Link for Fake {
    fn send(&mut self, bytes: &[u8]) -> io::Result<()> {
        for &b in bytes {
            let Some(f) = self.parser.push(b) else {
                continue;
            };
            if let Some(r) = f.parse::<LogRequestList>() {
                let n = u16::try_from(self.logs.len()).unwrap();
                self.list.extend(r.start..=r.end.min(n.saturating_sub(1)));
            } else if let Some(r) = f.parse::<LogRequestData>() {
                let size = self.logs[usize::from(r.id)].len();
                let ofs = r.ofs as usize;
                self.stream = Some((r.id, ofs, (ofs + r.count as usize).min(size)));
            } else if f.parse::<LogRequestEnd>().is_some() {
                self.ended = true;
            }
        }
        Ok(())
    }

    fn recv(&mut self, buf: &mut [u8]) -> io::Result<usize> {
        if self.silent {
            return Ok(0);
        }
        // A lost message does not delay the next one.
        while self.out.is_empty() && (!self.list.is_empty() || self.stream.is_some()) {
            let n = u16::try_from(self.logs.len()).unwrap();
            if n == 0 && !self.list.is_empty() {
                self.list.clear();
                self.emit(&LogEntry::default());
            } else if let Some(id) = (!self.list.is_empty()).then(|| self.list.remove(0)) {
                let size = u32::try_from(self.logs[usize::from(id)].len()).unwrap();
                self.emit(&LogEntry {
                    time_utc: 0,
                    size,
                    id,
                    num_logs: n,
                    last_log_num: n - 1,
                });
            } else if let Some((id, ofs, end)) = self.stream {
                let k = (end - ofs).min(LOG_DATA_LEN);
                let mut data = [0u8; LOG_DATA_LEN];
                data[..k].copy_from_slice(&self.logs[usize::from(id)][ofs..ofs + k]);
                self.stream = (ofs + k < end).then_some((id, ofs + k, end));
                self.emit(&LogData {
                    ofs: u32::try_from(ofs).unwrap(),
                    id,
                    count: u8::try_from(k).unwrap(),
                    data: Data90(data),
                });
            }
        }
        let n = self.out.len().min(buf.len());
        buf[..n].copy_from_slice(&self.out[..n]);
        self.out.drain(..n);
        Ok(n)
    }
}

fn fast() -> Settings {
    Settings {
        timeout: Duration::from_millis(30),
        retries: 3,
        target: (1, 1),
    }
}

fn log_of(len: usize, seed: u8) -> Vec<u8> {
    (0..len)
        .map(|i| u8::try_from(i % 253).unwrap() ^ seed)
        .collect()
}

#[test]
fn lost_entries_are_asked_for_again() {
    let logs = vec![log_of(10, 1), log_of(2000, 2), log_of(0, 3), log_of(91, 4)];
    let mut c = Client::new(Fake::new(logs.clone(), |n| n == 2 || n == 3), fast());
    let list = c.list().unwrap();
    assert_eq!(list.len(), 4);
    for (e, l) in list.iter().zip(&logs) {
        assert_eq!(e.size as usize, l.len());
    }
}

#[test]
fn a_download_with_lost_chunks_comes_back_complete() {
    let logs = vec![log_of(100_000, 9)];
    // Every 7th message is lost, and a run of 40 in the middle.
    let mut c = Client::new(
        Fake::new(logs.clone(), |n| n % 7 == 0 || (300..340).contains(&n)),
        fast(),
    );
    let e = c.list().unwrap()[0];
    let mut st = Stats::default();
    let mut last = 0;
    let got = c
        .download(
            e.id,
            e.size,
            |r, total| {
                assert!(r > last && r <= total);
                last = r;
            },
            &mut st,
        )
        .unwrap();
    assert_eq!(got, logs[0]);
    assert!(st.requests > 1, "{st:?}");
    assert_eq!(st.chunks as usize, logs[0].len().div_ceil(LOG_DATA_LEN));
    c.end().unwrap();
    assert!(c.into_link().ended);
}

#[test]
fn an_empty_vehicle_lists_nothing() {
    let mut c = Client::new(Fake::new(Vec::new(), |_| false), fast());
    assert!(c.list().unwrap().is_empty());
}

#[test]
fn a_silent_vehicle_times_out_and_does_not_hang() {
    let mut f = Fake::new(vec![log_of(1000, 0)], |_| false);
    f.silent = true;
    let mut c = Client::new(f, fast());
    let t = Instant::now();
    assert_eq!(c.list().unwrap_err().kind(), io::ErrorKind::TimedOut);
    let mut st = Stats::default();
    let e = c.download(0, 1000, |_, _| {}, &mut st).unwrap_err();
    assert_eq!(e.kind(), io::ErrorKind::TimedOut);
    assert_eq!(st.requests, 4);
    assert!(t.elapsed() < Duration::from_secs(2));
}

#[test]
fn an_empty_log_needs_no_request() {
    let mut c = Client::new(Fake::new(vec![Vec::new()], |_| false), fast());
    let mut st = Stats::default();
    assert!(c.download(0, 0, |_, _| {}, &mut st).unwrap().is_empty());
    assert_eq!(st.requests, 0);
}
