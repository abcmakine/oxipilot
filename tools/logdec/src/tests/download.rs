// SPDX-License-Identifier: BSD-3-Clause
//! Log download end to end on the host: flights written by the board's
//! writer policy (`oxi_log::store`) on a simulated flash, served by the
//! board's download logic (`oxi_log::download::Server`) as MAVLink LOG_*
//! messages over a link that loses messages, fetched by `logget` and
//! decoded by `logdec`. The firmware adds only the USB transport and the
//! task glue around the same `Server` (build-verified, not run here).

use std::io;
use std::time::Duration;

use logget::{Client, Link, Settings, Stats};
use oxi_hal::mock::MemStorage;
use oxi_log::download::{Reply, Request, Server};
use oxi_log::store::{Appended, FlightWriter};
use oxi_log::{Frames, kind};
use oxi_mavlink::{
    Data90, Endpoint, LogData, LogEntry, LogRequestData, LogRequestEnd, LogRequestList,
    MAX_FRAME_LEN, Message, Parser, encode,
};

use super::{decode, normal_log, sitl_log, spectrum};

/// 256 KB of flash in 4 KB units (the boards' flash has 64 KB units; a
/// unit holds a whole frame, and since log schema 33 no frame grows with
/// the parameter table).
type Flash = MemStorage<0, 262_144>;

const VEHICLE: Endpoint = Endpoint {
    sysid: 1,
    compid: 1,
};

/// Writes one boot's log the way the firmware's writer does.
fn boot(s: Flash, log: &[u8]) -> Flash {
    let mut w = FlightWriter::open(s, 2).unwrap().unwrap();
    let base = log.as_ptr() as usize;
    for f in Frames::new(log) {
        let start = f.payload.as_ptr() as usize - base - 5;
        let frame = &log[start..start + f.payload.len() + oxi_log::FRAME_OVERHEAD];
        let input = !matches!(f.kind, kind::OUTPUTS | kind::NOTE);
        assert_eq!(w.append(frame, input).unwrap(), Appended::Written);
    }
    w.into_inner()
}

/// The vehicle: the download server on the flash, MAVLink in and out,
/// every `lose`th message it sends lost.
struct Vehicle {
    flash: Flash,
    srv: Server<64>,
    parser: Parser,
    out: Vec<u8>,
    sent: u32,
    lose: u32,
}

impl Vehicle {
    fn queue<M: Message>(&mut self, m: &M) {
        self.sent += 1;
        if self.lose > 0 && self.sent.is_multiple_of(self.lose) {
            return;
        }
        let mut b = [0u8; MAX_FRAME_LEN];
        let n = encode(m, 0, VEHICLE, &mut b);
        self.out.extend_from_slice(&b[..n]);
    }
}

impl Link for Vehicle {
    fn send(&mut self, bytes: &[u8]) -> io::Result<()> {
        for &b in bytes {
            let Some(f) = self.parser.push(b) else {
                continue;
            };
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
                continue;
            };
            self.srv.request(r, &mut self.flash).unwrap();
        }
        Ok(())
    }

    fn recv(&mut self, buf: &mut [u8]) -> io::Result<usize> {
        while self.out.is_empty() {
            match self.srv.next_reply(&mut self.flash).unwrap() {
                Some(Reply::Entry {
                    id,
                    num_logs,
                    last_log_num,
                    size,
                }) => self.queue(&LogEntry {
                    time_utc: 0,
                    size,
                    id,
                    num_logs,
                    last_log_num,
                }),
                Some(Reply::Data {
                    id,
                    ofs,
                    count,
                    data,
                }) => self.queue(&LogData {
                    ofs,
                    id,
                    count,
                    data: Data90(data),
                }),
                None => break,
            }
        }
        let n = self.out.len().min(buf.len());
        buf[..n].copy_from_slice(&self.out[..n]);
        self.out.drain(..n);
        Ok(n)
    }
}

fn settings() -> Settings {
    Settings {
        timeout: Duration::from_millis(200),
        retries: 5,
        target: (1, 1),
    }
}

#[test]
fn flights_download_over_a_lossy_link_and_decode_as_written() {
    // Both flights fit the 256 KB with room: at 0.5 s of SITL they filled
    // it, and two more parameters erased the first flight's start.
    let sitl = sitl_log(0.4);
    let normal = normal_log(4, false);
    let flash = boot(boot(Flash::new(4096), &sitl), &normal);
    let vehicle = Vehicle {
        flash,
        srv: Server::new(),
        parser: Parser::new(),
        out: Vec::new(),
        sent: 0,
        lose: 13,
    };
    let mut c = Client::new(vehicle, settings());
    let list = c.list().unwrap();
    assert_eq!(list.len(), 2);

    let mut st = Stats::default();
    let got = c.download(1, list[1].size, |_, _| {}, &mut st).unwrap();
    assert!(st.requests > 1, "lost chunks were asked for again: {st:?}");
    let d = decode(&got);
    let want = decode(&normal);
    assert_eq!(d.log_mode(), Some(1));
    assert_eq!(d.imu, want.imu);
    assert_eq!(d.outputs.len(), want.outputs.len());
    assert_eq!(d.counts.corrupt_bytes, 0);
    let s = spectrum::gyro_spectrum(&d.imu, d.t0(), Some(0.0), Some(1.9), 3.0).unwrap();
    assert!((s.peaks[0][0].freq_hz - 37.0).abs() < 0.3);

    let got = c
        .download(0, list[0].size, |_, _| {}, &mut Stats::default())
        .unwrap();
    let d = decode(&got);
    assert_eq!(d.log_mode(), Some(2));
    assert_eq!(d.counts.steps, decode(&sitl).counts.steps);

    c.end().unwrap();
    let v = c.into_link();
    assert!(!v.srv.active(), "LOG_REQUEST_END ends the session");
}

#[test]
fn an_empty_flash_lists_no_logs() {
    let vehicle = Vehicle {
        flash: Flash::new(4096),
        srv: Server::new(),
        parser: Parser::new(),
        out: Vec::new(),
        sent: 0,
        lose: 0,
    };
    let mut c = Client::new(vehicle, settings());
    assert!(c.list().unwrap().is_empty());
}
