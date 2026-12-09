// SPDX-License-Identifier: BSD-3-Clause
//! The bridge's log files decode with `logdec` as it is: a log stream
//! packed as the board packs it (the USB stream's packer, one LOGGING_DATA
//! MAVLink frame per RPMsg message) goes through [`LogFiles`] and the file
//! it writes is read back by `logdec::decode`.

use std::collections::VecDeque;
use std::path::PathBuf;

use core_types::{ImuSample, Inputs, Outputs, SensorId, Timestamp, Vec3};
use k3_bridge::log_file::LogFiles;
use oxi_log::{BlockWriter, LogHeader, write_header_frames, write_outputs};
use oxi_mavlink::logging::{FrameSource, Packer};
use oxi_mavlink::{Endpoint, MAX_FRAME_LEN, encode};

const STEPS: u32 = 400;

fn header() -> LogHeader {
    LogHeader {
        loop_rate_hz: 1000.0,
        rng_seed: 1,
        vehicle: core_vehicle::Vehicle::Multirotor(core_vehicle::MultirotorParams::quad_x_2kg()),
        compliance: core_types::ComplianceConfig::regulated(),
        params: core_autopilot::params::Params::DEFAULT,
        reset_cause: core_types::ResetCause::PowerOn,
        board_outputs: 4,
        board_functions: [1, 4, 2, 3, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 33],
        platform_fault: false,
    }
}

/// The records of one boot, as the writer queues them: the header and
/// parameter frames, then a block every 10 steps with one IMU sample a
/// step, and the outputs every 40 steps.
fn records() -> Vec<Vec<u8>> {
    let mut recs = Vec::new();
    let mut b = vec![0u8; oxi_log::RECOMMENDED_BUF];
    write_header_frames(&header(), &mut b, |f| recs.push(f.to_vec())).unwrap();
    let mut block: BlockWriter<512> = BlockWriter::new();
    let mut out = Outputs::default();
    for k in 1..=STEPS {
        let t = Timestamp::from_micros(u64::from(k) * 1000);
        let imu = [ImuSample {
            t,
            id: SensorId(0),
            gyro_rps: Vec3::new(0.01, 0.0, 0.0),
            accel_mps2: Vec3::new(0.0, 0.0, -9.81),
            temp_c: 30.0,
            gyro_clipped: false,
            accel_clipped: false,
        }];
        let inputs = Inputs {
            imu: &imu,
            ..Inputs::empty()
        };
        if block.push(t, &inputs).is_err() {
            recs.push(block.finish().to_vec());
            block.push(t, &inputs).unwrap();
        }
        if k % 10 == 0 {
            recs.push(block.finish().to_vec());
        }
        if k % 40 == 0 {
            out.state.t = t;
            let n = write_outputs(&out, &mut b).unwrap();
            recs.push(b[..n].to_vec());
        }
    }
    recs
}

/// The board's queue: records taken whole, piece by piece.
struct Queue(VecDeque<Vec<u8>>, usize);

impl FrameSource for Queue {
    fn next_len(&mut self) -> Option<usize> {
        self.1 = 0;
        self.0.front().map(Vec::len)
    }

    fn take(&mut self, out: &mut [u8]) {
        let r = self.0.front().unwrap();
        out.copy_from_slice(&r[self.1..self.1 + out.len()]);
        self.1 += out.len();
        if self.1 == r.len() {
            self.0.pop_front();
            self.1 = 0;
        }
    }
}

/// The endpoint's messages for `recs`: one MAVLink LOGGING_DATA frame each.
fn messages(recs: &[Vec<u8>], packer: &mut Packer) -> Vec<Vec<u8>> {
    let mut q = Queue(recs.iter().cloned().collect(), 0);
    let mut out = Vec::new();
    let mut seq = 0u8;
    let mut f = [0u8; MAX_FRAME_LEN];
    while let Some(m) = packer.next(&mut q, (0, 0)) {
        let vehicle = Endpoint {
            sysid: 1,
            compid: 1,
        };
        let n = encode(&m, seq, vehicle, &mut f);
        seq = seq.wrapping_add(1);
        out.push(f[..n].to_vec());
    }
    out
}

fn temp_dir(name: &str) -> PathBuf {
    let d = std::env::temp_dir().join(format!("k3-bridge-{name}-{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&d);
    std::fs::create_dir_all(&d).unwrap();
    d
}

fn files_in(d: &PathBuf) -> Vec<PathBuf> {
    let mut v: Vec<PathBuf> = std::fs::read_dir(d)
        .unwrap()
        .map(|e| e.unwrap().path())
        .collect();
    v.sort();
    v
}

#[test]
fn a_boot_s_stream_becomes_one_file_that_logdec_reads_whole() {
    let dir = temp_dir("whole");
    let recs = records();
    let mut files = LogFiles::new(&dir);
    for m in messages(&recs, &mut Packer::new()) {
        files.message(&m).unwrap();
    }
    files.flush().unwrap();
    let written = files_in(&dir);
    assert_eq!(written.len(), 1);
    let bytes = std::fs::read(&written[0]).unwrap();
    assert_eq!(
        bytes,
        recs.concat(),
        "the file is the records, nothing else"
    );
    let d = logdec::decode(&bytes);
    assert_eq!(d.headers.len(), 1);
    assert_eq!(d.imu.len(), STEPS as usize);
    assert_eq!(d.outputs.len(), (STEPS / 40) as usize);
    assert_eq!(d.counts.corrupt_bytes, 0);
    assert!(!d.refused());
    assert_eq!(files.records, recs.len() as u64);
}

#[test]
fn a_lost_message_drops_the_cut_record_and_the_rest_still_decodes() {
    let dir = temp_dir("lost");
    let recs = records();
    let mut msgs = messages(&recs, &mut Packer::new());
    // A message in the middle of the IMU blocks never arrives.
    let _ = msgs.remove(msgs.len() / 2);
    let mut files = LogFiles::new(&dir);
    for m in &msgs {
        files.message(m).unwrap();
    }
    files.flush().unwrap();
    assert_eq!(files.lost_messages(), 1);
    assert_eq!(files.cut_records, 1);
    let bytes = std::fs::read(&files_in(&dir)[0]).unwrap();
    let d = logdec::decode(&bytes);
    assert_eq!(d.headers.len(), 1);
    assert_eq!(d.counts.corrupt_bytes, 0, "no half record is written");
    assert!(d.imu.len() < STEPS as usize);
    assert!(d.imu.len() >= STEPS as usize - 30);
}

#[test]
fn a_second_header_starts_a_second_file() {
    let dir = temp_dir("two");
    let recs = records();
    let mut packer = Packer::new();
    let mut files = LogFiles::new(&dir);
    for m in messages(&recs, &mut packer)
        .iter()
        .chain(&messages(&recs, &mut packer))
    {
        files.message(m).unwrap();
    }
    files.flush().unwrap();
    let written = files_in(&dir);
    assert_eq!(written.len(), 2);
    for f in written {
        let d = logdec::decode(&std::fs::read(f).unwrap());
        assert_eq!(d.headers.len(), 1);
        assert_eq!(d.imu.len(), STEPS as usize);
    }
}

#[test]
fn records_before_any_header_are_not_written() {
    let dir = temp_dir("orphan");
    let recs = records();
    let without_header: Vec<Vec<u8>> = recs
        .into_iter()
        .filter(|r| r[2] != oxi_log::kind::HEADER)
        .collect();
    let mut files = LogFiles::new(&dir);
    for m in messages(&without_header, &mut Packer::new()) {
        files.message(&m).unwrap();
    }
    assert!(files_in(&dir).is_empty());
    assert_eq!(files.orphan_records, without_header.len() as u64);
    assert!(files.current().is_none());
}
