// SPDX-License-Identifier: BSD-3-Clause
//! Cuts a byte stream from the vehicle into whole MAVLink 2 frames, so
//! that each can go out as one UDP datagram (a ground station expects a
//! frame not to be split across two). Frames are cut by their length
//! field only: the router passes on what it does not know, and checking
//! is the receiver's work.

/// The MAVLink 2 start byte.
const STX: u8 = 0xFD;
/// Header (10) and checksum (2) around the payload.
const OVERHEAD: usize = 12;
/// A signed frame carries this many more bytes.
const SIGNATURE: usize = 13;

#[derive(Default)]
pub struct Framer {
    buf: Vec<u8>,
}

impl Framer {
    /// Takes bytes in; calls `out` once for each frame they complete.
    /// Bytes before a start byte are dropped.
    pub fn push(&mut self, bytes: &[u8], mut out: impl FnMut(&[u8])) {
        self.buf.extend_from_slice(bytes);
        loop {
            let Some(start) = self.buf.iter().position(|b| *b == STX) else {
                self.buf.clear();
                return;
            };
            let _ = self.buf.drain(..start);
            let (Some(&len), Some(&incompat)) = (self.buf.get(1), self.buf.get(2)) else {
                return;
            };
            let signed = if incompat & 1 == 1 { SIGNATURE } else { 0 };
            let total = OVERHEAD + usize::from(len) + signed;
            if self.buf.len() < total {
                return;
            }
            out(&self.buf[..total]);
            let _ = self.buf.drain(..total);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn frame(len: u8, fill: u8) -> Vec<u8> {
        let mut f = vec![STX, len, 0, 0, 0, 1, 1, 0, 0, 0];
        f.extend(std::iter::repeat_n(fill, usize::from(len) + 2));
        f
    }

    fn cut(pieces: &[&[u8]]) -> Vec<Vec<u8>> {
        let mut framer = Framer::default();
        let mut got = Vec::new();
        for p in pieces {
            framer.push(p, |f| got.push(f.to_vec()));
        }
        got
    }

    #[test]
    fn two_frames_in_one_read_come_out_as_two() {
        let (a, b) = (frame(9, 1), frame(3, 2));
        let both = [a.clone(), b.clone()].concat();
        assert_eq!(cut(&[&both]), vec![a, b]);
    }

    #[test]
    fn a_frame_split_across_reads_comes_out_whole() {
        let a = frame(20, 7);
        assert_eq!(cut(&[&a[..1], &a[1..5], &a[5..]]), vec![a]);
    }

    #[test]
    fn bytes_before_a_start_byte_are_dropped() {
        let a = frame(4, 9);
        let noisy = [b"boot text\r\n".as_slice(), &a].concat();
        assert_eq!(cut(&[&noisy]), vec![a]);
    }

    #[test]
    fn a_signed_frame_keeps_its_signature() {
        let mut a = frame(2, 5);
        a[2] = 1;
        a.extend([6u8; SIGNATURE]);
        assert_eq!(cut(&[&a]), vec![a]);
    }
}
