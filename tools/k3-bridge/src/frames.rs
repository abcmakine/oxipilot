// SPDX-License-Identifier: BSD-3-Clause
//! MAVLink frame boundaries in a byte stream: a UDP datagram may carry
//! several frames, and the flight controller takes one frame per RPMsg
//! message (`crates/firmware/src/targets/k3/transport.rs`).

/// MAVLink 2's start byte.
const STX_V2: u8 = 0xFD;
/// MAVLink 1's start byte.
const STX_V1: u8 = 0xFE;
/// MAVLink 2 header (start byte to message id) and checksum, bytes.
const V2_OVERHEAD: usize = 10 + 2;
/// MAVLink 1 header and checksum, bytes.
const V1_OVERHEAD: usize = 6 + 2;
/// A signed MAVLink 2 frame's signature, bytes.
const SIGNATURE: usize = 13;
/// MAVLink 2's "signed" incompatibility flag.
const IFLAG_SIGNED: u8 = 0x01;

/// The whole frames in `bytes`, in order. Bytes before a start byte are
/// skipped; a frame cut short at the end is left out (a datagram holds
/// whole frames).
#[must_use]
pub fn split(bytes: &[u8]) -> Vec<&[u8]> {
    let mut out = Vec::new();
    let mut at = 0;
    while at < bytes.len() {
        let Some(len) = frame_len(&bytes[at..]) else {
            at += 1;
            continue;
        };
        match bytes.get(at..at + len) {
            Some(f) => {
                out.push(f);
                at += len;
            }
            None => break,
        }
    }
    out
}

/// The length of the frame starting at `b[0]`, when `b[0]` is a start byte
/// and the header is there to read; `None` otherwise.
fn frame_len(b: &[u8]) -> Option<usize> {
    let payload = usize::from(*b.get(1)?);
    match *b.first()? {
        STX_V2 => {
            let signed = b.get(2)? & IFLAG_SIGNED != 0;
            Some(V2_OVERHEAD + payload + if signed { SIGNATURE } else { 0 })
        }
        STX_V1 => Some(V1_OVERHEAD + payload),
        _ => None,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A MAVLink 2 frame with `n` payload bytes (contents do not matter
    /// here: the bridge does not check checksums, the ends do).
    fn v2(n: u8, flags: u8) -> Vec<u8> {
        let mut f = vec![STX_V2, n, flags, 0, 7, 1, 1, 0, 0, 0];
        f.extend(std::iter::repeat_n(0xAA, usize::from(n)));
        f.extend([0x12, 0x34]);
        if flags & IFLAG_SIGNED != 0 {
            f.extend([0x55; SIGNATURE]);
        }
        f
    }

    #[test]
    fn two_frames_in_one_datagram_come_apart() {
        let a = v2(9, 0);
        let b = v2(28, 0);
        let d = [a.clone(), b.clone()].concat();
        assert_eq!(split(&d), vec![a.as_slice(), b.as_slice()]);
    }

    #[test]
    fn a_signed_frame_keeps_its_signature() {
        let a = v2(9, IFLAG_SIGNED);
        assert_eq!(split(&a), vec![a.as_slice()]);
    }

    #[test]
    fn a_mavlink_1_frame_is_one_frame() {
        let mut f = vec![STX_V1, 3, 0, 1, 1, 0, 1, 2, 3, 0x12, 0x34];
        let d = f.clone();
        assert_eq!(split(&d), vec![d.as_slice()]);
        f.truncate(5);
        assert!(split(&f).is_empty());
    }

    #[test]
    fn noise_before_a_frame_is_skipped() {
        let a = v2(4, 0);
        let d = [vec![0x00, 0x13, 0x37], a.clone()].concat();
        assert_eq!(split(&d), vec![a.as_slice()]);
    }

    #[test]
    fn a_frame_cut_short_is_not_forwarded() {
        let a = v2(20, 0);
        assert!(split(&a[..a.len() - 1]).is_empty());
        assert!(split(&[STX_V2]).is_empty());
    }
}
