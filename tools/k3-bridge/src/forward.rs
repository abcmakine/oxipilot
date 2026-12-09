// SPDX-License-Identifier: BSD-3-Clause
//! The forwarding, behind the flight controller's two halves ([`FcRx`],
//! [`FcTx`]) so it runs on any host against a stand-in: down (one RPMsg
//! message, one MAVLink frame, to the ground station's UDP address) and up
//! (a datagram's frames, one message each, to the flight controller).

use std::io;
use std::net::{SocketAddr, UdpSocket};
use std::sync::Mutex;

use crate::frames;

/// Bytes of the largest RPMsg message (Linux's 512-byte buffer less its
/// 16-byte header) and of a datagram read.
pub const MAX_MESSAGE: usize = 496;

/// The flight controller's sending half: one message at a time.
pub trait FcRx {
    /// Waits for one message; its length.
    ///
    /// # Errors
    /// The endpoint failed (the core stopped, the device went away).
    fn recv(&mut self, buf: &mut [u8]) -> io::Result<usize>;
}

/// The flight controller's receiving half: one message per call.
pub trait FcTx {
    /// Sends `msg` as one message.
    ///
    /// # Errors
    /// The endpoint failed.
    fn send(&mut self, msg: &[u8]) -> io::Result<()>;
}

/// The first message up, sent once at start. The flight controller's
/// endpoint learns the bridge's address only from a message it receives;
/// without this a ground station that only listens (waits for a
/// heartbeat before it sends) would see nothing. It is not a MAVLink frame
/// (no 0xFD or 0xFE start byte): the firmware's parser skips it.
pub const HELLO: &[u8] = b"k3-bridge";

/// Sends [`HELLO`] up, so frames start coming down before any datagram.
///
/// # Errors
/// The endpoint failed.
pub fn announce(fc: &mut impl FcTx) -> io::Result<()> {
    fc.send(HELLO)
}

/// Where frames from the flight controller go: the address given at the
/// start (`--to`), then whoever sent the latest datagram.
#[derive(Debug, Default)]
pub struct Peer(Mutex<Option<SocketAddr>>);

impl Peer {
    /// A peer known from the start, or none until a datagram comes.
    #[must_use]
    pub fn new(to: Option<SocketAddr>) -> Self {
        Self(Mutex::new(to))
    }

    /// The current peer.
    #[must_use]
    pub fn get(&self) -> Option<SocketAddr> {
        *self
            .0
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner)
    }

    fn set(&self, a: SocketAddr) {
        *self
            .0
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner) = Some(a);
    }
}

/// One message down: from the flight controller to the peer (dropped while
/// there is none). Returns the bytes forwarded.
///
/// # Errors
/// The flight controller's endpoint failed; a UDP send error is not one
/// (the peer may come back).
pub fn down_once(fc: &mut impl FcRx, udp: &UdpSocket, peer: &Peer) -> io::Result<usize> {
    let mut buf = [0u8; MAX_MESSAGE];
    let n = fc.recv(&mut buf)?;
    match (peer.get(), buf.get(..n)) {
        (Some(to), Some(msg)) if n > 0 => Ok(udp.send_to(msg, to).unwrap_or(0)),
        _ => Ok(0),
    }
}

/// One datagram up: its sender becomes the peer, and each whole frame in
/// it goes to the flight controller as one message. Returns the frames
/// forwarded.
///
/// # Errors
/// The UDP socket or the flight controller's endpoint failed.
pub fn up_once(udp: &UdpSocket, fc: &mut impl FcTx, peer: &Peer) -> io::Result<usize> {
    let mut buf = [0u8; MAX_MESSAGE];
    let (n, from) = udp.recv_from(&mut buf)?;
    peer.set(from);
    let frames = frames::split(buf.get(..n).unwrap_or(&[]));
    for f in &frames {
        fc.send(f)?;
    }
    Ok(frames.len())
}

#[cfg(test)]
mod tests {
    use std::collections::VecDeque;
    use std::time::Duration;

    use super::*;

    /// A flight controller stand-in: queued messages to give, sent ones kept.
    #[derive(Default)]
    struct Fake {
        out: VecDeque<Vec<u8>>,
        got: Vec<Vec<u8>>,
    }

    impl FcRx for Fake {
        fn recv(&mut self, buf: &mut [u8]) -> io::Result<usize> {
            let m = self
                .out
                .pop_front()
                .ok_or_else(|| io::Error::from(io::ErrorKind::BrokenPipe))?;
            buf[..m.len()].copy_from_slice(&m);
            Ok(m.len())
        }
    }

    impl FcTx for Fake {
        fn send(&mut self, msg: &[u8]) -> io::Result<()> {
            self.got.push(msg.to_vec());
            Ok(())
        }
    }

    fn frame(n: u8) -> Vec<u8> {
        let mut f = vec![0xFD, n, 0, 0, 0, 1, 1, 0, 0, 0];
        f.extend(std::iter::repeat_n(n, usize::from(n)));
        f.extend([0, 0]);
        f
    }

    fn sockets() -> (UdpSocket, UdpSocket) {
        let bridge = UdpSocket::bind("127.0.0.1:0").unwrap();
        let gcs = UdpSocket::bind("127.0.0.1:0").unwrap();
        gcs.set_read_timeout(Some(Duration::from_secs(2))).unwrap();
        bridge
            .set_read_timeout(Some(Duration::from_secs(2)))
            .unwrap();
        (bridge, gcs)
    }

    #[test]
    fn the_first_message_up_is_one_that_no_mavlink_parser_takes_as_a_frame() {
        let mut fc = Fake::default();
        announce(&mut fc).unwrap();
        assert_eq!(fc.got, vec![HELLO.to_vec()]);
        assert!(!HELLO.iter().any(|b| matches!(b, 0xFD | 0xFE)));
    }

    #[test]
    fn nothing_goes_down_before_a_peer_is_known() {
        let (bridge, _gcs) = sockets();
        let mut fc = Fake::default();
        fc.out.push_back(frame(9));
        assert_eq!(down_once(&mut fc, &bridge, &Peer::new(None)).unwrap(), 0);
    }

    #[test]
    fn a_message_goes_down_to_the_given_peer_whole() {
        let (bridge, gcs) = sockets();
        let mut fc = Fake::default();
        fc.out.push_back(frame(9));
        let peer = Peer::new(Some(gcs.local_addr().unwrap()));
        down_once(&mut fc, &bridge, &peer).unwrap();
        let mut b = [0u8; 600];
        let (n, _) = gcs.recv_from(&mut b).unwrap();
        assert_eq!(b[..n], frame(9)[..]);
    }

    #[test]
    fn a_datagram_of_two_frames_goes_up_as_two_messages_and_sets_the_peer() {
        let (bridge, gcs) = sockets();
        let d = [frame(4), frame(30)].concat();
        gcs.send_to(&d, bridge.local_addr().unwrap()).unwrap();
        let mut fc = Fake::default();
        let peer = Peer::new(None);
        assert_eq!(up_once(&bridge, &mut fc, &peer).unwrap(), 2);
        assert_eq!(fc.got, vec![frame(4), frame(30)]);
        assert_eq!(peer.get(), Some(gcs.local_addr().unwrap()));
    }

    #[test]
    fn a_failed_endpoint_ends_the_down_pump() {
        let (bridge, _gcs) = sockets();
        let mut fc = Fake::default();
        assert!(down_once(&mut fc, &bridge, &Peer::new(None)).is_err());
    }
}
