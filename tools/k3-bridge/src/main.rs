// SPDX-License-Identifier: BSD-3-Clause
//! `k3-bridge [--ctrl DEV] [--addr N] [--bind ADDR] [--to ADDR]`: forwards
//! MAVLink between the K3 flight controller's RPMsg endpoint and UDP.
//!
//! - `--ctrl`: the `rpmsg_ctrl` device of the R5F's virtio channel
//!   (default `/dev/rpmsg_ctrl0`).
//! - `--addr`: the flight controller's endpoint address (default 14,
//!   `link/transport_k3.rs`).
//! - `--bind`: the UDP address to listen on (default `0.0.0.0:14550`, the
//!   ground stations' MAVLink port): a ground station that sends here is
//!   answered.
//! - `--to`: a ground station to send to before it has sent anything (for
//!   one that only listens).

use std::net::SocketAddr;
use std::process::ExitCode;

/// What the command line asks for.
struct Args {
    ctrl: String,
    addr: u32,
    bind: SocketAddr,
    to: Option<SocketAddr>,
}

fn parse() -> Result<Args, String> {
    let mut a = Args {
        ctrl: "/dev/rpmsg_ctrl0".into(),
        addr: 14,
        bind: SocketAddr::from(([0, 0, 0, 0], 14550)),
        to: None,
    };
    let mut it = std::env::args().skip(1);
    while let Some(k) = it.next() {
        let v = it.next().ok_or_else(|| format!("{k}: no value"))?;
        match k.as_str() {
            "--ctrl" => a.ctrl = v,
            "--addr" => a.addr = v.parse().map_err(|e| format!("--addr {v}: {e}"))?,
            "--bind" => a.bind = v.parse().map_err(|e| format!("--bind {v}: {e}"))?,
            "--to" => a.to = Some(v.parse().map_err(|e| format!("--to {v}: {e}"))?),
            _ => return Err(format!("unknown option {k}")),
        }
    }
    Ok(a)
}

fn main() -> ExitCode {
    let args = match parse() {
        Ok(a) => a,
        Err(e) => {
            eprintln!(
                "k3-bridge: {e}\nusage: k3-bridge [--ctrl DEV] [--addr N] [--bind ADDR] [--to ADDR]"
            );
            return ExitCode::from(2);
        }
    };
    match run(&args) {
        Ok(()) => ExitCode::SUCCESS,
        Err(e) => {
            eprintln!("k3-bridge: {e}");
            ExitCode::FAILURE
        }
    }
}

#[cfg(target_os = "linux")]
fn run(a: &Args) -> std::io::Result<()> {
    use std::net::UdpSocket;
    use std::sync::Arc;

    use k3_bridge::forward::{Peer, down_once, up_once};
    use k3_bridge::rpmsg::Endpoint;

    let mut rx = Endpoint::open(std::path::Path::new(&a.ctrl), "k3-bridge", a.addr)?;
    let mut tx = rx.try_clone()?;
    let udp = UdpSocket::bind(a.bind)?;
    // A timeout on the up direction's wait, so a failed down direction
    // (the core stopped) ends the bridge within a second.
    udp.set_read_timeout(Some(std::time::Duration::from_secs(1)))?;
    let down_udp = udp.try_clone()?;
    let peer = Arc::new(Peer::new(a.to));
    let down_peer = Arc::clone(&peer);
    eprintln!(
        "k3-bridge: {} address {} <-> udp {}",
        a.ctrl, a.addr, a.bind
    );
    let down = std::thread::spawn(move || -> std::io::Result<()> {
        loop {
            down_once(&mut rx, &down_udp, &down_peer)?;
        }
    });
    loop {
        if down.is_finished() {
            return down
                .join()
                .unwrap_or_else(|_| Err(std::io::Error::other("down thread panicked")));
        }
        match up_once(&udp, &mut tx, &peer) {
            Ok(_) => {}
            Err(e)
                if matches!(
                    e.kind(),
                    std::io::ErrorKind::WouldBlock | std::io::ErrorKind::TimedOut
                ) => {}
            Err(e) => return Err(e),
        }
    }
}

#[cfg(not(target_os = "linux"))]
fn run(_: &Args) -> std::io::Result<()> {
    Err(std::io::Error::other(
        "runs on the board's Linux (the R5F's RPMsg endpoint); build it there",
    ))
}
