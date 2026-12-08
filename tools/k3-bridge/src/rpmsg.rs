// SPDX-License-Identifier: BSD-3-Clause
//! The flight controller's RPMsg endpoint on Linux: an endpoint device
//! made through `rpmsg_ctrl` (`RPMSG_CREATE_EPT_IOCTL`, as embassy-k3's
//! `tools/rpmsg_test.py` does), read and written one message per call.

use std::fs::{File, OpenOptions};
use std::io::{self, Read, Write};
use std::os::fd::AsRawFd;
use std::path::{Path, PathBuf};
use std::thread::sleep;
use std::time::Duration;

use crate::forward::{FcRx, FcTx};

/// `_IOW(0xb5, 0x1, struct rpmsg_endpoint_info)` (`linux/rpmsg.h`).
const RPMSG_CREATE_EPT_IOCTL: u64 = 0x4028_B501;
/// `RPMSG_ADDR_ANY`: Linux picks the local address.
const ADDR_ANY: u32 = 0xFFFF_FFFF;

/// `struct rpmsg_endpoint_info` (`linux/rpmsg.h`).
#[repr(C)]
struct EndpointInfo {
    name: [u8; 32],
    src: u32,
    dst: u32,
}

// SAFETY: the declaration matches glibc's `ioctl` on aarch64 Linux (the
// only target this module is built for); the call site states its own.
#[allow(unsafe_code, reason = "the C library's ioctl, declared (ADR-0032)")]
unsafe extern "C" {
    /// glibc's `ioctl` (`int ioctl(int, unsigned long, ...)`; the request
    /// is 64 bits on aarch64, the board's Linux).
    fn ioctl(fd: i32, request: u64, ...) -> i32;
}

/// The endpoint device opened for the flight controller's address.
pub struct Endpoint(File);

impl Endpoint {
    /// Creates an endpoint named `name` to remote address `dst` through
    /// `ctrl` (`/dev/rpmsg_ctrlN`), waits for its `/dev/rpmsgN` and opens it.
    ///
    /// # Errors
    /// `ctrl` could not be opened, the ioctl failed (the core not running,
    /// `rpmsg_ctrl` not loaded), or no endpoint device appeared.
    pub fn open(ctrl: &Path, name: &str, dst: u32) -> io::Result<Self> {
        let before = endpoint_devices()?;
        let c = OpenOptions::new().read(true).write(true).open(ctrl)?;
        let mut info = EndpointInfo {
            name: [0; 32],
            src: ADDR_ANY,
            dst,
        };
        let n = name.len().min(31);
        info.name[..n].copy_from_slice(&name.as_bytes()[..n]);
        // SAFETY: `c` is an open rpmsg_ctrl device and `info` the
        // `struct rpmsg_endpoint_info` this request reads.
        #[allow(unsafe_code, reason = "the endpoint-creating ioctl (ADR-0032)")]
        let r = unsafe { ioctl(c.as_raw_fd(), RPMSG_CREATE_EPT_IOCTL, &raw const info) };
        if r < 0 {
            return Err(io::Error::last_os_error());
        }
        // The device node appears, then udev sets its mode: up to 2 s.
        for _ in 0..100 {
            if let Some(dev) = endpoint_devices()?
                .into_iter()
                .find(|d| !before.contains(d))
                && let Ok(f) = OpenOptions::new().read(true).write(true).open(&dev)
            {
                return Ok(Self(f));
            }
            sleep(Duration::from_millis(20));
        }
        Err(io::Error::new(
            io::ErrorKind::NotFound,
            "no endpoint device appeared",
        ))
    }

    /// A second handle on the same endpoint, for the other direction.
    ///
    /// # Errors
    /// The descriptor could not be duplicated.
    pub fn try_clone(&self) -> io::Result<Self> {
        Ok(Self(self.0.try_clone()?))
    }
}

/// The `/dev/rpmsgN` endpoint devices now.
fn endpoint_devices() -> io::Result<Vec<PathBuf>> {
    let mut v = Vec::new();
    for e in std::fs::read_dir("/dev")? {
        let p = e?.path();
        let is_ep = p
            .file_name()
            .and_then(|n| n.to_str())
            .and_then(|n| n.strip_prefix("rpmsg"))
            .is_some_and(|rest| !rest.is_empty() && rest.bytes().all(|b| b.is_ascii_digit()));
        if is_ep {
            v.push(p);
        }
    }
    Ok(v)
}

impl FcRx for Endpoint {
    fn recv(&mut self, buf: &mut [u8]) -> io::Result<usize> {
        self.0.read(buf)
    }
}

impl FcTx for Endpoint {
    fn send(&mut self, msg: &[u8]) -> io::Result<()> {
        let n = self.0.write(msg)?;
        if n == msg.len() {
            Ok(())
        } else {
            Err(io::Error::new(io::ErrorKind::WriteZero, "message cut"))
        }
    }
}
