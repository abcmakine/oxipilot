// SPDX-License-Identifier: BSD-3-Clause
//! The K3 family's link to Linux (ADR-0059 Decision 7): RPMsg over the
//! remoteproc virtio device, through embassy-k3's router.
//!
//! Two endpoints: the MAVLink link (a message is one MAVLink frame each
//! way) and the flight log (ADR-0059 Decision 9). Linux opens the conversation (the bridge's first write), which
//! tells the endpoint its peer. [`run`] sets the channel up and dispatches
//! received messages; it is a task of its own on the I/O executor.

use embassy_k3::rpmsg::{Endpoint, EndpointError, Router};
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;

pub use embassy_k3::rpmsg::{Error, MAX_PAYLOAD};

/// Messages a received endpoint holds before the router drops new ones.
const QUEUE: usize = 8;

/// Endpoints of this core: the MAVLink link and the flight log.
const ENDPOINTS: usize = 2;

/// The router of this core's endpoints.
static ROUTER: Router<CriticalSectionRawMutex, ENDPOINTS, QUEUE> = Router::new();

/// Sets the channel up once Linux's virtio device is ready, then hands each
/// received message to its endpoint. Never returns.
pub async fn run() -> ! {
    ROUTER.run().await
}

/// One endpoint of [`ROUTER`].
pub struct Link {
    ep: Endpoint<'static, CriticalSectionRawMutex, QUEUE>,
}

impl Link {
    /// Claims local address `addr` and announces it to Linux's name service
    /// as `name`; waits until [`run`] has set the channel up.
    ///
    /// # Errors
    /// The address is reserved or taken, or the announcement could not be
    /// sent (Linux has posted no buffer yet).
    pub async fn open(name: &str, addr: u32) -> Result<Self, EndpointError> {
        Ok(Self {
            ep: ROUTER.endpoint(name, addr).await?,
        })
    }

    /// Waits until Linux has sent the first message.
    pub async fn wait_connection(&mut self) {
        self.ep.wait_connection().await;
    }

    /// One received message into `buf` (at least [`MAX_PAYLOAD`] long, or
    /// the rest of the message is lost); its length.
    pub async fn recv(&mut self, buf: &mut [u8]) -> usize {
        self.ep.recv(buf).await
    }

    /// Sends `data` (at most [`MAX_PAYLOAD`] bytes) as one message.
    ///
    /// # Errors
    /// Too large, no free buffer from Linux, or no peer yet.
    pub async fn send(&mut self, data: &[u8]) -> Result<(), Error> {
        self.ep.send(data).await
    }

    /// The local address.
    #[must_use]
    pub fn addr(&self) -> u32 {
        self.ep.addr()
    }

    /// The peer's address, once Linux has written.
    #[must_use]
    pub fn remote(&self) -> Option<u32> {
        self.ep.remote()
    }

    /// Messages dropped because the receive queue was full.
    #[must_use]
    pub fn dropped(&self) -> u32 {
        self.ep.dropped()
    }
}
