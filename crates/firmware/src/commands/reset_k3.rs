// SPDX-License-Identifier: BSD-3-Clause
//! Resets by command on the K3 family (ADR-0059): none. The R5F is
//! started, stopped and restarted by Linux through remoteproc, so the
//! reboot, bootloader and replug commands are refused as unsupported
//! (`RESET_BY_COMMAND`) and neither function below is reached.

/// Reboot commands are refused: Linux restarts the R5F.
pub(crate) const RESET_BY_COMMAND: bool = false;

/// Not reached (reboots are refused). Were it reached, the outputs are cut
/// and the core waits for Linux to restart it.
pub(crate) fn reboot(_dfu: u8) -> ! {
    platform_embassy::pwm::stop_all();
    loop {
        core::hint::spin_loop();
    }
}

/// Not reached (the replug test is refused): there is no USB.
pub(crate) fn usb_attach(_on: bool) {}
