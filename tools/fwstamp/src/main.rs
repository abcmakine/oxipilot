// SPDX-License-Identifier: BSD-3-Clause
//! `fwstamp <firmware.bin>`: fills the firmware's integrity stamp in place
//! (image length and CRC-32), so the board can check its own flash at boot.

use std::process::ExitCode;

fn main() -> ExitCode {
    let Some(path) = std::env::args().nth(1) else {
        eprintln!("usage: fwstamp <firmware.bin>");
        return ExitCode::from(2);
    };
    let mut img = match std::fs::read(&path) {
        Ok(b) => b,
        Err(e) => {
            eprintln!("fwstamp: {path}: {e}");
            return ExitCode::from(2);
        }
    };
    match oxi_board::fwstamp::stamp(&mut img) {
        Ok(s) => {
            if let Err(e) = std::fs::write(&path, &img) {
                eprintln!("fwstamp: {path}: {e}");
                return ExitCode::from(2);
            }
            println!("{path}: {} bytes, crc {:08x}", s.len, s.crc);
            ExitCode::SUCCESS
        }
        Err(e) => {
            eprintln!("fwstamp: {path}: {e:?}");
            ExitCode::FAILURE
        }
    }
}
