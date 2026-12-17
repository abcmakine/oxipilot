// SPDX-License-Identifier: BSD-3-Clause
//! Log transfer: LOG_* and LOGGING_DATA.

use crate::{Message, R, W};

msg!(
    /// LOG_REQUEST_LIST (#117): the ground asks for the log entries
    /// `start..=end` (`0..=0xFFFF`: all); answered with LOG_ENTRY.
    LogRequestList, id = 117, crc = 128, len = 6, {
        /// First log id.
        start: u16,
        /// Last log id (`0xFFFF`: the last one).
        end: u16,
        /// Target system.
        target_system: u8,
        /// Target component.
        target_component: u8,
    }
);

msg!(
    /// LOG_ENTRY (#118): one log on the vehicle. Ids run `0..num_logs`
    /// (Oxipilot: oldest flight first).
    LogEntry, id = 118, crc = 56, len = 14, {
        /// UTC time of the log, s (0: not known).
        time_utc: u32,
        /// Size, bytes.
        size: u32,
        /// Log id.
        id: u16,
        /// Number of logs.
        num_logs: u16,
        /// Highest log id.
        last_log_num: u16,
    }
);

msg!(
    /// LOG_REQUEST_DATA (#119): send `count` bytes of log `id` from `ofs`
    /// as LOG_DATA (a new request replaces the one being sent).
    LogRequestData, id = 119, crc = 116, len = 12, {
        /// First byte.
        ofs: u32,
        /// Bytes (`0xFFFF_FFFF`: to the end).
        count: u32,
        /// Log id.
        id: u16,
        /// Target system.
        target_system: u8,
        /// Target component.
        target_component: u8,
    }
);

/// The 90 data bytes of a LOG_DATA (`uint8_t[90]`).
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct Data90(pub [u8; 90]);

impl Default for Data90 {
    fn default() -> Self {
        Self([0; 90])
    }
}

impl Data90 {
    const fn to_le_bytes(self) -> [u8; 90] {
        self.0
    }
    const fn from_le_bytes(b: [u8; 90]) -> Self {
        Self(b)
    }
}

/// Bytes a LOG_DATA carries at most.
pub const LOG_DATA_LEN: usize = 90;

msg!(
    /// LOG_DATA (#120): a piece of a log; `count` 0 says `ofs` is at or
    /// past the end.
    LogData, id = 120, crc = 134, len = 97, {
        /// Offset of `data[0]` in the log.
        ofs: u32,
        /// Log id.
        id: u16,
        /// Valid bytes in `data` (0..=90).
        count: u8,
        /// Data.
        data: Data90,
    }
);

msg!(
    /// LOG_REQUEST_END (#122): the ground is done with log download; the
    /// vehicle may log again.
    LogRequestEnd, id = 122, crc = 203, len = 2, {
        /// Target system.
        target_system: u8,
        /// Target component.
        target_component: u8,
    }
);

/// The 249 data bytes of a LOGGING_DATA (`uint8_t[249]`).
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct Data249(pub [u8; 249]);

impl Default for Data249 {
    fn default() -> Self {
        Self([0; 249])
    }
}

impl Data249 {
    const fn to_le_bytes(self) -> [u8; 249] {
        self.0
    }
    const fn from_le_bytes(b: [u8; 249]) -> Self {
        Self(b)
    }
}

msg!(
    /// LOGGING_DATA (#266): a piece of a log streamed live (see
    /// [`logging`]); Oxipilot streams its own `.oxl` frames in it, not
    /// ULog.
    LoggingData, id = 266, crc = 193, len = 255, {
        /// Message sequence number (wraps): a gap is a lost message.
        sequence: u16,
        /// Target system (0: broadcast).
        target_system: u8,
        /// Target component (0: broadcast).
        target_component: u8,
        /// Valid bytes in `data` (0..=249).
        length: u8,
        /// Where in `data` the first log record starts
        /// ([`logging::NO_START`]: none starts in this message).
        first_message_offset: u8,
        /// Data.
        data: Data249,
    }
);
