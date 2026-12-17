// SPDX-License-Identifier: BSD-3-Clause
//! The log transfer messages.

use super::*;

#[test]
fn log_message_crc_extras_are_computed_from_the_definitions() {
    let tgt = [
        ("uint8_t", "target_system", 0),
        ("uint8_t", "target_component", 0),
    ];
    let rl = [
        ("uint16_t", "start", 0),
        ("uint16_t", "end", 0),
        tgt[0],
        tgt[1],
    ];
    assert_eq!(
        crc_extra("LOG_REQUEST_LIST", &rl),
        LogRequestList::CRC_EXTRA
    );
    let le = [
        ("uint32_t", "time_utc", 0),
        ("uint32_t", "size", 0),
        ("uint16_t", "id", 0),
        ("uint16_t", "num_logs", 0),
        ("uint16_t", "last_log_num", 0),
    ];
    assert_eq!(crc_extra("LOG_ENTRY", &le), LogEntry::CRC_EXTRA);
    let rd = [
        ("uint32_t", "ofs", 0),
        ("uint32_t", "count", 0),
        ("uint16_t", "id", 0),
        tgt[0],
        tgt[1],
    ];
    assert_eq!(
        crc_extra("LOG_REQUEST_DATA", &rd),
        LogRequestData::CRC_EXTRA
    );
    let ld = [
        ("uint32_t", "ofs", 0),
        ("uint16_t", "id", 0),
        ("uint8_t", "count", 0),
        ("uint8_t", "data", 90),
    ];
    assert_eq!(crc_extra("LOG_DATA", &ld), LogData::CRC_EXTRA);
    assert_eq!(crc_extra("LOG_REQUEST_END", &tgt), LogRequestEnd::CRC_EXTRA);
    for id in [117, 118, 119, 120, 122] {
        assert!(known_crc_extra(id).is_some(), "{id}");
    }
    // LOG_ERASE (#121) is not supported: the parser skips it.
    assert_eq!(known_crc_extra(121), None);
}

#[test]
fn logging_data_crc_extra_comes_from_its_definition_and_it_round_trips() {
    let f = [
        ("uint16_t", "sequence", 0),
        ("uint8_t", "target_system", 0),
        ("uint8_t", "target_component", 0),
        ("uint8_t", "length", 0),
        ("uint8_t", "first_message_offset", 0),
        ("uint8_t", "data", 249),
    ];
    assert_eq!(crc_extra("LOGGING_DATA", &f), LoggingData::CRC_EXTRA);
    assert_eq!(known_crc_extra(266), Some(LoggingData::CRC_EXTRA));
    let mut data = [0u8; 249];
    for (i, b) in data.iter_mut().enumerate() {
        *b = u8::try_from(i).unwrap().wrapping_mul(3) | 1;
    }
    // A full payload: 255 bytes, the largest a MAVLink 2 frame carries.
    round_trip(LoggingData {
        sequence: 65535,
        target_system: 0,
        target_component: 0,
        length: 249,
        first_message_offset: 17,
        data: Data249(data),
    });
}

#[test]
fn log_messages_round_trip() {
    round_trip(LogRequestList {
        start: 0,
        end: 0xFFFF,
        target_system: 1,
        target_component: 1,
    });
    round_trip(LogEntry {
        time_utc: 0,
        size: 1_234_567,
        id: 3,
        num_logs: 4,
        last_log_num: 3,
    });
    round_trip(LogRequestData {
        ofs: 90 * 1000,
        count: u32::MAX,
        id: 2,
        target_system: 1,
        target_component: 1,
    });
    let mut data = [0u8; LOG_DATA_LEN];
    for (i, b) in data.iter_mut().enumerate() {
        *b = u8::try_from(i).unwrap().wrapping_mul(7);
    }
    round_trip(LogData {
        ofs: 900,
        id: 2,
        count: 90,
        data: Data90(data),
    });
    round_trip(LogRequestEnd {
        target_system: 1,
        target_component: 1,
    });
}

#[test]
fn a_short_last_log_chunk_keeps_its_zero_padding() {
    // A last chunk of 10 bytes: the 80 zero bytes after it are cut off the
    // wire and come back as zeros.
    let mut data = [0u8; LOG_DATA_LEN];
    data[..10].copy_from_slice(&[0xA5; 10]);
    let m = LogData {
        ofs: 180,
        id: 0,
        count: 10,
        data: Data90(data),
    };
    let mut out = [0u8; MAX_FRAME_LEN];
    let n = encode(&m, 0, OURS, &mut out);
    assert_eq!(n, HEADER_LEN + 4 + 2 + 1 + 10 + 2);
    let mut p = Parser::new();
    let f = out[..n].iter().find_map(|&b| p.push(b)).expect("frame");
    assert_eq!(f.parse::<LogData>(), Some(m));
}
