// SPDX-License-Identifier: BSD-3-Clause
//! The download catalog and server.

use super::*;
use crate::download::{CHUNK, Catalog, Reply, Request, Server};

/// Boots `flights` flights of `frames` frames of `len` bytes each; the
/// frames written, per flight.
fn flights(s: Mem, sizes: &[(usize, usize)]) -> (Mem, Vec<Vec<Vec<u8>>>) {
    let mut s = s;
    let mut written = Vec::new();
    for (i, &(frames, len)) in sizes.iter().enumerate() {
        let mut w = FlightWriter::open(s, 2).unwrap().unwrap();
        let mut fl = Vec::new();
        for k in 0..frames {
            let f = frame_of(kind::BLOCK, u8::try_from((i * 31 + k) % 251).unwrap(), len);
            assert_eq!(w.append(&f, true).unwrap(), Appended::Written);
            fl.push(f);
        }
        written.push(fl);
        s = w.into_inner();
    }
    (s, written)
}

fn download(c: &Catalog<16>, s: &mut Mem, id: usize) -> Vec<u8> {
    let size = c.entry(id).unwrap().size as usize;
    let mut out = alloc::vec![0u8; size];
    // Odd piece sizes cross unit ends.
    let mut ofs = 0;
    while ofs < size {
        let k = (size - ofs).min(333);
        let n = c
            .read(s, id, u32::try_from(ofs).unwrap(), &mut out[ofs..ofs + k])
            .unwrap();
        assert_eq!(n, k);
        ofs += k;
    }
    out
}

fn frames_in(bytes: &[u8]) -> Vec<Vec<u8>> {
    let base = bytes.as_ptr() as usize;
    Frames::new(bytes)
        .map(|f| {
            let start = f.payload.as_ptr() as usize - base - 5;
            bytes[start..start + f.payload.len() + FRAME_OVERHEAD].to_vec()
        })
        .collect()
}

#[test]
fn the_catalog_lists_flights_oldest_first_and_reads_them_back_exactly() {
    let (mut s, written) = flights(new_mem(), &[(5, 1000), (12, 700), (3, 100)]);
    let mut c: Catalog<16> = Catalog::new();
    c.scan(&mut s).unwrap();
    assert_eq!(c.len(), 3);
    for (id, frames) in written.iter().enumerate() {
        let e = c.entry(id).unwrap();
        assert_eq!(e.flight, u32::try_from(id).unwrap() + 1);
        let bytes = download(&c, &mut s, id);
        assert_eq!(&frames_in(&bytes), frames, "log {id}");
        // Only erased padding between frames; the size ends at the last
        // frame of the last unit.
        assert!(bytes.ends_with(frames.last().unwrap()));
        let mut it = Frames::new(&bytes);
        while it.next().is_some() {}
        let padding = bytes.len() - frames.iter().map(Vec::len).sum::<usize>();
        assert_eq!((it.damaged(), it.erased()), (0, padding));
        if frames.len() > 4 {
            assert!(padding > 0, "log {id} spans units");
        }
    }
    assert!(c.entry(3).is_none());
    let mut b = [0u8; 8];
    assert_eq!(c.read(&mut s, 3, 0, &mut b).unwrap(), 0);
    let size = c.entry(0).unwrap().size;
    assert_eq!(c.read(&mut s, 0, size, &mut b).unwrap(), 0);
}

#[test]
fn a_flight_with_inputs_off_downloads_in_write_order() {
    let mut w = FlightWriter::open(new_mem(), 2).unwrap().unwrap();
    let block = frame_of(kind::BLOCK, 1, 1000);
    while w.inputs_on() {
        w.append(&block, true).unwrap();
    }
    for i in 0..100u32 {
        let f = frame_of(kind::OUTPUTS, u8::try_from(i % 251).unwrap(), 300);
        w.append(&f, false).unwrap();
    }
    let mut s = w.into_inner();
    let mut c: Catalog<16> = Catalog::new();
    c.scan(&mut s).unwrap();
    assert_eq!(c.len(), 1);
    assert_eq!(c.entry(0).unwrap().units, 16);
    let bytes = download(&c, &mut s, 0);
    let frames: Vec<_> = Frames::new(&bytes).collect();
    assert_eq!(frames[0].kind, kind::BLOCK);
    let last = frames.last().unwrap();
    assert_eq!((last.kind, last.payload[0]), (kind::OUTPUTS, 99));
    // The same bytes as the store's own reader, without the unit heads.
    assert_eq!(kinds(&bytes), kinds(&read_flight(&mut s, 1)));
}

#[test]
fn a_damaged_last_frame_is_kept_not_cut() {
    let (mut s, written) = flights(new_mem(), &[(2, 500)]);
    // A frame cut off by a power loss right after the last one.
    let end = 16 + written[0].iter().map(Vec::len).sum::<usize>();
    let cut = &frame_of(kind::BLOCK, 9, 400)[..200];
    s.write(Region::Log, u32::try_from(end).unwrap(), cut)
        .unwrap();
    let mut c: Catalog<16> = Catalog::new();
    c.scan(&mut s).unwrap();
    // Its length field still claims 400 bytes: the size covers the claim
    // (erased bytes after the cut), never less than was written.
    let size = c.entry(0).unwrap().size as usize;
    assert!((end - 16 + 200..=end - 16 + 409).contains(&size), "{size}");
    // Garbage that is no frame start: kept up to its last byte.
    s.write(Region::Log, u32::try_from(end + 409).unwrap(), &[0x11; 7])
        .unwrap();
    c.scan(&mut s).unwrap();
    assert_eq!(c.entry(0).unwrap().size as usize, end - 16 + 409 + 7);
}

#[test]
fn an_empty_storage_answers_with_no_logs() {
    let mut s = new_mem();
    let mut srv: Server<16> = Server::new();
    srv.request(
        Request::List {
            start: 0,
            end: 0xFFFF,
        },
        &mut s,
    )
    .unwrap();
    assert!(srv.active());
    assert_eq!(
        srv.next_reply(&mut s).unwrap(),
        Some(Reply::Entry {
            id: 0,
            num_logs: 0,
            last_log_num: 0,
            size: 0
        })
    );
    assert_eq!(srv.next_reply(&mut s).unwrap(), None);
}

fn collect(srv: &mut Server<16>, s: &mut Mem) -> Vec<Reply> {
    core::iter::from_fn(|| srv.next_reply(s).unwrap()).collect()
}

#[test]
fn the_server_lists_entries_and_streams_data_in_chunks() {
    let (mut s, written) = flights(new_mem(), &[(4, 300), (6, 250)]);
    let mut srv: Server<16> = Server::new();
    srv.request(
        Request::List {
            start: 0,
            end: 0xFFFF,
        },
        &mut s,
    )
    .unwrap();
    let entries = collect(&mut srv, &mut s);
    assert_eq!(entries.len(), 2);
    let Reply::Entry {
        id,
        num_logs,
        last_log_num,
        size,
    } = entries[1]
    else {
        panic!("not an entry")
    };
    assert_eq!((id, num_logs, last_log_num), (1, 2, 1));
    let want: Vec<u8> = written[1].concat();
    assert_eq!(size as usize, want.len());

    srv.request(
        Request::Data {
            id: 1,
            ofs: 0,
            count: u32::MAX,
        },
        &mut s,
    )
    .unwrap();
    let mut got = Vec::new();
    for r in collect(&mut srv, &mut s) {
        let Reply::Data {
            id,
            ofs,
            count,
            data,
        } = r
        else {
            panic!("not data")
        };
        assert_eq!((id, ofs as usize), (1, got.len()));
        got.extend_from_slice(&data[..usize::from(count)]);
    }
    assert_eq!(got, want);
    assert_eq!(want.len().div_ceil(CHUNK), want.len() / CHUNK + 1);

    // A piece in the middle, then the end of the log.
    srv.request(
        Request::Data {
            id: 1,
            ofs: 100,
            count: 50,
        },
        &mut s,
    )
    .unwrap();
    let piece = collect(&mut srv, &mut s);
    assert_eq!(piece.len(), 1);
    assert!(matches!(
        piece[0],
        Reply::Data {
            ofs: 100,
            count: 50,
            ..
        }
    ));
    srv.request(
        Request::Data {
            id: 1,
            ofs: size,
            count: 90,
        },
        &mut s,
    )
    .unwrap();
    assert!(matches!(
        collect(&mut srv, &mut s)[..],
        [Reply::Data { count: 0, .. }]
    ));
    srv.request(Request::End, &mut s).unwrap();
    assert!(!srv.active());
    assert_eq!(srv.next_reply(&mut s).unwrap(), None);
}

#[test]
fn a_new_data_request_replaces_the_one_being_sent() {
    let (mut s, _) = flights(new_mem(), &[(4, 1000)]);
    let mut srv: Server<16> = Server::new();
    let all = Request::Data {
        id: 0,
        ofs: 0,
        count: u32::MAX,
    };
    srv.request(all, &mut s).unwrap();
    let _ = srv.next_reply(&mut s).unwrap();
    srv.request(
        Request::Data {
            id: 0,
            ofs: 900,
            count: 180,
        },
        &mut s,
    )
    .unwrap();
    let rest = collect(&mut srv, &mut s);
    assert_eq!(rest.len(), 2);
    assert!(matches!(rest[0], Reply::Data { ofs: 900, .. }));
}

#[test]
fn ids_and_sizes_stay_fixed_for_the_session() {
    let (s, _) = flights(new_mem(), &[(3, 500)]);
    let mut srv: Server<16> = Server::new();
    let mut s = s;
    srv.request(Request::List { start: 0, end: 0 }, &mut s)
        .unwrap();
    let before = srv.catalog().entry(0).unwrap();
    // A new boot writes another flight behind the session's back (the
    // firmware never does: it pauses the writer); the session keeps its
    // catalog until it ends.
    let (mut s, _) = flights(s, &[(2, 500)]);
    srv.request(
        Request::List {
            start: 0,
            end: 0xFFFF,
        },
        &mut s,
    )
    .unwrap();
    assert_eq!(collect(&mut srv, &mut s).len(), 1);
    assert_eq!(srv.catalog().entry(0).unwrap(), before);
    srv.end();
    srv.request(
        Request::List {
            start: 0,
            end: 0xFFFF,
        },
        &mut s,
    )
    .unwrap();
    assert_eq!(collect(&mut srv, &mut s).len(), 2);
}

#[test]
fn a_catalog_smaller_than_the_storage_keeps_the_newest_flights() {
    let (mut s, _) = flights(new_mem(), &[(4, 1500), (4, 1500), (4, 1500)]);
    let mut c: Catalog<4> = Catalog::new();
    c.scan(&mut s).unwrap();
    assert_eq!(c.len(), 2);
    assert_eq!(c.entry(0).unwrap().flight, 2);
    assert_eq!(c.entry(1).unwrap().flight, 3);
}
