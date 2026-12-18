// SPDX-License-Identifier: BSD-3-Clause

use super::*;

const MANIFEST: &str = include_str!("../../../drivers/manifest.toml");

fn image_of(board_path: &str) -> std::vec::Vec<u8> {
    let mcu = crate::mcu::parse(include_str!("../../../../mcu/stm32f405.toml")).unwrap();
    let text = std::fs::read_to_string(board_path).unwrap();
    let b = crate::board::parse(&text).unwrap();
    let d = crate::drivers::DriverCatalog::parse(MANIFEST).unwrap();
    let r = crate::lint::lint(&b, &mcu, &d);
    build(&b, &mcu, &r).unwrap()
}

/// The F405 boards' images, byte for byte as they were before schema S1
/// (`tests/golden/*.oxb`, written by boardlint at 94cb832): S1 adds
/// fields that these boards do not use, so their images must not move
/// (ADR-0033 Decision 2). A deliberate format change rewrites the files
/// and says why in its PR. The GEPRC's barometer alternatives (ADR-0047
/// DM2) are an S1 record after those bytes, as `[boot]` is.
#[test]
fn the_f405_images_are_byte_identical_to_before_schema_s1() {
    for (board, golden) in [
        (
            "example-f405",
            &include_bytes!("../../tests/golden/example-f405.oxb")[..],
        ),
        (
            "geprc-f405-hd",
            &include_bytes!("../../tests/golden/geprc-f405-hd.oxb")[..],
        ),
        (
            "crazyflie-2-1",
            &include_bytes!("../../tests/golden/crazyflie-2-1.oxb")[..],
        ),
    ] {
        let path = std::format!("{}/../../boards/{board}.toml", env!("CARGO_MANIFEST_DIR"));
        let full = image_of(&path);
        // Without `[boot]` (ADR-0042 OB1) and sensor alternatives
        // (DM2): today's bytes, every one.
        let img = image_without_boot(&path);
        assert!(img == golden, "{board}: the image changed");
        assert_eq!(BoardSetup::decode(&img), Ok(BoardSetup::EMPTY), "{board}");
        let alternatives = BoardSetup::decode(&full)
            .unwrap()
            .alternatives
            .iter()
            .flatten()
            .count();
        assert_eq!(
            alternatives,
            usize::from(board == "geprc-f405-hd"),
            "{board}"
        );
        assert_eq!(boot::BootSetup::decode(&img), Ok(None), "{board}");
        // With it: the same bytes, then the boot block, which the
        // firmware's decoders do not see.
        assert!(
            full.starts_with(golden),
            "{board}: the boot block moved the image"
        );
        assert_eq!(
            BoardImage::decode(&full).map(|i| i.uid),
            BoardImage::decode(&img).map(|i| i.uid)
        );
    }
}

/// [`image_of`] with the board file's `[boot]` table and its sensors'
/// `alternatives` left out.
fn image_without_boot(board_path: &str) -> std::vec::Vec<u8> {
    let mcu = crate::mcu::load(std::path::Path::new(&std::format!(
        "{}/../../mcu/stm32f405.toml",
        env!("CARGO_MANIFEST_DIR")
    )))
    .unwrap();
    let text = std::fs::read_to_string(board_path).unwrap();
    let mut b = crate::board::parse(&text).unwrap();
    b.boot = None;
    for s in b.sensor.values_mut() {
        s.alternatives.clear();
    }
    let d = crate::drivers::DriverCatalog::parse(MANIFEST).unwrap();
    let r = crate::lint::lint(&b, &mcu, &d);
    build(&b, &mcu, &r).unwrap()
}

#[test]
fn the_boot_tables_reach_the_image_and_read_back() {
    let g = boot::BootSetup::decode(&image_of_board("geprc-f405-hd"))
        .unwrap()
        .unwrap();
    assert_eq!(g.rom_entry, 0, "button");
    assert_eq!(g.led, code("PC14"));
    assert!(g.led_active_low);
    assert_eq!((g.button, g.vbus), (NONE, NONE));
    assert_eq!(g.wait_ms, boot::WAIT_DEFAULT);
    assert_eq!(g.interim, None);
    // The Cube: after its S1 block, with the interim of stage 1.
    let img = image_of_board("cube-orange");
    assert!(BoardSetup::decode(&img).is_ok());
    let c = boot::BootSetup::decode(&img).unwrap().unwrap();
    assert_eq!(c.rom_entry, 3, "none");
    assert_eq!(
        c.interim,
        Some(boot::Interim {
            loader: 0,
            stay_register: 0,
            params: 0,
            board_id: 140,
            stay_value: 0xB007_0001,
        })
    );
}

#[test]
fn the_cubes_uart7_carries_the_traffic_receiver_by_default() {
    // DL320: the board file's default reaches the image, and the image's
    // name resolves to the traffic role the firmware starts.
    for uid in ["cube-orange", "cube-orange-plus"] {
        let img = image_of_board(uid);
        let b = BoardImage::decode(&img).unwrap();
        let u7 = b.uarts.iter().flatten().find(|u| u.instance == 7).unwrap();
        assert_eq!(u7.function.as_str(), "traffic", "{uid}");
        let f = crate::ports::UartFunction::from_name(u7.function.as_str()).unwrap();
        assert_eq!(f.role(), crate::ports::Role::Traffic, "{uid}");
        assert_eq!(crate::ports::check(f, u7.caps()), Ok(()), "{uid}");
    }
}

#[test]
fn a_damaged_boot_block_is_refused() {
    let img = image_of_board("cube-orange");
    let n = img.len();
    let mut bad = img.clone();
    bad[n - 6] ^= 1;
    assert_eq!(boot::BootSetup::decode(&bad), Err(ImageError::BadChecksum));
    assert_eq!(
        boot::BootSetup::decode(&img[..n - 2]),
        Err(ImageError::BadData)
    );
    for k in 0..n {
        let _ = boot::BootSetup::decode(&img[..k]);
    }
}

/// The image of a board file in `boards/` on its own MCU table (with
/// the family file it extends).
fn image_of_board(uid: &str) -> std::vec::Vec<u8> {
    let root = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../..");
    let text = std::fs::read_to_string(root.join(std::format!("boards/{uid}.toml"))).unwrap();
    let b = crate::board::parse(&text).unwrap();
    let mcu = crate::mcu::load(&root.join(std::format!("mcu/{}.toml", b.board.mcu))).unwrap();
    let d = crate::drivers::DriverCatalog::parse(MANIFEST).unwrap();
    let r = crate::lint::lint(&b, &mcu, &d);
    build(&b, &mcu, &r).unwrap()
}

fn code(p: &str) -> u8 {
    pin_code(crate::Pin::parse(p))
}

#[test]
fn the_cube_orange_image_carries_its_board_compass_on_spi() {
    // The compass inside the ICM-20948 (ADR-0033 BC7i): a `mag`
    // sensor on an SPI bus, at the IMU's bus and chip select.
    let img = image_of_board("cube-orange");
    let b = BoardImage::decode(&img).unwrap();
    let mag = b
        .sensors()
        .find(|s| s.family.as_str() == "mag" && b.bus_of(s).is_some_and(|x| x.kind == BusKind::Spi))
        .copied()
        .unwrap();
    assert_eq!(mag.driver.as_str(), "ak09916");
    assert_eq!(b.bus_of(&mag).map(|x| x.instance), Some(4));
    let imu = b
        .sensors()
        .find(|s| s.driver.as_str() == "icm20948")
        .unwrap();
    assert_eq!((imu.bus, imu.cs), (mag.bus, mag.cs));
    assert_eq!(mag.rotation, imu.rotation);
}

#[test]
fn the_cube_orange_round_trips_with_its_s1_block() {
    let img = image_of_board("cube-orange");
    // The base image reads as before: the S1 block is past its CRC.
    let b = BoardImage::decode(&img).unwrap();
    assert_eq!(
        (b.uid.as_str(), b.mcu.as_str()),
        ("cube-orange", "stm32h743")
    );
    assert_eq!((b.hse_mhz, b.app_offset), (24, 0));
    // Buses in key order: i2c1, i2c2, spi1, spi2, spi4. SPI DMA from
    // the pool, the third byte the DMAMUX request number.
    let spi4 = b.buses[4].unwrap();
    assert_eq!((spi4.kind, spi4.instance), (BusKind::Spi, 4));
    assert_eq!(spi4.dma[0].channel, 83);
    assert_eq!(spi4.dma[1].channel, 84);
    let imus: std::vec::Vec<&str> = b
        .sensors()
        .filter(|s| s.family.as_str() == "imu")
        .map(|s| s.driver.as_str())
        .collect();
    assert_eq!(imus, ["icm20602", "icm20948", "icm20649"]);
    assert_eq!(b.outputs.iter().flatten().count(), 6);

    let s = BoardSetup::decode(&img).unwrap();
    assert_eq!(s.supply, 0, "ldo");
    let p: std::vec::Vec<PowerSwitch> = s.power.iter().flatten().copied().collect();
    assert_eq!(
        p,
        [
            PowerSwitch {
                pin: code("PA8"),
                active_low: true,
                settle_ms: 0
            },
            PowerSwitch {
                pin: code("PE3"),
                active_low: false,
                settle_ms: 20
            },
        ]
    );
    let idle: std::vec::Vec<(u8, u8)> = s
        .idle_cs
        .iter()
        .flatten()
        .map(|i| (i.bus, i.pins[0]))
        .collect();
    assert_eq!(idle, [(2, code("PC1")), (4, code("PC15"))]);
    assert_eq!(
        s.storage[0],
        Some(Storage {
            kind: 0,
            bus: 3,
            cs: code("PD10"),
            size: 0
        })
    );
    assert_eq!(
        s.heater,
        Some(Heater {
            pin: NONE,
            active_low: false,
            coprocessor: true,
            target_c: 45
        })
    );
    // Every UART's receive stream, none shared with another or a bus.
    let rx: std::vec::Vec<UartRxDma> = s.uart_rx_dma.iter().flatten().copied().collect();
    assert_eq!(rx.len(), 5);
    let mut streams: std::vec::Vec<(u8, u8)> = rx
        .iter()
        .map(|u| (u.dma.controller, u.dma.stream))
        .chain(
            b.buses
                .iter()
                .flatten()
                .flat_map(|x| x.dma)
                .map(|d| (d.controller, d.stream)),
        )
        .filter(|&(c, _)| c != NONE)
        .collect();
    let n = streams.len();
    streams.sort_unstable();
    streams.dedup();
    assert_eq!((n, streams.len()), (11, 11));
    let gps = b
        .uarts
        .iter()
        .position(|u| u.is_some_and(|u| u.instance == 4))
        .unwrap();
    assert_eq!(
        rx.iter()
            .find(|u| usize::from(u.uart) == gps)
            .map(|u| u.dma.channel),
        Some(63)
    );
    assert!(s.alternatives.iter().all(Option::is_none));
}

#[test]
fn the_cube_orange_plus_carries_its_imu_alternatives_and_smps() {
    let img = image_of_board("cube-orange-plus");
    let b = BoardImage::decode(&img).unwrap();
    let s = BoardSetup::decode(&img).unwrap();
    assert_eq!(s.supply, 1, "direct_smps");
    let imus = b.sensors().filter(|x| x.family.as_str() == "imu").count();
    assert_eq!(imus, 2, "both IMU selects carry the alternative");
    for (i, sensor) in b.sensors().enumerate() {
        let alt = s.alternatives_of(u8::try_from(i).unwrap());
        if sensor.family.as_str() == "imu" {
            let a = alt.unwrap();
            assert_eq!(sensor.driver.as_str(), "icm42688p");
            assert_eq!(
                (a.drivers[0].as_str(), a.drivers[1].as_str()),
                ("icm45686", "")
            );
        } else {
            assert!(alt.is_none());
        }
    }
}

#[test]
fn a_bad_s1_block_is_rejected_and_a_missing_one_is_empty() {
    let base = image_without_boot(concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/../../boards/example-f405.toml"
    ));
    let with = |recs: &[u8], version: u16| {
        let mut img = base.clone();
        let start = img.len();
        img.extend_from_slice(&S1_MAGIC);
        img.extend_from_slice(&version.to_le_bytes());
        img.extend_from_slice(&u16::try_from(recs.len()).unwrap().to_le_bytes());
        img.extend_from_slice(recs);
        let crc = crc32(&img[start..]);
        img.extend_from_slice(&crc.to_le_bytes());
        img
    };
    let ok = with(&[S1_SUPPLY, 1, 3, S1_POWER, 4, 0x08, 1, 5, 0], S1_VERSION);
    let s = BoardSetup::decode(&ok).unwrap();
    assert_eq!(s.supply, 3);
    assert_eq!(
        s.power[0],
        Some(PowerSwitch {
            pin: 0x08,
            active_low: true,
            settle_ms: 5
        })
    );
    // The base decoder does not see the block.
    assert_eq!(BoardImage::decode(&ok), BoardImage::decode(&base));
    // Erased flash after the image, or nothing: no block.
    let mut erased = base.clone();
    erased.extend_from_slice(&[0xFF; 64]);
    assert_eq!(BoardSetup::decode(&erased), Ok(BoardSetup::EMPTY));
    assert_eq!(BoardSetup::decode(&base), Ok(BoardSetup::EMPTY));
    // A flipped bit, another version, an unknown tag, wrong lengths,
    // a second supply, too many entries, out-of-range indices.
    let mut bad = ok.clone();
    let at = bad.len() - 6;
    bad[at] ^= 1;
    assert_eq!(BoardSetup::decode(&bad), Err(ImageError::BadChecksum));
    assert_eq!(
        BoardSetup::decode(&with(&[], 2)),
        Err(ImageError::BadHeader)
    );
    for recs in [
        &[0x7F, 0][..],
        &[S1_SUPPLY, 2, 0, 0],
        &[S1_SUPPLY, 1, 0, S1_SUPPLY, 1, 1],
        &[S1_POWER, 3, 0x08, 1, 5],
        &[S1_IDLE_CS, 1, 2],
        &[S1_IDLE_CS, 2, 9, 0x08],
        &[S1_IDLE_CS, 2, 1, 0x08, S1_IDLE_CS, 2, 1, 0x09],
        &[S1_ALTERNATIVES, 4, 0, 2, b'a', b'b', b'c'],
        &[S1_ALTERNATIVES, 4, 9, 2, b'a', b'b'],
        &[S1_STORAGE, 7, 0, 1, NONE, 0, 0, 0, 0],
        &[S1_HEATER, 3, NONE, 0, 45],
        &[S1_HEATER, 3, 0x08, 2, 45],
        &[S1_UART_RX_DMA, 4, 8, 1, 0, 43],
        &[S1_UART_RX_DMA, 3, 0, 1, 0],
    ] {
        assert_eq!(
            BoardSetup::decode(&with(recs, S1_VERSION)),
            Err(ImageError::BadData),
            "{recs:?}"
        );
    }
    let many: std::vec::Vec<u8> = (0..5).flat_map(|i| [S1_POWER, 4, i, 0, 0, 0]).collect();
    assert_eq!(
        BoardSetup::decode(&with(&many, S1_VERSION)),
        Err(ImageError::TooMany)
    );
    let alts = [S1_ALTERNATIVES, 7, 0, 1, b'a', 1, b'b', 1, b'c'];
    assert_eq!(
        BoardSetup::decode(&with(&alts, S1_VERSION)),
        Err(ImageError::TooMany)
    );
    // A truncated block.
    let mut short = ok.clone();
    short.truncate(short.len() - 2);
    assert_eq!(BoardSetup::decode(&short), Err(ImageError::BadData));
    assert_eq!(BoardSetup::decode(b"NOPE"), Err(ImageError::BadHeader));
}

#[test]
fn geprc_board_round_trips_with_solved_resources() {
    let img = image_of(concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/../../boards/geprc-f405-hd.toml"
    ));
    let b = BoardImage::decode(&img).unwrap();
    assert_eq!(b.uid.as_str(), "geprc-f405-hd");
    assert_eq!(b.mcu.as_str(), "stm32f405");
    assert_eq!(b.hse_mhz, 8);
    assert_eq!(b.led, pin_code(crate::Pin::parse("PC14")));
    assert!(b.led_active_low);
    assert_eq!(
        b.battery_adc,
        AdcPin {
            pin: pin_code(crate::Pin::parse("PC1")),
            channel: 11
        }
    );
    assert_eq!(
        b.current_adc,
        AdcPin {
            pin: pin_code(crate::Pin::parse("PC0")),
            channel: 10
        }
    );
    let imu = b.sensors().find(|s| s.family.as_str() == "imu").unwrap();
    assert_eq!(imu.driver.as_str(), "icm42688p");
    assert_eq!(imu.cs, pin_code(crate::Pin::parse("PA15")));
    assert_eq!(imu.rotation, 2);
    let bus = b.bus_of(imu).unwrap();
    assert_eq!((bus.kind, bus.instance), (BusKind::Spi, 3));
    assert_eq!(bus.pins[0], PinAf { pin: 0x13, af: 6 }); // PB3 spi3_sck AF6
    assert_ne!(bus.dma[0], Dma::NONE);
    let baro = b.sensors().find(|s| s.family.as_str() == "baro").unwrap();
    assert_eq!(baro.addr, 0x76);
    let m: std::vec::Vec<Output> = b.outputs.iter().flatten().copied().collect();
    assert_eq!(m.len(), 4);
    assert_eq!(
        (m[0].pin.pin, m[0].pin.af, m[0].timer, m[0].channel),
        (0x08, 1, 1, 1)
    );
    assert_eq!(m[0].protocol, 4);
    assert_ne!(m[0].dma, Dma::NONE);
    let crsf = b.uarts.iter().flatten().find(|u| u.instance == 2).unwrap();
    assert_eq!(crsf.function.as_str(), "crsf");
}

#[test]
fn a_dshot_board_carries_one_capture_per_motor_port_on_dma2() {
    // GEPRC: motors on PA8, PA9, PA10 and PC8, so ports A and C.
    let img = image_of(concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/../../boards/geprc-f405-hd.toml"
    ));
    let b = BoardImage::decode(&img).unwrap();
    let c: std::vec::Vec<Capture> = b.capture.iter().flatten().copied().collect();
    assert_eq!(
        c.iter().map(|c| c.port).collect::<std::vec::Vec<_>>(),
        [0, 2]
    );
    for x in &c {
        // Only DMA2 reaches the GPIO ports on the F405; a timer that
        // has a request there (TIM1 or TIM8).
        assert_eq!(x.dma.controller, 2, "{x:?}");
        assert!(matches!(x.timer, 1 | 8), "{x:?}");
        assert!(x.request <= 4);
    }
    // Two different streams.
    assert_ne!(c[0].dma.stream, c[1].dma.stream);
    // A brushed board has none.
    let img = image_of(concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/../../boards/crazyflie-2-1.toml"
    ));
    let b = BoardImage::decode(&img).unwrap();
    assert!(b.capture.iter().all(Option::is_none));
}

#[test]
fn the_geprc_osd_is_on_its_own_spi1_with_cs_pa4() {
    let img = image_of(concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/../../boards/geprc-f405-hd.toml"
    ));
    let b = BoardImage::decode(&img).unwrap();
    let (o, bus) = b.osd().unwrap();
    assert_eq!((bus.kind, bus.instance), (BusKind::Spi, 1));
    assert_eq!(o.cs, pin_code(crate::Pin::parse("PA4")));
    assert_eq!((o.chip, o.spi_khz), (OSD_MAX7456, 10_000));
    // Nothing else on that bus.
    assert!(
        b.sensors()
            .all(|s| usize::from(s.bus) != usize::from(o.bus))
    );
    // A board without the chip has no record.
    let img = image_of(concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/../../boards/crazyflie-2-1.toml"
    ));
    assert_eq!(BoardImage::decode(&img).unwrap().osd, None);
}

#[test]
fn a_board_without_the_optional_fields_carries_no_records() {
    let img = image_of(concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/../../boards/geprc-f405-hd.toml"
    ));
    let b = BoardImage::decode(&img).unwrap();
    assert_eq!((b.app_offset, b.loop_hz), (0, 0));
    assert!(b.outputs.iter().flatten().all(|o| o.pwm_hz == 0));
    assert!(
        b.uarts
            .iter()
            .flatten()
            .all(|u| u.flow == NONE && u.baud == 0 && !u.caps().flow)
    );
}

#[test]
fn crazyflie_board_round_trips_with_its_records() {
    let img = image_of(concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/../../boards/crazyflie-2-1.toml"
    ));
    let b = BoardImage::decode(&img).unwrap();
    assert_eq!(b.uid.as_str(), "crazyflie-2-1");
    assert_eq!((b.app_offset, b.loop_hz), (0x4000, 500));
    let m: std::vec::Vec<Output> = b.outputs.iter().flatten().copied().collect();
    assert_eq!(m.len(), 4);
    assert!(m.iter().all(|o| o.protocol == 5 && o.pwm_hz == 328_125));
    assert!(m.iter().all(|o| o.dma == Dma::NONE));
    // M1 PA1 on TIM2 CH2 (AF1), M4 PB9 on TIM4 CH4 (AF2).
    assert_eq!(
        (m[0].pin.pin, m[0].pin.af, m[0].timer, m[0].channel),
        (0x01, 1, 2, 2)
    );
    assert_eq!(
        (m[3].pin.pin, m[3].pin.af, m[3].timer, m[3].channel),
        (0x19, 2, 4, 4)
    );
    let link = b.uarts.iter().flatten().find(|u| u.instance == 6).unwrap();
    assert_eq!(link.function.as_str(), "syslink");
    assert_eq!(link.flow, pin_code(crate::Pin::parse("PA4")));
    assert!(link.flow_pull_up);
    assert_eq!(link.baud, 1_000_000);
    assert!(link.caps().flow);
    let other = b.uarts.iter().flatten().find(|u| u.instance == 2).unwrap();
    assert_eq!((other.flow, other.baud), (NONE, 0));
    let imu = b.sensors().find(|s| s.family.as_str() == "imu").unwrap();
    assert_eq!((imu.driver.as_str(), imu.addr), ("bmi088", 0x18));
    assert_eq!(
        b.bus_of(imu).map(|x| (x.kind, x.instance)),
        Some((BusKind::I2c, 3))
    );
    assert!(b.sensors().all(|s| s.family.as_str() != "flash"));
    // The motor layout of the product (ADR-0030): its order and spin.
    assert_eq!(
        m.iter().map(|o| o.position).collect::<std::vec::Vec<_>>(),
        [1, 4, 2, 3]
    );
    assert!(!b.spin_reversed);
}

#[test]
fn classes_reach_the_image_only_when_not_multirotor_alone() {
    use crate::classes::{MULTIROTOR, PLANE};
    let mcu = crate::mcu::parse(include_str!("../../../../mcu/stm32f405.toml")).unwrap();
    let d = crate::drivers::DriverCatalog::parse(MANIFEST).unwrap();
    let text = std::fs::read_to_string(concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/../../boards/geprc-f405-hd.toml"
    ))
    .unwrap();
    let image = |t: &str| {
        let b = crate::board::parse(t).unwrap();
        let r = crate::lint::lint(&b, &mcu, &d);
        assert!(!r.has_errors(), "{t}");
        build(&b, &mcu, &r).unwrap()
    };
    let plain = image(&text);
    let img = BoardImage::decode(&plain).unwrap();
    assert_eq!((img.classes, img.default_class), (MULTIROTOR, MULTIROTOR));
    let with = |list: &str| text.replace("[board]\n", &std::format!("[board]\nclasses = {list}\n"));
    // Multirotor written out: the same bytes as without the field.
    assert_eq!(image(&with("[\"multirotor\"]")), plain);
    let both = image(&with("[\"plane\", \"multirotor\"]"));
    assert_ne!(both, plain);
    let img = BoardImage::decode(&both).unwrap();
    assert_eq!(
        (img.classes, img.default_class),
        (MULTIROTOR | PLANE, PLANE)
    );
}

#[test]
fn a_reversed_spin_and_bad_positions_are_read_and_refused() {
    let mcu = crate::mcu::parse(include_str!("../../../../mcu/stm32f405.toml")).unwrap();
    let d = crate::drivers::DriverCatalog::parse(MANIFEST).unwrap();
    let text = std::fs::read_to_string(concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/../../boards/crazyflie-2-1.toml"
    ))
    .unwrap()
    .replace("spin = \"frame\"", "spin = \"reversed\"");
    let b = crate::board::parse(&text).unwrap();
    let r = crate::lint::lint(&b, &mcu, &d);
    let img = BoardImage::decode(&build(&b, &mcu, &r).unwrap()).unwrap();
    assert!(img.spin_reversed);
    // A position twice, or one that is not 1..8, or too few: refused.
    for bad in ["[1, 4, 2, 2]", "[1, 4, 2, 9]", "[1, 4, 2]"] {
        let t = text.replace("[1, 4, 2, 3]", bad);
        let b = crate::board::parse(&t).unwrap();
        let r = crate::lint::lint(&b, &mcu, &d);
        assert!(
            r.diagnostics
                .iter()
                .any(|x| x.severity == crate::lint::Severity::Error
                    && x.message.contains("positions")),
            "{bad} accepted"
        );
    }
}

#[test]
fn a_record_with_an_unknown_tag_or_a_wrong_length_is_rejected() {
    let good = image_of(concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/../../boards/example-f405.toml"
    ));
    let with = |rec: &[u8]| {
        let len = usize::from(u16::from_le_bytes([good[6], good[7]]));
        let mut p = good[8..8 + len].to_vec();
        p.extend_from_slice(rec);
        let mut img = good[..4].to_vec();
        img.extend_from_slice(&VERSION.to_le_bytes());
        img.extend_from_slice(&u16::try_from(p.len()).unwrap().to_le_bytes());
        img.extend(p);
        let crc = crc32(&img);
        img.extend_from_slice(&crc.to_le_bytes());
        BoardImage::decode(&img)
    };
    assert_eq!(with(&[TAG_LOOP_HZ, 2, 0xF4, 0x01]).unwrap().loop_hz, 500);
    assert_eq!(
        with(&[TAG_LOOP_HZ, 3, 0xF4, 0x01, 0]),
        Err(ImageError::BadData)
    );
    assert_eq!(with(&[0x7F, 0]), Err(ImageError::BadData));
    assert_eq!(with(&[TAG_APP_OFFSET, 4, 0]), Err(ImageError::BadData));
    // An OSD record on a bus the image does not have, or without cs.
    assert_eq!(
        with(&[TAG_OSD, 5, 9, 0x04, 0, 0x10, 0x27]),
        Err(ImageError::BadData)
    );
    assert_eq!(
        with(&[TAG_OSD, 5, 0, NONE, 0, 0x10, 0x27]),
        Err(ImageError::BadData)
    );
    // A UART record for a UART the image does not have.
    assert_eq!(
        with(&[TAG_UART_EXTRA, 7, 9, 0x04, 1, 0, 0, 0, 0]),
        Err(ImageError::BadData)
    );
    // `example-f405` declares the USB stream: a second one is refused, a
    // further kind is taken, a short record is refused.
    let usb = [TAG_LOG_DEST, 11, 2, 2, 0, 0, 0, 0, 0, 0, 0, 0, 0];
    assert_eq!(with(&usb), Err(ImageError::BadData));
    let region = [TAG_LOG_DEST, 11, 3, 1, 0, 0, 0, 0x0E, 0x08, 0, 0, 2, 0];
    let b = with(&region).unwrap();
    assert_eq!(
        b.log_dests[1],
        Some(LogDest {
            kind: 3,
            max_mode: 1,
            default: false,
            address: 0x080E_0000,
            size: 0x2_0000,
        })
    );
    assert_eq!(with(&region[..12]), Err(ImageError::BadData));
}

#[test]
fn log_destinations_come_from_the_board_file_or_its_flash() {
    use crate::logdest::{FLASH, MODE_MAX, USB};
    let geprc = BoardImage::decode(&image_of(concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/../../boards/geprc-f405-hd.toml"
    )))
    .unwrap();
    let kinds: std::vec::Vec<(u8, u8, bool)> = geprc
        .log_destinations()
        .iter()
        .flatten()
        .map(|d| (d.kind, d.max_mode, d.default))
        .collect();
    assert_eq!(kinds, [(FLASH, MODE_MAX, true), (USB, MODE_MAX, false)]);
    // Without the records (a board file from before them): its flash.
    let mut old = geprc;
    old.log_dests = [None; MAX_LOG_DESTS];
    let implicit: std::vec::Vec<u8> = old
        .log_destinations()
        .iter()
        .flatten()
        .map(|d| d.kind)
        .collect();
    assert_eq!(implicit, [FLASH]);
    let cf = BoardImage::decode(&image_of(concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/../../boards/crazyflie-2-1.toml"
    )))
    .unwrap();
    let only: std::vec::Vec<(u8, bool)> = cf
        .log_destinations()
        .iter()
        .flatten()
        .map(|d| (d.kind, d.default))
        .collect();
    assert_eq!(only, [(USB, true)]);
    // A board with neither has none.
    let mut bare = cf;
    bare.log_dests = [None; MAX_LOG_DESTS];
    assert!(bare.log_destinations().iter().all(Option::is_none));
}

#[test]
fn corrupted_or_foreign_images_are_rejected() {
    let mut img = image_without_boot(concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/../../boards/example-f405.toml"
    ));
    assert!(BoardImage::decode(&img).is_ok());
    let last = img.len() - 6;
    img[last] ^= 1;
    assert_eq!(BoardImage::decode(&img), Err(ImageError::BadChecksum));
    assert_eq!(BoardImage::decode(b"NOPE"), Err(ImageError::BadHeader));
    assert_eq!(BoardImage::decode(&img[..20]), Err(ImageError::BadData));
}
