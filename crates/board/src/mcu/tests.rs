// SPDX-License-Identifier: BSD-3-Clause

use std::format;
use std::string::{String, ToString};
use std::vec::Vec;

use super::*;

const MIN: &str = "[mcu]\nname = \"x\"\nsource = \"test\"\n";
const FLASH: &str = "[flash]\nsectors = [{ origin = 0x1000, length = 0x100 }, \
                         { origin = 0x1100, length = 0x100 }, { origin = 0x1200, length = 0x200 }]\n";

fn slots(store: &str) -> Result<[StoreSlot; 2], String> {
    parse(&format!("{MIN}{FLASH}{store}"))
        .unwrap()
        .param_slots()
}

#[test]
fn the_f405_store_is_sectors_10_and_9() {
    let m = parse(include_str!("../../../../mcu/stm32f405.toml")).unwrap();
    let s = m.param_slots().unwrap();
    assert_eq!(
        s,
        [
            StoreSlot {
                sector: 10,
                origin: 0x080C_0000,
                length: 0x2_0000
            },
            StoreSlot {
                sector: 9,
                origin: 0x080A_0000,
                length: 0x2_0000
            },
        ]
    );
    let f = m.flash.unwrap();
    assert_eq!(f.sectors.len(), 12);
    assert_eq!(f.sectors.iter().map(|s| s.length).sum::<u32>(), 1024 * 1024);
    assert!(
        f.sectors
            .windows(2)
            .all(|w| w[0].origin + w[0].length == w[1].origin),
        "sectors follow each other"
    );
}

#[test]
fn slots_come_from_the_sector_list() {
    let s = slots("[param_store]\nsectors = [2, 0]\n").unwrap();
    assert_eq!((s[0].origin, s[0].length, s[1].sector), (0x1200, 0x200, 0));
}

fn table(name: &str) -> McuDef {
    load(&std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join(format!("../../mcu/{name}.toml")))
        .unwrap()
}

/// The findings of `check_table` on `MIN` plus `extra`.
fn findings(extra: &str) -> Vec<String> {
    check_table(&parse(&format!("{MIN}{extra}")).unwrap())
}

fn finds(extra: &str, want: &str) {
    let f = findings(extra);
    assert!(f.iter().any(|m| m.contains(want)), "{want}: {f:?}");
}

#[test]
fn every_real_table_passes_its_own_checks() {
    for name in ["stm32f405", "stm32h743", "stm32h757"] {
        let m = table(name);
        assert_eq!(check_table(&m), Vec::<String>::new(), "{name}");
        assert!(
            m.mcu.family.is_some() && m.mcu.embassy_chip.is_some(),
            "{name}"
        );
    }
}

#[test]
fn each_chip_gives_its_own_rom_loader_address() {
    // The firmware jumps to this address (`platform_embassy::dfu`):
    // the F4 and H7 system memories are not at the same place.
    let rom = |name: &str| table(name).rom_loader.map(|r| r.address);
    assert_eq!(rom("stm32f405"), Some(0x1FFF_0000));
    assert_eq!(rom("stm32h743"), Some(0x1FF0_0000));
    assert_eq!(rom("esp32"), Some(0x4000_0000));
}

#[test]
fn the_esp32_table_passes_and_its_layout_resolves_without_an_id_register() {
    let m = table("esp32");
    assert_eq!(check_table(&m), Vec::<String>::new());
    assert_eq!((m.mcu.dev_id, m.mcu.dev_id_register), (Some(0), None));
    let l = crate::layout::resolve(&m).unwrap().unwrap();
    assert_eq!(l.name, "LE1");
    assert_eq!((l.oxiboot.origin, l.oxiboot.length), (0x1000, 0xF000));
    assert_eq!((l.slot_a.origin, l.slot_a.length), (0x10000, 58 * 0x10000));
    assert_eq!(l.board_image.origin, 0x3C_0000);
}

#[test]
fn a_table_of_pads_passes_and_codes_a_pad_by_its_place_in_the_table() {
    let m = table("am67a");
    assert_eq!(check_table(&m), Vec::<String>::new());
    assert!(m.named_pins());
    assert_eq!(m.pin_code("MAIN_PAD_1AC"), Some(0));
    assert_eq!(m.pin_code("MCU_PAD_004"), Some(6));
    assert_eq!(
        m.pin_code("PA5"),
        None,
        "a port pin is not a pad of this table"
    );
    // A port table keeps the port code, in the table or not.
    assert_eq!(table("stm32f405").pin_code("PA8"), Some(0x08));
    assert!(!table("stm32f405").named_pins());
}

#[test]
fn a_table_mixing_port_pins_and_pads_is_refused() {
    finds(
        "[pin.PA5]\naf = {}\n[pin.MCU_PAD_004]\naf = {}\n",
        "mixes port pins",
    );
    finds("[pin.mcu_pad]\naf = {}\n", "a pad name");
}

#[test]
fn an_id_register_without_an_id_is_refused() {
    finds(
        "dev_id_register = 0x40001000\n",
        "dev_id_register without a dev_id",
    );
}

#[test]
fn the_two_h7_tables_agree_where_the_family_file_says_and_differ_in_their_own() {
    let (a, b) = (table("stm32h743"), table("stm32h757"));
    assert_eq!(a.mcu.family.as_deref(), Some("stm32h7"));
    assert_eq!(
        (a.mcu.name.as_str(), b.mcu.name.as_str()),
        ("stm32h743", "stm32h757")
    );
    assert_eq!(a.memory, b.memory);
    assert_eq!(a.periph, b.periph);
    assert_eq!(a.reset, b.reset);
    assert_eq!(a.dma_mux, b.dma_mux);
    assert_eq!(
        a.pin.keys().collect::<Vec<_>>(),
        b.pin.keys().collect::<Vec<_>>()
    );
    assert_eq!(a.vector_table_align(), 1024);
    // Their own: one core or two, the shared region, the SMPS.
    assert_eq!((a.core.len(), b.core.len()), (1, 2));
    assert!(a.shared.is_none() && b.shared.is_some());
    let s = |m: &McuDef| m.power.as_ref().unwrap().supplies.clone();
    assert_eq!(s(&a), ["ldo", "bypass"]);
    assert!(s(&b).contains(&"direct_smps".to_string()));
    assert_eq!(a.mcu.embassy_chip.as_deref(), Some("stm32h743zi"));
}

#[test]
fn the_f405_table_keeps_the_numbers_its_code_has() {
    // The values the F4 platform code holds today (platform-embassy
    // gpio.rs, pwm.rs, watchdog.rs), which BC7c turns into constants.
    let m = table("stm32f405");
    assert_eq!(m.vector_table_align(), 512);
    assert_eq!(m.periph["gpio"].base, 0x4002_0000);
    assert_eq!(m.periph["tim8"].base, 0x4001_0400);
    assert_eq!(m.periph["iwdg"].base, 0x4000_3000);
    let r = m.reset.unwrap();
    assert_eq!(
        (r.register, r.clear, r.watchdog),
        (0x4002_3874, 24, Some(29))
    );
    assert!(m.dma_mux.is_none());
}

#[test]
fn a_multiplexer_offers_every_pool_stream_with_the_request_number() {
    let m = table("stm32h743");
    let c = m.dma_choices(&m.dma["spi4_rx"]);
    assert_eq!(c.len(), 16);
    assert_eq!(c[0].label(), "dma1.s0.r83");
    assert_eq!(c[15].label(), "dma2.s7.r83");
    assert_eq!(c[9].stream_key(), "dma2.s1");
    // Fixed slots stay as they were.
    let f = table("stm32f405");
    let c = f.dma_choices(&f.dma["spi1_rx"]);
    assert_eq!(
        c.iter().map(DmaChoice::label).collect::<Vec<_>>(),
        ["dma2.s0.c3", "dma2.s2.c3"]
    );
}

#[test]
fn a_family_file_is_read_first_and_extends_only_one_level() {
    let dir = std::env::temp_dir().join(format!("oxi-mcu-extends-{}", std::process::id()));
    std::fs::create_dir_all(dir.join("fam")).unwrap();
    std::fs::write(
        dir.join("fam/f.toml"),
        "[mcu]\nname = \"f\"\nsource = \"fam\"\nfamily = \"stm32h7\"\n[pin.PA0]\naf = { x = 1 }\n",
    )
    .unwrap();
    std::fs::write(
        dir.join("c.toml"),
        "[mcu]\nname = \"c\"\nsource = \"own\"\nextends = \"fam/f\"\n[pin.PA1]\naf = {}\n",
    )
    .unwrap();
    let m = load(&dir.join("c.toml")).unwrap();
    assert_eq!((m.mcu.name.as_str(), m.mcu.source.as_str()), ("c", "own"));
    assert_eq!(m.mcu.family.as_deref(), Some("stm32h7"));
    assert_eq!(m.pin.len(), 2, "pins merge key by key");
    std::fs::write(
        dir.join("fam/f.toml"),
        "[mcu]\nname = \"f\"\nsource = \"fam\"\nextends = \"g\"\n",
    )
    .unwrap();
    assert!(
        load(&dir.join("c.toml"))
            .unwrap_err()
            .contains("one level only")
    );
    assert!(
        load(&dir.join("none.toml"))
            .unwrap_err()
            .contains("unreadable")
    );
    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn bad_identity_fields_are_reported() {
    let id = |f: &str| format!("[mcu]\nname = \"x\"\nsource = \"t\"\n{f}\n");
    let check = |f: &str, want: &str| {
        let e = check_table(&parse(&id(f)).unwrap());
        assert!(e.iter().any(|m| m.contains(want)), "{want}: {e:?}");
    };
    check("family = \"stm32f9\"", "unknown family");
    check("embassy_chip = \"STM32H743\"", "embassy-stm32 feature name");
    check("vector_table_align = 768", "a power of two");
    check("vector_table_align = 64", "a power of two");
    assert!(check_table(&parse(&id("vector_table_align = 1024")).unwrap()).is_empty());
}

#[test]
fn bad_memory_regions_are_reported() {
    let r = |name: &str, kind: &str, o: u32, l: u32| {
        format!("[[memory]]\nname = \"{name}\"\nkind = \"{kind}\"\norigin = {o}\nlength = {l}\n")
    };
    finds(&r("dtcm", "ram", 0, 16), "a linker region name");
    finds(
        &(r("A", "ram", 0, 16) + &r("A", "ram", 64, 16)),
        "listed twice",
    );
    finds(&r("A", "rom", 0, 16), "`flash` or `ram`");
    finds(&r("A", "ram", 0, 0), "not a region");
    finds(
        &(r("A", "ram", 0, 32) + &r("B", "ram", 16, 32)),
        "overlaps [[memory]] A",
    );
    finds(
        &(r("A", "ram", 0, 32) + "[shared]\nregion = \"S\"\norigin = 0x1000\nlength = 64\n"),
        "is in no ram region",
    );
    finds(&(r("A", "ram", 0, 32) + FLASH), "is in no flash region");
    assert!(findings(&(r("A", "flash", 0x1000, 0x400) + FLASH)).is_empty());
}

#[test]
fn bad_peripheral_entries_are_reported() {
    finds(
        "[periph.Gpio]\nbase = 0x1000\n",
        "lowercase peripheral name",
    );
    finds("[periph.tim1]\nbase = 0x1002\n", "not word aligned");
    finds(
        "[periph.gpio]\nbase = 0x1000\nstride = 0x400\n",
        "go together",
    );
    finds(
        "[periph.gpio]\nbase = 0x1000\nstride = 0x400\ncount = 0\n",
        "above 0",
    );
    finds(
        "[periph.gpio]\nbase = 0x1000\nstride = 0x400\ncount = 4\nenable = { register = 0x2000, bit = 30 }\n",
        "past bit 31",
    );
    finds(
        "[periph.tim1]\nbase = 0x1000\nenable = { register = 0x2001, bit = 0 }\n",
        "enable.register",
    );
    assert!(findings("[periph.gpio]\nbase = 0x1000\nstride = 0x400\ncount = 4\nenable = { register = 0x2000, bit = 28 }\nip = \"gpio_v2\"\n").is_empty());
}

#[test]
fn bad_clock_and_link_sections_are_reported() {
    finds(
        "[clock]\nsys_hz = 400000000\nahb_div = 0\napb_div = 2\npll_q_hz = 100000000\nvoltage_scale = 1\n",
        "above 0",
    );
    finds(
        "[clock]\nsys_hz = 400000000\nahb_div = 2\napb_div = 2\npll_q_hz = 300000000\nvoltage_scale = 1\n",
        "pll_q_hz",
    );
    finds(
        "[periph.usart1]\nbase = 0x1000\nclock = \"pclk2\"\n",
        "has no [clock]",
    );
    finds(
        "[clock]\nsys_hz = 400000000\nahb_div = 2\napb_div = 2\npll_q_hz = 100000000\nvoltage_scale = 1\n[periph.usart1]\nbase = 0x1000\nclock = \"hclk9\"\n",
        "unknown",
    );
    finds(
        "[[memory]]\nname = \"TCM\"\nkind = \"ram\"\norigin = 0x20000000\nlength = 0x1000\ndma = []\n[link]\nflash = \"TCM\"\nram = \"TCM\"\nstack = \"NOPE\"\n",
        "no such [[memory]] region",
    );
    finds(
        "[[memory]]\nname = \"TCM\"\nkind = \"ram\"\norigin = 0x20000000\nlength = 0x1000\ndma = []\n[link]\nflash = \"TCM\"\nram = \"TCM\"\nstack = \"TCM\"\n",
        "no DMA controller",
    );
}

#[test]
fn the_h7_clock_tree_gives_the_bus_and_timer_clocks() {
    let c = ClockDef {
        sys_hz: 400_000_000,
        ahb_div: 2,
        apb_div: 2,
        pll_q_hz: 100_000_000,
        voltage_scale: 1,
        verified: false,
    };
    assert_eq!(c.ahb_hz(), 200_000_000);
    assert_eq!(c.apb_hz(), 100_000_000);
    assert_eq!(c.timer_hz(), 200_000_000);
    assert_eq!(c.kernel_hz("pll1_q"), Some(100_000_000));
    assert_eq!(c.kernel_hz("hclk"), None);
}

#[test]
fn bad_reset_flags_are_reported() {
    finds(
        "[reset]\nregister = 0x1000\nclear = 32\n",
        "a bit of a 32-bit register",
    );
    finds(
        "[reset]\nregister = 0x1000\nclear = 3\npin = 3\n",
        "the same bit as clear",
    );
    finds(
        "[reset]\nregister = 0x1001\nclear = 3\n",
        "not word aligned",
    );
}

#[test]
fn one_dma_form_per_table() {
    let mux = "[dma_mux]\npool = [{ dma = 1, streams = 8, channel = 0 }]\n";
    finds("[dma.spi1_rx]\nrequest = 37\n", "needs a [dma_mux] pool");
    finds(
        &format!("{mux}[dma.spi1_rx]\noptions = [{{ dma = 1, stream = 0, channel = 3 }}]\n"),
        "give the request number",
    );
    finds(
        &format!(
            "{mux}[dma.spi1_rx]\nrequest = 1\noptions = [{{ dma = 1, stream = 0, channel = 3 }}]\n"
        ),
        "one form per entry",
    );
    finds(
        "[dma.spi1_rx]\nverified = true\n",
        "no options and no request",
    );
    finds("[dma_mux]\npool = []\n", "pool: empty");
    finds(
        "[dma_mux]\npool = [{ dma = 1, streams = 8, channel = 0 }, { dma = 1, streams = 8, channel = 8 }]\n",
        "dma 1 twice",
    );
    finds(
        "[dma_mux]\npool = [{ dma = 1, streams = 8, channel = 0 }, { dma = 2, streams = 8, channel = 4 }]\n",
        "overlap those of dma 1",
    );
    finds(
        "[dma_mux]\npool = [{ dma = 0, streams = 8, channel = 0 }]\n",
        "above 0",
    );
    assert!(findings(&format!("{mux}[dma.spi1_rx]\nrequest = 37\n")).is_empty());
}

#[test]
fn supply_lists_name_known_configurations() {
    finds(
        "[power]\nsupplies = [\"smps\"]\n",
        "is not a supply configuration",
    );
    finds("[power]\nsupplies = []\n", "supplies: empty");
    assert!(findings("[power]\nsupplies = [\"ldo\", \"direct_smps\"]\n").is_empty());
}

#[test]
fn a_bad_store_section_is_refused() {
    assert!(slots("[param_store]\nsectors = [1]\n").is_err());
    assert!(slots("[param_store]\nsectors = [1, 1]\n").is_err());
    assert!(slots("[param_store]\nsectors = [1, 3]\n").is_err());
    assert!(slots("").is_err());
    assert!(parse(MIN).unwrap().param_slots().is_err());
}
