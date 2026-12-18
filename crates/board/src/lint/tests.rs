// SPDX-License-Identifier: BSD-3-Clause

use std::string::String;
use std::vec::Vec;

use super::*;

const MCU: &str = r#"
[mcu]
name = "testmcu"
source = "test"
vector_table_align = 512
[pin.PA0]
af = { tim1_ch1 = 1, tim1_ch1n = 2 }
verified = true
[pin.PA1]
af = { tim1_ch2 = 1 }
verified = true
[pin.PA2]
af = { tim2_ch1 = 1 }
[pin.PC1]
af = {}
adc = 11
verified = true
[dma.tim1_ch1]
options = [{ dma = 1, stream = 0, channel = 1 }]
verified = true
[dma.tim1_ch2]
options = [{ dma = 1, stream = 1, channel = 1 }]
verified = true
"#;

fn run(board_text: &str) -> Report {
    let mcu = crate::mcu::parse(MCU).unwrap();
    let text = std::format!("[board]\nname = \"T\"\nmcu = \"testmcu\"\nuid = \"t\"\n{board_text}");
    let drivers =
        crate::drivers::DriverCatalog::parse(include_str!("../../../drivers/manifest.toml"))
            .unwrap();
    lint(&crate::board::parse(&text).unwrap(), &mcu, &drivers)
}

#[test]
fn an_osd_on_a_sensor_bus_or_of_an_unknown_kind_is_rejected() {
    let r = run("[bus.spi1]
sck = \"PA0\"
miso = \"PA1\"
mosi = \"PA2\"
             [sensor.imu0]
type = \"icm42688p\"
bus = \"spi1\"
cs = \"PC1\"
             [osd]
type = \"max7457\"
bus = \"spi1\"
cs = \"PC1\"
spi_hz = 20000000");
    let text: std::vec::Vec<std::string::String> =
        r.diagnostics.iter().map(|d| d.message.clone()).collect();
    for want in [
        "unknown OSD chip",
        "the OSD needs its own SPI bus",
        "osd.spi_hz = 20000000",
        "PC1 is used in two places",
    ] {
        assert!(text.iter().any(|t| t.contains(want)), "{want}: {text:?}");
    }
}

#[test]
fn an_osd_on_a_missing_bus_is_rejected() {
    let r = run("[osd]
type = \"max7456\"
bus = \"spi1\"
cs = \"PC1\"");
    assert!(
        r.diagnostics
            .iter()
            .any(|d| d.message.contains("osd.bus = \"spi1\": no such")),
        "{:?}",
        r.diagnostics
    );
}

#[test]
fn log_flash_on_the_imu_bus_is_rejected() {
    let r = run("[bus.spi1]
sck = \"PA0\"
miso = \"PA1\"
mosi = \"PA2\"
             [sensor.imu0]
type = \"icm42688p\"
bus = \"spi1\"
cs = \"PA3\"
             [sensor.flash0]
type = \"w25q\"
bus = \"spi1\"
cs = \"PA4\"");
    assert!(
        r.diagnostics
            .iter()
            .any(|d| d.severity == Severity::Error && d.message.contains("own SPI bus")),
        "{:?}",
        r.diagnostics
    );
}

#[test]
fn a_battery_pin_with_an_adc_channel_passes() {
    let r = run("[adc]
battery = \"PC1\"");
    assert!(!r.has_errors(), "{:?}", r.diagnostics);
}

#[test]
fn a_battery_pin_without_an_adc_channel_is_rejected() {
    let r = run("[adc]
battery = \"PA2\"");
    assert!(
        r.diagnostics
            .iter()
            .any(|d| d.message.contains("adc.battery = PA2") && d.message.contains("no ADC")),
        "{:?}",
        r.diagnostics
    );
}

#[test]
fn a_battery_pin_used_twice_is_rejected() {
    let r = run("[adc]
battery = \"PC1\"
current = \"PC1\"");
    assert!(
        r.diagnostics
            .iter()
            .any(|d| d.message.contains("used in two places")),
        "{:?}",
        r.diagnostics
    );
}

#[test]
fn pwm_output_needs_no_dma() {
    // PA2's timer channel has no DMA entry: not a problem for PWM.
    let r = run("[out.servo]\npins = [\"PA2\"]\nprotocol = \"pwm\"");
    assert!(!r.has_errors(), "{:?}", r.diagnostics);
    assert_eq!(r.assignment[0].1, "tim2_ch1");
}

#[test]
fn dshot_output_without_a_dma_entry_is_rejected() {
    let r = run("[out.motor]\npins = [\"PA2\"]\nprotocol = \"dshot300\"");
    assert!(
        r.diagnostics
            .iter()
            .any(|d| d.message.contains("is not in the table"))
    );
}

#[test]
fn different_protocols_cannot_share_a_timer() {
    let r = run("[out.motor]\npins = [\"PA0\"]\nprotocol = \"dshot600\"\n\
             [out.servo]\npins = [\"PA1\"]\nprotocol = \"pwm\"");
    assert!(r.has_errors());
    assert!(
        r.diagnostics
            .iter()
            .any(|d| d.message.contains("held by: out.motor[0] PA0"))
    );
}

#[test]
fn complementary_channel_does_not_count_as_a_motor_output() {
    let r = run("[out.motor]\npins = [\"PA0\"]\nprotocol = \"pwm\"");
    assert_eq!(
        r.assignment,
        std::vec![("out.motor[0] PA0".into(), "tim1_ch1".into())]
    );
}

#[test]
fn unverified_entry_gives_a_warning_not_an_error() {
    let r = run("[out.servo]\npins = [\"PA2\"]\nprotocol = \"pwm\"");
    assert!(!r.has_errors());
    let u: Vec<_> = r
        .diagnostics
        .iter()
        .filter(|d| d.severity == Severity::Warning)
        .collect();
    assert_eq!(u.len(), 1);
    assert!(u[0].message.contains("PA2"));
}

#[test]
fn a_driver_not_yet_run_on_a_board_gives_a_warning_not_an_error() {
    let warned = |sensor: &str| {
        let r = run(&std::format!(
            "[bus.spi1]\nsck = \"PA0\"\nmiso = \"PA1\"\nmosi = \"PC1\"\n\
                 [sensor.imu0]\ntype = \"{sensor}\"\nbus = \"spi1\"\ncs = \"PA0\"\n"
        ));
        r.diagnostics
            .iter()
            .filter(|d| d.severity == Severity::Warning)
            .any(|d| d.message.contains("not yet verified on hardware"))
    };
    assert!(warned("mpu6000"));
    assert!(!warned("icm42688p"));
}

#[test]
fn a_pwm_rate_whose_frame_cannot_hold_the_pulse_is_rejected() {
    let r = run("[out.servo]\npins = [\"PA2\"]\nprotocol = \"pwm\"\npwm_hz = 500");
    assert!(
        r.diagnostics
            .iter()
            .any(|d| d.severity == Severity::Error && d.message.contains("50..=490 Hz")),
        "{:?}",
        r.diagnostics
    );
    let r = run("[out.servo]\npins = [\"PA2\"]\nprotocol = \"pwm\"\npwm_hz = 490");
    assert!(!r.has_errors(), "{:?}", r.diagnostics);
    // A brushed output is not a pulse: its frequency is the board's.
    let r = run("[out.motor]\npins = [\"PA2\"]\nprotocol = \"brushed\"\npwm_hz = 32000");
    assert!(!r.has_errors(), "{:?}", r.diagnostics);
}

#[test]
fn more_dshot_outputs_than_the_firmware_drives_are_rejected() {
    let r = run(
        "[out.motor]\npins = [\"PA0\", \"PA1\", \"PA2\", \"PA3\", \"PA4\", \"PA5\", \"PA6\", \"PA7\", \"PA8\"]\nprotocol = \"dshot600\"",
    );
    assert!(
        r.diagnostics.iter().any(|d| d
            .message
            .contains("9 DShot outputs; the firmware drives at most 8")),
        "{:?}",
        r.diagnostics
    );
}

#[test]
fn a_brushed_output_without_a_frequency_is_rejected() {
    let r = run("[out.motor]\npins = [\"PA2\"]\nprotocol = \"brushed\"");
    assert!(
        r.diagnostics
            .iter()
            .any(|d| d.severity == Severity::Error && d.message.contains("needs pwm_hz")),
        "{:?}",
        r.diagnostics
    );
}

#[test]
fn a_brushed_output_with_a_frequency_needs_no_dma() {
    let r = run("[out.motor]\npins = [\"PA2\"]\nprotocol = \"brushed\"\npwm_hz = 32000");
    assert!(!r.has_errors(), "{:?}", r.diagnostics);
    assert_eq!(r.assignment[0].1, "tim2_ch1");
}

#[test]
fn a_frequency_on_a_dshot_output_is_rejected() {
    let r = run("[out.motor]\npins = [\"PA0\"]\nprotocol = \"dshot600\"\npwm_hz = 1000");
    assert!(
        r.diagnostics
            .iter()
            .any(|d| d.message.contains("has its own timing")),
        "{:?}",
        r.diagnostics
    );
}

#[test]
fn two_frequencies_cannot_share_a_timer() {
    let r = run(
        "[out.motor]\npins = [\"PA0\"]\nprotocol = \"brushed\"\npwm_hz = 32000\n\
             [out.servo]\npins = [\"PA1\"]\nprotocol = \"brushed\"\npwm_hz = 400",
    );
    assert!(r.has_errors());
    assert!(
        r.diagnostics
            .iter()
            .any(|d| d.message.contains("held by: out.motor[0] PA0")),
        "{:?}",
        r.diagnostics
    );
}

#[test]
fn two_protocols_cannot_share_a_timer_across_groups() {
    // PA0 and PA1 are both on TIM1: DShot motors and PWM servos there
    // would need two protocols on one counter (ADR-0048 2.4).
    let r = run("[out.motor]\npins = [\"PA0\"]\nprotocol = \"dshot600\"\n\
             [out.servo]\npins = [\"PA1\"]\nprotocol = \"pwm\"");
    assert!(r.has_errors());
    assert!(
        r.diagnostics
            .iter()
            .any(|d| d.message.contains("share one protocol and rate")
                && d.message.contains("held by: out.motor[0] PA0")),
        "{:?}",
        r.diagnostics
    );
    // The same protocol in both groups shares the timer.
    let r = run("[out.motor]\npins = [\"PA0\"]\nprotocol = \"pwm\"\n\
             [out.servo]\npins = [\"PA1\"]\nprotocol = \"pwm\"");
    assert!(!r.has_errors(), "{:?}", r.diagnostics);
}

#[test]
fn output_labels_follow_the_pins_and_are_unique() {
    let ok = run(
        "[out.motor]\npins = [\"PA0\", \"PA1\"]\nprotocol = \"pwm\"\n\
             labels = [\"AUX1\", \"AUX2\"]",
    );
    assert!(!ok.has_errors(), "{:?}", ok.diagnostics);
    for (labels, why) in [
        ("[\"AUX1\"]", "1 entries for 2 pins"),
        ("[\"AUX1\", \"AUX1\"]", "names more than one output"),
        ("[\"AUX1\", \"\"]", "must be 1..=16 ASCII"),
        (
            "[\"AUX1\", \"A_VERY_LONG_LABEL_X\"]",
            "must be 1..=16 ASCII",
        ),
    ] {
        let r = run(&std::format!(
            "[out.motor]\npins = [\"PA0\", \"PA1\"]\nprotocol = \"pwm\"\nlabels = {labels}"
        ));
        assert!(
            r.diagnostics.iter().any(|d| d.message.contains(why)),
            "{labels}: {:?}",
            r.diagnostics
        );
    }
}

#[test]
fn the_same_frequency_shares_a_timer() {
    let r = run("[out.motor]\npins = [\"PA0\", \"PA1\"]\nprotocol = \"brushed\"\npwm_hz = 32000");
    assert!(!r.has_errors(), "{:?}", r.diagnostics);
}

#[test]
fn an_application_offset_off_the_vector_table_alignment_is_rejected() {
    let r = run("app_offset = 0x4100");
    assert!(
        r.diagnostics
            .iter()
            .any(|d| d.message.contains("board.app_offset")),
        "{:?}",
        r.diagnostics
    );
    assert!(!run("app_offset = 0x4000").has_errors());
}

#[test]
fn a_loop_rate_out_of_range_is_rejected() {
    assert!(run("loop_hz = 10").has_errors());
    assert!(!run("loop_hz = 500").has_errors());
}

#[test]
fn a_loop_rate_the_firmware_does_not_run_is_a_warning() {
    let warned = |text: &str| {
        run(text)
            .diagnostics
            .iter()
            .any(|d| d.severity == Severity::Warning && d.message.contains("board.loop_hz"))
    };
    assert!(warned("loop_hz = 400"));
    assert!(!run("loop_hz = 400").has_errors());
    assert!(!warned("loop_hz = 500"));
    assert!(!warned("loop_hz = 1000"));
    assert!(!warned(""));
}

#[test]
fn the_flow_pin_counts_as_a_used_pin() {
    let r = run("[out.motor]\npins = [\"PA0\"]\nprotocol = \"pwm\"\n\
             [uart.usart9]\ntx = \"PA1\"\nflow = \"PA0\"");
    assert!(
        r.diagnostics
            .iter()
            .any(|d| d.message.contains("used in two places")),
        "{:?}",
        r.diagnostics
    );
}

#[test]
fn external_sets_must_exist_and_want_an_external_i2c_bus() {
    let i2c = "[bus.i2c1]\nscl = \"PA0\"\nsda = \"PA1\"\nexternal = true\n";
    let ok = run(&std::format!(
        "{i2c}[drivers]\nexternal = [\"mag-small\"]\n"
    ));
    assert!(!says(&ok, "drivers.external") && !says(&ok, "external = true"));
    assert!(!says(&ok, "nothing probes them"));
    let unknown = run(&std::format!(
        "{i2c}[drivers]\nexternal = [\"mag-huge\", \"mag-small\", \"mag-small\"]\n"
    ));
    assert!(says(&unknown, "no set `mag-huge`"));
    assert!(says(&unknown, "`mag-small` is listed twice"));
    let unprobed = run("[drivers]\nexternal = [\"baro-common\"]\n");
    assert!(!unprobed.has_errors(), "{:?}", unprobed.diagnostics); // a warning only
    assert!(says(&unprobed, "nothing probes them"));
    let spi = run("[bus.spi1]\nsck = \"PA0\"\nmiso = \"PA1\"\nmosi = \"PA2\"\nexternal = true\n");
    assert!(says(&spi, "only an I2C bus is probed"));
}

#[test]
fn same_board_gives_the_same_assignment() {
    let k = "[out.motor]\npins = [\"PA0\", \"PA1\"]\nprotocol = \"dshot600\"";
    assert_eq!(run(k).assignment, run(k).assignment);
}

fn says(r: &Report, text: &str) -> bool {
    r.diagnostics.iter().any(|d| d.message.contains(text))
}

/// An MCU with a DMA multiplexer and a power block (schema S1).
const MUX: &str = r#"
[mcu]
name = "muxmcu"
source = "test"
[power]
supplies = ["ldo", "direct_smps"]
verified = true
[dma_mux]
pool = [{ dma = 1, streams = 2, channel = 0 }, { dma = 2, streams = 1, channel = 2 }]
verified = true
[pin.PA0]
af = { spi1_sck = 5 }
verified = true
[pin.PA1]
af = { spi1_miso = 5 }
verified = true
[pin.PA2]
af = { spi1_mosi = 5 }
verified = true
[pin.PB0]
af = { usart2_tx = 7 }
verified = true
[pin.PB1]
af = { usart2_rx = 7 }
verified = true
[pin.PB2]
af = { usart3_rx = 7 }
verified = true
[pin.PC0]
af = {}
verified = true
[pin.PC1]
af = {}
verified = true
[pin.PC2]
af = {}
verified = true
[pin.PC3]
af = {}
verified = true
[dma.spi1_rx]
request = 37
verified = true
[dma.spi1_tx]
request = 38
verified = true
[dma.usart2_rx]
request = 43
verified = true
"#;

const SPI1: &str = "[bus.spi1]\nsck = \"PA0\"\nmiso = \"PA1\"\nmosi = \"PA2\"\n";

fn run_on(mcu: &str, board_text: &str) -> Report {
    let mcu = crate::mcu::parse(mcu).unwrap();
    let text = std::format!(
        "[board]\nname = \"T\"\nmcu = \"{}\"\nuid = \"t\"\n{board_text}",
        mcu.mcu.name
    );
    let drivers =
        crate::drivers::DriverCatalog::parse(include_str!("../../../drivers/manifest.toml"))
            .unwrap();
    lint(&crate::board::parse(&text).unwrap(), &mcu, &drivers)
}

fn errors(r: &Report) -> Vec<String> {
    r.diagnostics
        .iter()
        .filter(|d| d.severity == Severity::Error)
        .map(|d| d.message.clone())
        .collect()
}

#[test]
fn a_multiplexer_board_takes_pool_streams_for_spi_and_uart_receive() {
    let r = run_on(
        MUX,
        &std::format!("supply = \"ldo\"\n{SPI1}[uart.usart2]\ntx = \"PB0\"\nrx = \"PB1\"\n"),
    );
    assert!(!r.has_errors(), "{:?}", r.diagnostics);
    assert_eq!(
        r.assignment,
        std::vec![
            ("spi1_rx".into(), "dma1.s0.r37".into()),
            ("spi1_tx".into(), "dma1.s1.r38".into()),
            ("usart2_rx".into(), "dma2.s0.r43".into()),
        ]
    );
    // Every request verified, the pool too: no warning.
    assert!(r.diagnostics.is_empty(), "{:?}", r.diagnostics);
}

#[test]
fn a_multiplexer_board_runs_out_of_streams_or_requests() {
    // usart3 has no request number in the table.
    let r = run_on(MUX, "supply = \"ldo\"\n[uart.usart3]\nrx = \"PB2\"\n");
    assert!(says(
        &r,
        "uart.usart3: DMA request usart3_rx is not in the muxmcu table"
    ));
    // Three streams in the pool: two SPI buses and a UART need four.
    let mux = MUX.replace("streams = 2", "streams = 1");
    let r = run_on(
        &mux,
        &std::format!("supply = \"ldo\"\n{SPI1}[uart.usart2]\ntx = \"PB0\"\nrx = \"PB1\"\n"),
    );
    assert!(
        says(&r, "usart2_rx: no timer/DMA choice without a conflict"),
        "{:?}",
        r.diagnostics
    );
}

#[test]
fn the_supply_must_be_one_the_mcu_offers() {
    assert!(says(
        &run_on(MUX, "supply = \"smps\""),
        "unknown supply configuration"
    ));
    assert!(says(
        &run_on(MUX, "supply = \"bypass\""),
        "the muxmcu table offers ldo, direct_smps"
    ));
    assert!(says(&run_on(MUX, ""), "board.supply is required"));
    assert!(says(
        &run("supply = \"ldo\""),
        "offers no supply configuration"
    ));
    assert!(!run_on(MUX, "supply = \"direct_smps\"").has_errors());
    // A table without a power block needs none.
    assert!(!run("").has_errors());
}

#[test]
fn power_switches_are_named_once_timed_and_own_their_pins() {
    let sw = |name: &str, pin: &str, settle: u16| {
        std::format!(
            "[[power]]\nname = \"{name}\"\npin = \"{pin}\"\nactive_low = true\nsettle_ms = {settle}\n"
        )
    };
    let ok = std::format!(
        "supply = \"ldo\"\n{}{}",
        sw("a_5v", "PC0", 0),
        sw("b", "PC1", 20)
    );
    assert!(
        !run_on(MUX, &ok).has_errors(),
        "{:?}",
        run_on(MUX, &ok).diagnostics
    );
    let bad = std::format!(
        "supply = \"ldo\"\n{}{}{}{}",
        sw("Rail", "PC0", 0),
        sw("b", "PC1", 2000),
        sw("b", "PC2", 0),
        sw("c", "PC2", 0)
    );
    let e = errors(&run_on(MUX, &bad));
    for want in [
        "power[0].name = \"Rail\"",
        "power[1].settle_ms = 2000",
        "power[2].name = \"b\": listed twice",
        "PC2 is used in two places: power[2] b and power[3] c",
    ] {
        assert!(e.iter().any(|m| m.contains(want)), "{want}: {e:?}");
    }
    // active_low is required.
    assert!(
        crate::board::parse("[board]\nname = \"T\"\nmcu = \"x\"\nuid = \"t\"\n[[power]]\nname = \"a\"\npin = \"PC0\"\n")
            .is_err()
    );
}

#[test]
fn idle_selects_belong_to_an_spi_bus_and_to_no_one_else() {
    let r = run_on(
        MUX,
        &std::format!(
            "supply = \"ldo\"\n{SPI1}idle_cs = [\"PC0\", \"PC1\"]\n[sensor.imu0]\ntype = \"icm42688p\"\nbus = \"spi1\"\ncs = \"PC2\"\n"
        ),
    );
    assert!(!r.has_errors(), "{:?}", r.diagnostics);
    let r = run_on(
        MUX,
        &std::format!(
            "supply = \"ldo\"\n{SPI1}idle_cs = [\"PC2\"]\n[sensor.imu0]\ntype = \"icm42688p\"\nbus = \"spi1\"\ncs = \"PC2\"\n"
        ),
    );
    assert!(says(&r, "PC2 is used in two places"), "{:?}", r.diagnostics);
    let r = run("[bus.i2c1]\nscl = \"PA0\"\nsda = \"PA1\"\nidle_cs = [\"PC1\"]\n");
    assert!(says(
        &r,
        "bus.i2c1.idle_cs: chip selects belong to an SPI bus"
    ));
}

#[test]
fn a_storage_chip_needs_a_known_kind_and_an_spi_bus_without_an_imu() {
    let st = |kind: &str, bus: &str| {
        std::format!("[storage.params]\nkind = \"{kind}\"\nbus = \"{bus}\"\ncs = \"PC0\"\n")
    };
    let ok = std::format!("supply = \"ldo\"\n{SPI1}{}", st("fram", "spi1"));
    assert!(
        !run_on(MUX, &ok).has_errors(),
        "{:?}",
        run_on(MUX, &ok).diagnostics
    );
    assert!(says(
        &run_on(
            MUX,
            &std::format!("supply = \"ldo\"\n{SPI1}{}", st("eeprom", "spi1"))
        ),
        "unknown storage kind"
    ));
    assert!(says(
        &run_on(
            MUX,
            &std::format!("supply = \"ldo\"\n{}", st("fram", "spi2"))
        ),
        "no such [bus.spi2]"
    ));
    let r = run_on(
        MUX,
        &std::format!(
            "supply = \"ldo\"\n{SPI1}{}[sensor.imu0]\ntype = \"icm42688p\"\nbus = \"spi1\"\ncs = \"PC1\"\n",
            st("fram", "spi1")
        ),
    );
    assert!(says(&r, "storage.params and sensor.imu0 share bus `spi1`"));
    let r = run_on(
        MUX,
        &std::format!("supply = \"ldo\"\n{SPI1}{}size = 0\n", st("fram", "spi1")),
    );
    assert!(says(&r, "storage.params.size = 0"));
    let r = run(
        "[bus.i2c1]\nscl = \"PA0\"\nsda = \"PA1\"\n[storage.params]\nkind = \"fram\"\nbus = \"i2c1\"\ncs = \"PC1\"\n",
    );
    assert!(says(&r, "the storage chip needs an SPI bus"));
}

#[test]
fn a_heater_is_a_pin_or_the_coprocessor_not_both() {
    assert!(!run("[heater]\ncoprocessor = true\ntarget_c = 45").has_errors());
    assert!(!run("[heater]\npin = \"PC1\"\nactive_low = false").has_errors());
    for (text, want) in [
        (
            "[heater]\ntarget_c = 45",
            "either a pin of this MCU or coprocessor",
        ),
        (
            "[heater]\npin = \"PC1\"\nactive_low = true\ncoprocessor = true",
            "either a pin",
        ),
        ("[heater]\npin = \"PC1\"", "heater.active_low is required"),
        (
            "[heater]\ncoprocessor = true\nactive_low = true",
            "belongs to heater.pin",
        ),
        (
            "[heater]\ncoprocessor = true\ntarget_c = 90",
            "heater.target_c = 90",
        ),
        (
            "[heater]\npin = \"PC1\"\nactive_low = true\n[adc]\nbattery = \"PC1\"",
            "PC1 is used in two places",
        ),
    ] {
        assert!(
            says(&run(text), want),
            "{want}: {:?}",
            run(text).diagnostics
        );
    }
}

#[test]
fn alternatives_are_checked_like_the_type_and_an_unknown_chip_is_a_warning() {
    let imu = |alts: &str| {
        run_on(
            MUX,
            &std::format!(
                "supply = \"ldo\"\n{SPI1}[sensor.imu0]\ntype = \"icm42688p\"\nalternatives = [{alts}]\nbus = \"spi1\"\ncs = \"PC0\"\n"
            ),
        )
    };
    let r = imu("\"icm20602\", \"bmi270\"");
    assert!(!r.has_errors(), "{:?}", r.diagnostics);
    assert!(r.diagnostics.iter().any(|d| {
        d.severity == Severity::Warning
            && d.message
                .contains("alternatives[1] = \"bmi270\": no imu driver for this chip yet")
    }));
    assert!(says(&imu("\"icm42688p\""), "listed twice"));
    assert!(says(&imu("\"icm20602\", \"icm20602\""), "listed twice"));
    assert!(says(
        &imu("\"dps310\""),
        "a driver of another family, not imu"
    ));
    assert!(says(&imu("\"ICM 45686\""), "a chip id is lowercase"));
    assert!(says(&imu("\"bmi088\""), "driver expects a i2c bus"));
    assert!(says(&imu("\"mock-imu\""), "test-only driver"));
}

#[test]
fn a_compass_inside_an_imu_shares_its_chip_select_and_needs_that_imu_listed() {
    let imu = "[sensor.imu0]
type = \"icm20948\"
bus = \"spi1\"
cs = \"PC0\"
";
    let mag = "[sensor.mag0]
type = \"ak09916\"
bus = \"spi1\"
cs = \"PC0\"
";
    let r = run_on(
        MUX,
        &std::format!(
            "supply = \"ldo\"
{SPI1}{imu}{mag}"
        ),
    );
    assert!(!r.has_errors(), "{:?}", r.diagnostics);
    assert!(!says(&r, "used in two places"));
    // Without the IMU that holds it, the compass cannot be reached.
    let r = run_on(
        MUX,
        &std::format!(
            "supply = \"ldo\"
{SPI1}{mag}"
        ),
    );
    assert!(says(
        &r,
        "\"ak09916\" on SPI is read through an icm20948: no icm20948 is listed on spi1 at cs PC0"
    ));
    // Any other chip at the IMU's select is still a conflict.
    let baro = "[sensor.baro0]
type = \"ms5611\"
bus = \"spi1\"
cs = \"PC0\"
";
    let r = run_on(
        MUX,
        &std::format!(
            "supply = \"ldo\"
{SPI1}{imu}{baro}"
        ),
    );
    assert!(says(&r, "PC0 is used in two places"));
}

#[test]
fn a_chip_on_an_interface_its_driver_does_not_read_yet_is_a_warning() {
    // A manifest whose MS5611 has no SPI module (as before BC7f).
    let manifest = include_str!("../../../drivers/manifest.toml").replace(
        "spi_module = \"baro::ms5611_spi\"",
        "other_buses = [\"spi\"]",
    );
    let drivers = crate::drivers::DriverCatalog::parse(&manifest).unwrap();
    let mcu = crate::mcu::parse(MUX).unwrap();
    let text = std::format!(
        "[board]\nname = \"T\"\nmcu = \"{}\"\nuid = \"t\"\nsupply = \"ldo\"\n{SPI1}[sensor.baro0]\ntype = \"ms5611\"\nbus = \"spi1\"\ncs = \"PC0\"\n",
        mcu.mcu.name
    );
    let r = lint(&crate::board::parse(&text).unwrap(), &mcu, &drivers);
    assert!(!r.has_errors(), "{:?}", r.diagnostics);
    assert!(says(
        &r,
        "the chip also has an SPI interface, but the driver reads it over I2C only"
    ));
    // With its SPI module (the real manifest): read there, no warning.
    let r = run_on(
        MUX,
        &std::format!(
            "supply = \"ldo\"\n{SPI1}[sensor.baro0]\ntype = \"ms5611\"\nbus = \"spi1\"\ncs = \"PC0\"\n"
        ),
    );
    assert!(!r.has_errors(), "{:?}", r.diagnostics);
    assert!(!says(&r, "the chip also has an SPI interface"));
    // DPS310: no other interface listed, still an error.
    let r = run_on(
        MUX,
        &std::format!(
            "supply = \"ldo\"\n{SPI1}[sensor.baro0]\ntype = \"dps310\"\nbus = \"spi1\"\ncs = \"PC0\"\n"
        ),
    );
    assert!(says(&r, "driver expects a i2c bus, sensor is on spi"));
}

#[test]
fn a_broken_mcu_table_is_reported_on_its_boards() {
    let r = run_on(
        &MUX.replace(
            "[dma.spi1_rx]\nrequest = 37",
            "[dma.spi1_rx]\noptions = [{ dma = 1, stream = 0, channel = 3 }]",
        ),
        "supply = \"ldo\"",
    );
    assert!(
        says(
            &r,
            "mcu/muxmcu.toml: [dma.spi1_rx] options: the table has a [dma_mux]"
        ),
        "{:?}",
        r.diagnostics
    );
}

#[test]
fn the_vector_table_alignment_comes_from_the_table() {
    let mcu = MCU.replace("vector_table_align = 512", "vector_table_align = 1024");
    assert!(says(
        &run_on(&mcu, "app_offset = 0x4200"),
        "multiple of 0x400"
    ));
    // Without the field: the architecture's 128 bytes.
    let mcu = MCU.replace("vector_table_align = 512\n", "");
    assert!(!run_on(&mcu, "app_offset = 0x4080").has_errors());
    assert!(says(
        &run_on(&mcu, "app_offset = 0x4040"),
        "multiple of 0x80"
    ));
}

#[test]
fn a_usb_stream_alone_is_a_valid_log_destination() {
    let r = run("[log.dest.usb]\nmax_mode = 2");
    assert!(!r.has_errors(), "{:?}", r.diagnostics);
}

#[test]
fn a_flash_destination_needs_a_flash_sensor() {
    let r = run("[log]\ndefault = \"usb\"\n[log.dest.flash]\n[log.dest.usb]");
    assert!(says(&r, "no flash sensor"), "{:?}", r.diagnostics);
    assert!(!says(&r, "log.default"));
}

#[test]
fn unknown_or_unready_destinations_and_bad_limits_are_rejected() {
    assert!(says(&run("[log.dest.sd]"), "unknown log destination"));
    let r = run("[log.dest.internal]\naddress = 0x080E0000\nsize = 131072\nmax_mode = 1");
    assert!(says(&r, "not supported by the firmware yet"));
    assert!(says(
        &run("[log.dest.usb]\nmax_mode = 3"),
        "expected 1 (normal) or 2"
    ));
    assert!(says(
        &run("[log.dest.usb]\nsize = 4096"),
        "belong to a memory region only"
    ));
    assert!(says(&run("[log]"), "lists no destination"));
}

#[test]
fn two_destinations_need_a_default_that_is_one_of_them() {
    let base = "[bus.spi1]\nsck = \"PA0\"\nmiso = \"PA1\"\nmosi = \"PA2\"\n\
                    [sensor.flash0]\ntype = \"w25q\"\nbus = \"spi1\"\ncs = \"PC1\"\n";
    let r = run(&std::format!("{base}[log.dest.flash]\n[log.dest.usb]"));
    assert!(says(&r, "log.default is required"));
    let r = run(&std::format!(
        "{base}[log]\ndefault = \"sd\"\n[log.dest.flash]\n[log.dest.usb]"
    ));
    assert!(says(&r, "not one of the listed"));
    // (The test MCU table has no SPI functions: only the log findings
    // are looked at.)
    let r = run(&std::format!(
        "{base}[log]\ndefault = \"flash\"\n[log.dest.flash]\n[log.dest.usb]"
    ));
    assert!(!says(&r, "log."), "{:?}", r.diagnostics);
    // A flash the board has but does not offer is worth a look.
    let r = run(&std::format!("{base}[log.dest.usb]"));
    assert!(r.diagnostics.iter().any(|d| d.severity == Severity::Warning
        && d.message.contains("not offered as a log destination")));
}
