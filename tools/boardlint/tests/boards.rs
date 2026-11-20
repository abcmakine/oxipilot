// SPDX-License-Identifier: Apache-2.0
//! Intentionally faulty board files: each must be rejected at the right level, with a readable message and
//! a meaningful exit code.

use std::path::{Path, PathBuf};
use std::process::Command;

fn repo_root() -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR")).join("../..")
}

/// `boardlint --mcu-dir <dir> <file>`: (exit code, stdout+stderr).
fn run_boardlint(mcu_dir: &Path, files: &[PathBuf]) -> (i32, String) {
    let out = Command::new(env!("CARGO_BIN_EXE_boardlint"))
        .arg("--mcu-dir")
        .arg(mcu_dir)
        .arg("--drivers")
        .arg(repo_root().join("crates/drivers/manifest.toml"))
        .arg("--tasks")
        .arg(repo_root().join("crates/firmware/tasks.toml"))
        .args(files)
        .output()
        .expect("could not run boardlint");
    let output =
        String::from_utf8_lossy(&out.stdout).into_owned() + &String::from_utf8_lossy(&out.stderr);
    (out.status.code().unwrap_or(-1), output)
}

fn expect_rejected(name: &str, mcu_dir: PathBuf, expected: &[&str]) {
    let file =
        Path::new(env!("CARGO_MANIFEST_DIR")).join(format!("tests/invalid_boards/{name}.toml"));
    let (code, output) = run_boardlint(&mcu_dir, &[file]);
    assert_eq!(code, 1, "{name}: the board must be rejected\n{output}");
    for b in expected {
        assert!(
            output.contains(b),
            "{name}: the message lacks '{b}'\n{output}"
        );
    }
}

fn real_mcu() -> PathBuf {
    repo_root().join("mcu")
}

#[test]
fn all_boards_in_the_repo_pass() {
    let mut boards: Vec<PathBuf> = std::fs::read_dir(repo_root().join("boards"))
        .unwrap()
        .map(|e| e.unwrap().path())
        .filter(|p| p.extension().is_some_and(|x| x == "toml"))
        .collect();
    boards.sort();
    assert!(!boards.is_empty(), "boards/ is empty");
    let (code, output) = run_boardlint(&real_mcu(), &boards);
    assert_eq!(code, 0, "{output}");
}

#[test]
fn the_same_pin_cannot_be_used_in_two_places() {
    expect_rejected(
        "pin_used_twice",
        real_mcu(),
        &[
            "error[resource]",
            "PA9 is used in two places",
            "uart.usart1.tx",
            "sensor.baro0.int",
        ],
    );
}

#[test]
fn an_alternate_function_missing_on_the_pin_is_rejected() {
    expect_rejected(
        "no_alternate_function",
        real_mcu(),
        &["bus.spi1.sck = PB8", "spi1_sck", "i2c1_scl"],
    );
}

#[test]
fn a_motor_pin_without_a_timer_channel_is_rejected() {
    expect_rejected(
        "motor_no_timer",
        real_mcu(),
        &["out.motor[1] = PA4", "maps to no timer channel"],
    );
}

#[test]
fn a_sensor_on_an_undefined_bus_is_rejected() {
    expect_rejected(
        "undefined_bus",
        real_mcu(),
        &["error[schema]", "sensor.imu0.bus", "[bus.spi2]"],
    );
}

#[test]
fn an_invalid_pin_name_is_rejected() {
    expect_rejected("invalid_pin", real_mcu(), &["\"PA16\"", "invalid pin name"]);
}

#[test]
fn a_pin_missing_from_the_mcu_table_is_rejected() {
    expect_rejected("pin_not_in_table", real_mcu(), &["\"PB0\"", "table"]);
}

#[test]
fn an_unknown_field_is_not_swallowed_silently() {
    expect_rejected("unknown_field", real_mcu(), &["error[schema]", "protocl"]);
}

#[test]
fn two_sensors_at_the_same_i2c_address_are_rejected() {
    expect_rejected(
        "i2c_address",
        real_mcu(),
        &["0x76", "sensor.baro0", "sensor.baro1"],
    );
}

#[test]
fn an_spi_sensor_needs_cs_and_an_unknown_type_is_rejected() {
    expect_rejected(
        "spi_cs_missing",
        real_mcu(),
        &["needs a cs pin", "\"mpu9999\"", "unknown imu driver"],
    );
}

#[test]
fn two_outputs_needing_the_same_dma_stream_are_rejected() {
    let mcu = Path::new(env!("CARGO_MANIFEST_DIR")).join("tests/mcu");
    expect_rejected(
        "dma_conflict",
        mcu,
        &[
            "out.motor[1] PA1",
            "without a conflict",
            "dma1.s0",
            "held by: out.motor[0] PA0",
        ],
    );
}

#[test]
fn a_missing_mcu_table_is_a_usage_error() {
    let file = Path::new(env!("CARGO_MANIFEST_DIR")).join("tests/invalid_boards/no_such_mcu.toml");
    let (code, output) = run_boardlint(&real_mcu(), &[file]);
    assert_eq!(code, 2, "{output}");
    assert!(output.contains("stm32f999"), "{output}");
}

#[test]
fn no_file_given_is_a_usage_error() {
    let (code, _) = run_boardlint(&real_mcu(), &[]);
    assert_eq!(code, 2);
}

#[test]
fn driver_must_match_family_bus_and_be_board_usable() {
    expect_rejected(
        "wrong_driver",
        real_mcu(),
        &[
            "sensor.baro0.type = \"icm42688p\": unknown baro driver",
            "sensor.imu1.type = \"mock-imu\": test-only driver",
            "sensor.baro1.type = \"dps310\": driver expects a i2c bus, sensor is on spi",
            "no driver family `lidar`",
            "uart.usart2.default = \"ppm\": unknown UART function",
        ],
    );
}

/// `boardlint` with an explicit task manifest.
fn run_with_tasks(mcu_dir: &Path, tasks: &Path, file: &Path) -> (i32, String) {
    let out = Command::new(env!("CARGO_BIN_EXE_boardlint"))
        .arg("--mcu-dir")
        .arg(mcu_dir)
        .arg("--drivers")
        .arg(repo_root().join("crates/drivers/manifest.toml"))
        .arg("--tasks")
        .arg(tasks)
        .arg("-v")
        .arg(file)
        .output()
        .expect("could not run boardlint");
    let output =
        String::from_utf8_lossy(&out.stdout).into_owned() + &String::from_utf8_lossy(&out.stderr);
    (out.status.code().unwrap_or(-1), output)
}

fn placement_board(name: &str) -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR")).join(format!("tests/placement_boards/{name}.toml"))
}

fn dual_mcu() -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR")).join("tests/mcu_dual")
}

#[test]
fn a_bad_placement_on_the_real_mcu_is_rejected() {
    expect_rejected(
        "placement_bad",
        real_mcu(),
        &[
            "error[placement]",
            "unknown task \"sonar\"",
            "task \"gnss\" is placed twice",
            "\"control\" is not a task",
            "task \"rc\" is not placed",
        ],
    );
}

#[test]
fn a_two_core_placement_needs_plain_topics_to_cross() {
    let (code, output) = run_with_tasks(
        &dual_mcu(),
        &repo_root().join("crates/firmware/tasks.toml"),
        &placement_board("dual_good"),
    );
    assert_eq!(code, 1, "{output}");
    assert!(
        output.contains("topic \"gnss_fix\" crosses cores (m4, m7)"),
        "{output}"
    );
}

#[test]
fn a_two_core_placement_with_plain_topics_passes() {
    // Today's manifest with every topic marked plain (what P3/P4 are for).
    let real = std::fs::read_to_string(repo_root().join("crates/firmware/tasks.toml")).unwrap();
    let plain = real.replace("\ndepth = ", "\nplain = true\ndepth = ");
    let dir = Path::new(env!("CARGO_TARGET_TMPDIR"));
    let tasks = dir.join("tasks_plain.toml");
    std::fs::write(&tasks, plain).unwrap();
    let (code, output) = run_with_tasks(&dual_mcu(), &tasks, &placement_board("dual_good"));
    assert_eq!(code, 0, "{output}");
    assert!(
        output.contains("m4.io: spawn [\"led\", \"osd\", \"vtx\", \"gnss\", \"mag\", \"baro\"]"),
        "{output}"
    );
}

#[test]
fn a_bad_two_core_placement_is_rejected() {
    let (code, output) = run_with_tasks(
        &dual_mcu(),
        &repo_root().join("crates/firmware/tasks.toml"),
        &placement_board("dual_bad"),
    );
    assert_eq!(code, 1, "{output}");
    for want in [
        "task \"mavlink_usb\" needs \"usb\", which core m4 does not reach",
        "task \"usb\" is started by \"mavlink_usb\" and must be placed with it",
        "task \"escid\" must stay on the control core (m7), not m4",
        "topic \"battery\" is published from more than one core (m4, m7)",
    ] {
        assert!(output.contains(want), "missing '{want}'\n{output}");
    }
}
