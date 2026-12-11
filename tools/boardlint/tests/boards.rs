// SPDX-License-Identifier: BSD-3-Clause
//! Intentionally faulty board files: each must be rejected at the right level, with a readable message and
//! a meaningful exit code.

use std::path::{Path, PathBuf};
use std::process::Command;
use std::sync::OnceLock;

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

fn boot_mcu() -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR")).join("tests/mcu_boot")
}

#[test]
fn boot_table_mistakes_are_rejected_on_the_real_f405_table() {
    expect_rejected(
        "boot_bad",
        real_mcu(),
        &[
            "boot.rom_entry = \"magic\": unknown",
            "boot.button = \"PZ9\": not a pin of the stm32f405 table",
            "boot.button_level is required with boot.button",
            "boot.wait_ms = 65000",
            "boot.interim.stay_register = \"rtc_bkp7\": unknown",
            "boot.interim.params = \"flash\": unknown",
            "boot.interim: board.app_offset 0x10000: the firmware links at the layout's slot A",
        ],
    );
}

#[test]
fn a_bad_boot_layout_is_reported_for_a_board_on_its_chip() {
    expect_rejected(
        "layout_bad",
        boot_mcu(),
        &[
            "mcu/badlayout.toml: [mcu] dev_id = 0x1413: DEV_ID has 12 bits",
            "[rom_loader] protocol = \"xmodem\": unknown",
            "[rom_loader] entry: \"boot1\" is not a way in",
            "[rom_loader] address = 0x8000000: inside the main flash",
            "[flash] program_bytes = 3: a power of two",
            "board_image: sector 4 is already in slot_a",
            "params[0]: parameter sector 3 is inside slot_a",
            "oxiboot: must start at sector 0",
            "slot_b: 0x8000 bytes, a swap needs slot A",
        ],
    );
}

#[test]
fn a_good_boot_table_on_a_good_layout_passes() {
    let file = Path::new(env!("CARGO_MANIFEST_DIR")).join("tests/boot_boards/good_boot.toml");
    let (code, output) = run_boardlint(&boot_mcu(), &[file]);
    assert_eq!(code, 0, "{output}");
}

#[test]
fn schema_s1_mistakes_are_rejected_on_the_real_h7_table() {
    expect_rejected(
        "s1_bad",
        real_mcu(),
        &[
            "board.supply = \"direct_smps\": the stm32h743 table offers ldo, bypass",
            "PC13 is used in two places: power[0] sensors_3v3 and sensor.imu0.cs",
            "bus.i2c1.idle_cs: chip selects belong to an SPI bus",
            "storage.params and sensor.imu0 share bus `spi4`",
            "[heater]: give either a pin of this MCU or coprocessor = true",
        ],
    );
}

#[test]
fn the_cube_boards_pass_with_their_dmamux_streams() {
    let (code, output) = run_with_tasks(
        &real_mcu(),
        &repo_root().join("crates/firmware/tasks.toml"),
        &repo_root().join("boards/cube-orange.toml"),
    );
    assert_eq!(code, 0, "{output}");
    for want in [
        "spi4_rx -> dma1.s4.r83",
        "usart2_rx -> dma2.s1.r43",
        "out.motor[0] PE14 -> tim1_ch4",
    ] {
        assert!(output.contains(want), "missing '{want}'\n{output}");
    }
    assert!(!output.contains("error["), "{output}");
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
        output.contains("topic \"mag\" crosses cores (m4, m7)"),
        "{output}"
    );
}

/// Today's manifest with every topic marked plain (what P3/P4 are for) and
/// given a placeholder word count of 16 (boardlint lays the shared region
/// out from the manifest's `words`; the firmware build checks them against
/// the types, P6); `with_shared = false` also drops the shared-state
/// inventory (P5).
///
/// Each of the two files is written once per test run: the tests run in
/// parallel, and a second write would truncate the file while another
/// test's boardlint is reading it.
fn plain_tasks(with_shared: bool) -> PathBuf {
    static WITH_SHARED: OnceLock<PathBuf> = OnceLock::new();
    static TOPICS_ONLY: OnceLock<PathBuf> = OnceLock::new();
    let cell = if with_shared {
        &WITH_SHARED
    } else {
        &TOPICS_ONLY
    };
    cell.get_or_init(|| write_plain_tasks(with_shared)).clone()
}

fn write_plain_tasks(with_shared: bool) -> PathBuf {
    let real = std::fs::read_to_string(repo_root().join("crates/firmware/tasks.toml")).unwrap();
    // Every topic plain with 16 words, the ones already plain (the GNSS
    // topics, ADR-0031 P8b) included: their own lines go first.
    let real: String = real
        .lines()
        .filter(|l| !(l.starts_with("plain = ") || l.starts_with("words = ")))
        .flat_map(|l| [l, "\n"])
        .collect();
    let mut plain = real.replace("\ndepth = ", "\nplain = true\nwords = 16\ndepth = ");
    if !with_shared {
        let cut = plain
            .find("# --- shared state outside the bus")
            .expect("tasks.toml has its shared-state section");
        plain.truncate(cut);
    }
    let dir = Path::new(env!("CARGO_TARGET_TMPDIR"));
    let tasks = dir.join(format!("tasks_plain_{with_shared}.toml"));
    std::fs::write(&tasks, plain).unwrap();
    tasks
}

fn smp_mcu() -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR")).join("tests/mcu_smp")
}

#[test]
fn a_two_core_placement_with_plain_topics_resolves_its_executors() {
    // The topics alone (no shared-state inventory): the ADR-0031 example
    // on two images resolves per core.
    let tasks = plain_tasks(false);
    let (code, output) = run_with_tasks(&dual_mcu(), &tasks, &placement_board("dual_good"));
    assert_eq!(code, 0, "{output}");
    assert!(
        output.contains("m4.io: spawn [\"led\", \"osd\", \"vtx\", \"gnss\", \"mag\", \"baro\"]"),
        "{output}"
    );
    // The topics that cross images, laid out in the shared region.
    assert!(output.contains("  shared SRAM4: "), "{output}");
    assert!(output.contains("    baro at word 8 ("), "{output}");
}

#[test]
fn cross_image_topics_must_fit_the_shared_region() {
    // The same placement on a copy of the two-image MCU whose region holds
    // only the header and a little more.
    let dir = Path::new(env!("CARGO_TARGET_TMPDIR")).join("mcu_dual_small");
    std::fs::create_dir_all(&dir).unwrap();
    let mcu = std::fs::read_to_string(dual_mcu().join("dual.toml")).unwrap();
    std::fs::write(
        dir.join("dual.toml"),
        mcu.replace("length = 0x10000", "length = 256"),
    )
    .unwrap();
    let tasks = plain_tasks(false);
    let (code, output) = run_with_tasks(&dir, &tasks, &placement_board("dual_good"));
    assert_eq!(code, 1, "{output}");
    assert!(output.contains("the cross-image topics (baro "), "{output}");
    assert!(
        output.contains("but mcu/dual.toml [shared] SRAM4 has 256 bytes"),
        "{output}"
    );
}

#[test]
fn statics_outside_the_bus_keep_the_two_image_example_from_passing() {
    // With the inventory, the same placement is refused: each image has
    // its own copy of a static, and the M4 tasks share statics with the
    // links and the control interrupt on the M7.
    let tasks = plain_tasks(true);
    let (code, output) = run_with_tasks(&dual_mcu(), &tasks, &placement_board("dual_good"));
    assert_eq!(code, 1, "{output}");
    for want in [
        "static shared::PREARM, shared::PREARM_MS, shared::BATTERY_LOW is touched by tasks of more than one image",
        "static platform_embassy::i2c::LOOP_BUSES, platform_embassy::i2c::LOOP_IRQ, platform_embassy::h7::i2c::LOOP_BUSES, platform_embassy::h7::i2c::LOOP_IRQ is touched by tasks of more than one image",
        "each image has its own copy, so it must become a topic first (ADR-0031 P5)",
    ] {
        assert!(output.contains(want), "missing '{want}'\n{output}");
    }
    assert!(!output.contains("crosses cores"), "{output}");
}

#[test]
fn a_single_core_static_touched_from_two_cores_of_one_image_is_rejected() {
    // The symmetric fixture: hover_save on the second core. Its topics are
    // plain; what refuses it is state it shares outside the bus.
    let tasks = plain_tasks(true);
    let (code, output) = run_with_tasks(&smp_mcu(), &tasks, &placement_board("smp_hover_save"));
    assert_eq!(code, 1, "{output}");
    for want in [
        "static params::HOVER_AT_MS is single-core (share = \"core\") but is touched on c0 (image 0: control) and c1 (image 0: hover_save): set by the control interrupt, cleared by hover_save",
        "static escid::SAVE_PENDING is single-core",
        "static platform_embassy::param_flash::PENDING, platform_embassy::h7::param_flash::PENDING, platform_embassy::h7::param_flash::STORE is single-core",
    ] {
        assert!(output.contains(want), "missing '{want}'\n{output}");
    }
    assert!(!output.contains("topic \""), "{output}");
    assert!(output.contains("REJECTED (4 errors)"), "{output}");
}

#[test]
fn statics_shared_within_an_image_may_cross_its_cores() {
    // The VTX task on the second core: its counters have one writer and
    // are read by the links on the first core (share = "image").
    let tasks = plain_tasks(true);
    let (code, output) = run_with_tasks(&smp_mcu(), &tasks, &placement_board("smp_vtx"));
    assert_eq!(code, 0, "{output}");
    assert!(output.contains("c1.io: spawn [\"vtx\"]"), "{output}");
}

/// `boardlint --statics ...` on one board: (exit code, output).
fn run_inventory(tasks: &Path, dirs: &[String]) -> (i32, String) {
    let mut cmd = Command::new(env!("CARGO_BIN_EXE_boardlint"));
    cmd.arg("--mcu-dir")
        .arg(real_mcu())
        .arg("--drivers")
        .arg(repo_root().join("crates/drivers/manifest.toml"))
        .arg("--tasks")
        .arg(tasks);
    for d in dirs {
        cmd.arg("--statics").arg(d);
    }
    let out = cmd
        .arg(repo_root().join("boards/geprc-f405-hd.toml"))
        .output()
        .expect("could not run boardlint");
    let output =
        String::from_utf8_lossy(&out.stdout).into_owned() + &String::from_utf8_lossy(&out.stderr);
    (out.status.code().unwrap_or(-1), output)
}

fn real_sources() -> Vec<String> {
    vec![
        repo_root()
            .join("crates/firmware/src")
            .display()
            .to_string(),
        format!(
            "platform_embassy={}",
            repo_root().join("crates/platform-embassy/src").display()
        ),
    ]
}

#[test]
fn the_inventory_names_every_static_of_the_firmware_and_its_platform_layer() {
    let (code, output) = run_inventory(
        &repo_root().join("crates/firmware/tasks.toml"),
        &real_sources(),
    );
    assert_eq!(code, 0, "{output}");
    assert!(!output.contains("INCOMPLETE"), "{output}");
    // The totals are not written here (parallel branches add statics): the
    // summary line must agree with the manifest, and every static the
    // sources have is a topic or a listed one (the run's exit code above
    // says that no listed static is missing from the sources).
    let line = output
        .lines()
        .find(|l| l.contains("shared-state inventory:"))
        .unwrap_or_else(|| panic!("no inventory line: {output}"));
    let numbers: Vec<usize> = line
        .split(|c: char| !c.is_ascii_digit())
        .filter(|w| !w.is_empty())
        .map(|w| w.parse().unwrap())
        .collect();
    let [statics, topics, single, image, rework, constant] = numbers[..] else {
        panic!("unexpected inventory line: {line}");
    };
    let text = std::fs::read_to_string(repo_root().join("crates/firmware/tasks.toml")).unwrap();
    let m = oxi_board::placement::TaskManifest::parse(&text).unwrap();
    let listed: usize = m.shared.iter().map(|s| s.statics.len()).sum();
    assert_eq!(topics, m.topic.len(), "{line}");
    assert_eq!(single + image + rework + constant, listed, "{line}");
    assert_eq!(statics, topics + listed, "{line}");
}

#[test]
fn a_static_missing_from_the_inventory_fails_the_run() {
    // A copy of the firmware source with one new static, and the real
    // manifest with one listed static removed.
    let dir = Path::new(env!("CARGO_TARGET_TMPDIR")).join("inventory_src");
    let _ = std::fs::remove_dir_all(&dir);
    std::fs::create_dir_all(&dir).unwrap();
    // The source has folders (a topic split into files): copied whole.
    fn copy_tree(from: &Path, to: &Path) {
        std::fs::create_dir_all(to).unwrap();
        for e in std::fs::read_dir(from).unwrap() {
            let p = e.unwrap().path();
            let dest = to.join(p.file_name().unwrap());
            if p.is_dir() {
                copy_tree(&p, &dest);
            } else {
                std::fs::copy(&p, &dest).unwrap();
            }
        }
    }
    copy_tree(&repo_root().join("crates/firmware/src"), &dir);
    let led = dir.join("led.rs");
    let text = std::fs::read_to_string(&led).unwrap();
    std::fs::write(
        &led,
        text + "\nstatic BLINKS: core::sync::atomic::AtomicU32 = core::sync::atomic::AtomicU32::new(0);\n",
    )
    .unwrap();
    let real = std::fs::read_to_string(repo_root().join("crates/firmware/tasks.toml")).unwrap();
    let tasks = dir.join("tasks.toml");
    std::fs::write(
        &tasks,
        real.replace("\"vtx::QUERIES\", ", "").replace(
            "statics = [\"targets::stm32::FW_STAMP\"]",
            "statics = [\"targets::stm32::FW_STAMP\", \"led::GONE\"]",
        ),
    )
    .unwrap();
    let mut dirs = real_sources();
    dirs[0] = dir.display().to_string();
    let (code, output) = run_inventory(&tasks, &dirs);
    assert_eq!(code, 1, "{output}");
    for want in [
        "led.rs:",
        "static led::BLINKS (core::sync::atomic::AtomicU32) is not in the tasks.toml inventory",
        "static vtx::QUERIES (AtomicU32) is not in the tasks.toml inventory",
        "[[shared]] names led::GONE, which the scanned sources do not have",
        "(INCOMPLETE)",
    ] {
        assert!(output.contains(want), "missing '{want}'\n{output}");
    }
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
