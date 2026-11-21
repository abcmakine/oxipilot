// SPDX-License-Identifier: GPL-3.0-or-later
//! Analog OSD (ADR-0027): the MAX7456 named by the board image's OSD
//! record, drawn from what the control loop and the I/O tasks already
//! publish, from a task on the I/O executor. Nothing here runs in the
//! control interrupt and the control step gets no new input.
//!
//! - **Settings:** `oxi_osd::settings`, a table of the platform's own (not
//!   the core's, not in the log header), loaded from its record in the
//!   parameter sector at boot, saved with the core's table by every Save,
//!   served over MAVLink as component 157 ([`handle`] in `main.rs`).
//! - **Chip life:** probe (OSDM), software reset, configure; then 10 frames
//!   a second, and once a second the check: VM0 no longer as configured
//!   (brown-out, the chip's own reset) starts over, a camera of the other
//!   standard (two checks in a row, `OSD_VIDEO` 0) or a new `OSD_VIDEO`
//!   configures again. A chip that does not answer is probed again every
//!   5 s, not in a loop.
//! - **Cost:** a frame renders into RAM and writes only the changed cells,
//!   at most [`SLICE_BYTES`] bytes per blocking SPI call and
//!   [`FRAME_SLICES`] calls per frame with a yield between them; the
//!   longest call is measured and shown in the status line.

use core::sync::atomic::{AtomicBool, AtomicU8, AtomicU32, Ordering};

use core_autopilot::params::{BAT_CELLS, BAT_DET_V, RC_MAP_FIRST};
use core_math::ext::QuatExt as _;
use core_types::{FlightMode, GnssFixType, ParamId, ParamValue as Value};
use oxi_drivers::osd::Standard;
use oxi_drivers::osd::max7456::{Max7456, OSDM_RESET};
use oxi_mavlink::{Name16, ParamValue, param_type};
use oxi_osd::settings::{self, COMPONENT_ID, Video};
use oxi_osd::{Attitude, Fix, Gnss, Link, Screen, Snapshot};
use platform_embassy::gpio::Pin;
use platform_embassy::param_flash;
use platform_embassy::spi::{SpiBus, SpiDev};

/// MAVLink component of the OSD settings (`MAV_COMP_ID_OSD`).
pub const COMPONENT: u8 = COMPONENT_ID;

/// The OSD settings in effect.
pub static TABLE: crate::topic::OsdTable = crate::topic::OsdTable::new();

/// Bytes per blocking SPI call (one `flush`): about 0.25 ms on a 5.25 MHz
/// bus.
pub const SLICE_BYTES: usize = 128;
/// SPI calls per frame at most; what is left waits for the next frame.
pub const FRAME_SLICES: usize = 4;
/// Frame period, ms.
const FRAME_MS: u64 = 100;
/// Frames between two chip checks (1 s).
const CHECK_EVERY: u32 = 10;
/// Wait before probing a chip that did not answer again, ms.
const RETRY_MS: u64 = 5000;

// Status for the status line and `OSD_STATUS`.
static STATE: AtomicU8 = AtomicU8::new(NONE);
const NONE: u8 = 0;
const STARTING: u8 = 1;
const NO_ANSWER: u8 = 2;
const RUNNING: u8 = 3;
static PAL: AtomicBool = AtomicBool::new(true);
static SYNC: AtomicBool = AtomicBool::new(false);
static FRAMES: AtomicU32 = AtomicU32::new(0);
static REINITS: AtomicU32 = AtomicU32::new(0);
static PROBES: AtomicU32 = AtomicU32::new(0);
static LAST_ID: AtomicU8 = AtomicU8::new(0);
static SPI_MAX_US: AtomicU32 = AtomicU32::new(0);
static SPI_KHZ: AtomicU32 = AtomicU32::new(0);
static BUS: AtomicU8 = AtomicU8::new(0);
/// What happened to the stored settings at boot: 0 defaults (nothing
/// stored), 1 loaded, 2 the record was damaged (defaults).
static BOOT: AtomicU8 = AtomicU8::new(0);

/// Loads the stored settings over the defaults (after `params::boot`,
/// which writes a pending save of both records).
pub fn boot() {
    let mut t = settings::defaults();
    let code = match t.load(param_flash::stored_osd()) {
        Ok(_) => 1,
        Err(oxi_params::StorageError::BadChecksum) => 2,
        Err(_) => 0,
    };
    BOOT.store(code, Ordering::Relaxed);
    TABLE.publish(t);
}

/// The settings as the next Save writes them; returns the length.
pub fn encode(out: &mut [u8]) -> usize {
    TABLE
        .latest()
        .unwrap_or_else(settings::defaults)
        .encode(out)
}

// Every save must fit the record, or a Save would drop the OSD settings.
const _: () = assert!(
    oxi_params::STORAGE_OVERHEAD + settings::COUNT * oxi_params::ENTRY_LEN
        <= param_flash::OSD_MAX_LEN
);

/// The OSD chip of the board image: its SPI device and the bus clock.
pub struct Setup {
    dev: SpiDev,
}

/// The chip from the board image's OSD record; `None` on a board without
/// one (nothing runs then).
pub fn setup(b: &oxi_board::image::BoardImage) -> Option<Setup> {
    let (o, bus) = b.osd()?;
    let (spi, hz) = SpiBus::init_max_hz(bus, u32::from(o.spi_khz) * 1000).ok()?;
    let cs = Pin::from_code(o.cs)?;
    SPI_KHZ.store(hz / 1000, Ordering::Relaxed);
    BUS.store(bus.instance, Ordering::Relaxed);
    STATE.store(STARTING, Ordering::Relaxed);
    Some(Setup {
        dev: spi.device(cs),
    })
}

/// Whether the board has an OSD chip (its status line is in the rotation).
pub fn present() -> bool {
    STATE.load(Ordering::Relaxed) != NONE
}

fn now_us() -> u64 {
    embassy_time::Instant::now().as_micros()
}

/// The standard to configure: `OSD_VIDEO`, or the camera's, PAL without
/// one.
fn wanted(video: Video, camera: Option<Standard>) -> Standard {
    match video {
        Video::Pal => Standard::Pal,
        Video::Ntsc => Standard::Ntsc,
        Video::Auto => camera.unwrap_or(Standard::Pal),
    }
}

/// Probe, reset and configure; `Err` when the chip does not answer.
async fn start(chip: &mut Max7456<SpiDev>, video: Video) -> Result<Standard, ()> {
    let _ = PROBES.fetch_add(1, Ordering::Relaxed);
    if let Err(e) = chip.detect() {
        if let oxi_drivers::DriverError::WhoAmI { got, .. } = e {
            LAST_ID.store(got, Ordering::Relaxed);
        }
        return Err(());
    }
    LAST_ID.store(OSDM_RESET, Ordering::Relaxed);
    chip.start_reset().map_err(|_| ())?;
    let mut done = false;
    for _ in 0..10 {
        embassy_time::Timer::after_millis(1).await;
        if chip.reset_done().map_err(|_| ())? {
            done = true;
            break;
        }
    }
    if !done {
        return Err(());
    }
    // The camera's standard, if one is there (the chip has just reset;
    // STAT reads what it sees).
    let camera = chip.check().ok().and_then(|(_, s)| s.detected());
    let std = wanted(video, camera);
    chip.configure(std).map_err(|_| ())?;
    PAL.store(std == Standard::Pal, Ordering::Relaxed);
    Ok(std)
}

/// Draws the OSD for as long as the firmware runs.
#[embassy_executor::task]
pub async fn task(s: Setup) -> ! {
    let mut chip = Max7456::new(s.dev);
    // The chip needs a moment after power-up before it answers.
    embassy_time::Timer::after_millis(500).await;
    let mut armed_at_us: Option<u64> = None;
    let mut flown_s: u32 = 0;
    loop {
        let video = TABLE.latest().map_or(Video::Auto, |t| settings::video(&t));
        let Ok(mut std) = start(&mut chip, video).await else {
            STATE.store(NO_ANSWER, Ordering::Relaxed);
            embassy_time::Timer::after_millis(RETRY_MS).await;
            continue;
        };
        STATE.store(RUNNING, Ordering::Relaxed);
        // Nothing the chip shows is known: `0x00` is never drawn, so the
        // first frames repaint every cell.
        let mut shown = [0u8; oxi_drivers::osd::CELLS];
        let mut other_seen = 0u8;
        let mut ticker = embassy_time::Ticker::every(embassy_time::Duration::from_millis(FRAME_MS));
        let mut frame: u32 = 0;
        'run: loop {
            ticker.next().await;
            frame = frame.wrapping_add(1);
            let table = TABLE.latest().unwrap_or_else(settings::defaults);
            if frame.is_multiple_of(CHECK_EVERY) {
                let Ok((lost, stat)) = chip.check() else {
                    break 'run;
                };
                SYNC.store(stat.sync(), Ordering::Relaxed);
                let video = settings::video(&table);
                if lost {
                    let _ = REINITS.fetch_add(1, Ordering::Relaxed);
                    break 'run;
                }
                // A camera of the other standard: twice in a row before
                // switching (the status settles after a plug-in).
                let want = wanted(video, stat.detected().or(Some(std)));
                other_seen = if want == std {
                    0
                } else {
                    other_seen.saturating_add(1)
                };
                if other_seen >= 2 || (video != Video::Auto && want != std) {
                    if chip.configure(want).is_err() {
                        break 'run;
                    }
                    std = want;
                    PAL.store(std == Standard::Pal, Ordering::Relaxed);
                    shown = [0; oxi_drivers::osd::CELLS];
                    other_seen = 0;
                }
            }
            // Flight time: armed time of the current flight.
            let o = crate::OUTPUTS.latest();
            let armed = o.as_ref().is_some_and(core_types::Outputs::is_armed);
            let now = now_us();
            match (armed, armed_at_us) {
                (true, None) => {
                    armed_at_us = Some(now);
                    flown_s = 0;
                }
                (true, Some(t0)) => {
                    flown_s = u32::try_from(now.saturating_sub(t0) / 1_000_000).unwrap_or(u32::MAX);
                }
                (false, _) => armed_at_us = None,
            }
            let mut screen = Screen::new(std.rows());
            let snap = snapshot(o.as_ref(), flown_s);
            oxi_osd::render(&table, &snap, &mut screen);
            let n = std.cells();
            for k in 0..FRAME_SLICES {
                if k > 0 {
                    embassy_futures::yield_now().await;
                }
                let t0 = now_us();
                let r = chip.flush(&mut shown[..n], &screen.cells[..n], SLICE_BYTES);
                let us = u32::try_from(now_us().saturating_sub(t0)).unwrap_or(u32::MAX);
                let _ = SPI_MAX_US.fetch_max(us, Ordering::Relaxed);
                match r {
                    Ok(0) => break,
                    Ok(_) => {}
                    Err(_) => break 'run,
                }
            }
            let _ = FRAMES.fetch_add(1, Ordering::Relaxed);
        }
        STATE.store(STARTING, Ordering::Relaxed);
    }
}

/// The published data the OSD shows.
fn snapshot(o: Option<&core_types::Outputs>, flown_s: u32) -> Snapshot<'static> {
    let params = crate::params::TABLE.latest();
    let armed = o.is_some_and(core_types::Outputs::is_armed);
    let mode = o.map_or(FlightMode::Disarmed, |o| o.mode);
    let battery_v = crate::battery::voltage_v();
    let cells = match (params.as_ref(), battery_v) {
        (Some(p), _) if p.i32(BAT_CELLS) > 0 => u8::try_from(p.i32(BAT_CELLS)).unwrap_or(0),
        (Some(p), Some(v)) => core_autopilot::battery::count_cells(v, p.f32(BAT_DET_V)),
        _ => 0,
    };
    let warning = if mode == FlightMode::SafetyOverride {
        Some("failsafe")
    } else if crate::BATTERY_LOW.load(Ordering::Relaxed) {
        Some("low battery")
    } else if let Some(r) = crate::prearm_refusal() {
        Some(crate::notices::reason(r))
    } else if crate::gnss::INSTANCE.load(Ordering::Relaxed) != 0
        && o.is_some_and(|o| !o.state.flags.supports_position_control())
    {
        // A GNSS receiver is fitted but there is no position (ADR-0035
        // amendment): armed, the horizontal fence and Return are off.
        Some(oxi_report::ARMED_WITHOUT_POSITION)
    } else {
        None
    };
    let state = o.map(|o| o.state);
    let vertical = state.filter(|s| s.flags.vertical_valid);
    let link = match crate::rc::health() {
        None => Link::None,
        Some(false) => Link::Lost,
        Some(true) => Link::Up(crate::rc::link_quality()),
    };
    let throttle_pct = if crate::rc::health() == Some(true) {
        let ch = params
            .as_ref()
            .and_then(|p| usize::try_from(p.i32(RC_MAP_FIRST + 2) - 1).ok());
        ch.and_then(crate::rc::channel_us)
            .map(|us| u8::try_from((us.clamp(1000, 2000) - 1000) / 10).unwrap_or(100))
    } else {
        None
    };
    let gnss = (crate::gnss::INSTANCE.load(Ordering::Relaxed) != 0).then(|| {
        crate::gnss::FIX.latest().map_or(
            Gnss {
                satellites: 0,
                fix: Fix::None,
            },
            |f| Gnss {
                satellites: f.satellites,
                fix: match f.fix_type {
                    GnssFixType::NoFix => Fix::None,
                    GnssFixType::Fix2d => Fix::D2,
                    _ => Fix::D3,
                },
            },
        )
    });
    let attitude = state.filter(|s| s.flags.attitude_valid).map(|s| {
        let e = s.att.to_euler();
        Attitude {
            roll_rad: e.x,
            pitch_rad: e.y,
            yaw_rad: e.z,
        }
    });
    Snapshot {
        armed,
        mode,
        battery_v,
        cells,
        warning,
        flight_s: flown_s,
        altitude_m: o
            .filter(|o| o.state.flags.vertical_valid)
            .map(|o| o.height_m),
        climb_mps: vertical.map(|s| s.climb_rate_mps()),
        throttle_pct,
        link,
        gnss,
        attitude,
    }
}

/// `osd pal auto cam frames N re R spi Mus`, or why it does not run.
pub fn text(t: &mut impl core::fmt::Write) {
    let bus = BUS.load(Ordering::Relaxed);
    match STATE.load(Ordering::Relaxed) {
        NONE => {
            let _ = write!(t, "osd: none on this board");
        }
        STARTING => {
            let _ = write!(t, "osd spi{bus}: starting, settings {}", boot_text());
        }
        NO_ANSWER => {
            let _ = write!(
                t,
                "osd spi{bus}: not answering (OSDM {:#04x}), tries {}",
                LAST_ID.load(Ordering::Relaxed),
                PROBES.load(Ordering::Relaxed)
            );
        }
        _ => {
            let fixed = TABLE
                .latest()
                .is_some_and(|t| settings::video(&t) != Video::Auto);
            let _ = write!(
                t,
                "osd {} {} {} frames {} re {} spi {}us",
                if PAL.load(Ordering::Relaxed) {
                    "pal"
                } else {
                    "ntsc"
                },
                if fixed { "set" } else { "auto" },
                if SYNC.load(Ordering::Relaxed) {
                    "cam"
                } else {
                    "no cam"
                },
                FRAMES.load(Ordering::Relaxed),
                REINITS.load(Ordering::Relaxed),
                SPI_MAX_US.load(Ordering::Relaxed)
            );
        }
    }
}

/// `OSD_STATUS` (read-only, after the table): 0 no OSD on this board,
/// 1 starting or the chip does not answer, 2 drawing without a camera,
/// 3 drawing over a PAL camera, 4 over an NTSC camera.
pub fn status_code() -> i32 {
    match STATE.load(Ordering::Relaxed) {
        NONE => 0,
        STARTING | NO_ANSWER => 1,
        _ if !SYNC.load(Ordering::Relaxed) => 2,
        _ if PAL.load(Ordering::Relaxed) => 3,
        _ => 4,
    }
}

/// Stored-settings outcome at boot for the status line.
fn boot_text() -> &'static str {
    match BOOT.load(Ordering::Relaxed) {
        1 => "loaded",
        2 => "damaged (defaults)",
        _ => "defaults",
    }
}

fn status_name() -> Name16 {
    Name16::from_name("OSD_STATUS")
}

/// Parameters of component 157: the table, then `OSD_STATUS`.
pub const fn count() -> usize {
    settings::COUNT + 1
}

/// Index of `name` among them.
pub fn index_of(name: Name16) -> Option<usize> {
    if name.0 == status_name().0 {
        return Some(settings::COUNT);
    }
    TABLE.latest()?.index_of(&ParamId::from_bytes(name.0))
}

/// `PARAM_VALUE` for index `i`, sent as component 157.
pub fn value(i: usize) -> Option<ParamValue> {
    let count = u16::try_from(count()).ok()?;
    let index = u16::try_from(i).ok()?;
    if i == settings::COUNT {
        #[allow(clippy::cast_precision_loss, reason = "0..=4")]
        return Some(ParamValue {
            param_value: status_code() as f32,
            param_count: count,
            param_index: index,
            param_id: status_name(),
            param_type: param_type::INT32,
        });
    }
    let t = TABLE.latest()?;
    let d = t.defs().get(i)?;
    #[allow(clippy::cast_precision_loss, reason = "small integers")]
    let v = match t.get(i)? {
        Value::I32(n) => n as f32,
        Value::F32(f) => f,
        Value::Bool(b) => f32::from(u8::from(b)),
    };
    Some(ParamValue {
        param_value: v,
        param_count: count,
        param_index: index,
        param_id: Name16::from_name(d.name),
        param_type: param_type::INT32,
    })
}

/// A `PARAM_SET` to component 157: applied at once when valid (the next
/// frame draws it); the answer carries the value in effect either way.
/// `OSD_STATUS` is read-only; unknown names are dropped.
pub fn request_set(name: Name16, v: f32) -> Option<usize> {
    let i = index_of(name)?;
    if i == settings::COUNT {
        return Some(i);
    }
    let mut t = TABLE.latest()?;
    #[allow(
        clippy::cast_possible_truncation,
        reason = "C cast, checked by the table"
    )]
    let value = Value::I32(v as i32);
    if settings::set(&mut t, &ParamId::from_bytes(name.0), value).is_ok() {
        TABLE.publish(t);
    }
    Some(i)
}
