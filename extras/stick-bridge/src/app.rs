// SPDX-License-Identifier: BSD-3-Clause
//! The mapping window: one instruction at a time with a picture of the
//! movement, a bar that fills while it is held, and a live picture of
//! what the vehicle would get. The window itself opens no link; its
//! Connect button starts the bridge with the saved mapping (`launch.rs`).

use std::path::PathBuf;
use std::time::{Duration, Instant};

use eframe::egui::{self, Align2, Color32, FontId, Pos2, Rect, RichText, Sense, Stroke, Vec2};

use crate::input::{Info, Input, Sample};
use crate::launch::Bridge;
use crate::mapping::Mapping;
use crate::wizard::{Cue, Phase, Step, Wizard};

const GREEN: Color32 = Color32::from_rgb(46, 160, 90);
const RED: Color32 = Color32::from_rgb(210, 70, 60);
const BLUE: Color32 = Color32::from_rgb(60, 130, 230);

pub fn run(out: PathBuf, link: String) -> Result<(), String> {
    let input = Input::new()?;
    let options = eframe::NativeOptions {
        viewport: egui::ViewportBuilder::default()
            .with_title("stick-bridge: map your radio")
            .with_inner_size([760.0, 700.0])
            .with_min_inner_size([620.0, 560.0]),
        ..Default::default()
    };
    // A mapping saved earlier is what the window opens with.
    let earlier = std::fs::read_to_string(&out)
        .ok()
        .map(|text| Mapping::from_toml(&text));
    let (wizard, saved) = match earlier {
        Some(Ok(map)) => (
            Wizard::loaded(map),
            Some((format!("Loaded from {}", out.display()), true)),
        ),
        Some(Err(e)) => (
            Wizard::new(),
            Some((format!("{} was not read: {e}", out.display()), false)),
        ),
        None => (Wizard::new(), None),
    };
    let app = App {
        input,
        wizard,
        started: Instant::now(),
        out,
        saved,
        show_raw: false,
        link,
        bridge: None,
        bridge_error: None,
    };
    eframe::run_native(
        "stick-bridge",
        options,
        Box::new(move |_cc| Ok(Box::new(app))),
    )
    .map_err(|e| format!("the window could not be opened: {e}"))
}

struct App {
    input: Input,
    wizard: Wizard,
    started: Instant,
    out: PathBuf,
    /// The result of the last save: the message and whether it worked.
    saved: Option<(String, bool)>,
    show_raw: bool,
    /// The vehicle link the Connect button uses (`run --link`).
    link: String,
    bridge: Option<Bridge>,
    bridge_error: Option<String>,
}

impl eframe::App for App {
    fn update(&mut self, ctx: &egui::Context, _frame: &mut eframe::Frame) {
        let _ = self.input.poll();
        let pad = self.input.first();
        let sample = pad.as_ref().map(|p| p.1.clone()).unwrap_or_default();
        let now = u64::try_from(self.started.elapsed().as_millis()).unwrap_or(u64::MAX);
        if pad.is_some() {
            self.wizard.tick(now, &sample);
        }

        let _ = egui::CentralPanel::default().show(ctx, |ui| {
            let _ = egui::ScrollArea::vertical().show(ui, |ui| {
                Self::header(ui, pad.as_ref().map(|p| &p.0));
                ui.add_space(8.0);
                self.steps(ui);
                ui.add_space(8.0);
                self.instruction(ui, pad.is_some());
                ui.add_space(12.0);
                self.result(ui, pad.as_ref().map(|p| &p.0), &sample);
                ui.add_space(12.0);
                self.connect(ui);
                ui.add_space(12.0);
                self.raw(ui, &sample);
            });
        });
        ctx.request_repaint_after(Duration::from_millis(16));
    }
}

impl App {
    fn header(ui: &mut egui::Ui, info: Option<&Info>) {
        let _ = ui.heading("Map your radio");
        match info {
            Some(i) => {
                let _ = ui.label(format!(
                    "Controller: {} (vendor {:04x}, product {:04x}). Nothing is sent to a vehicle before Connect.",
                    i.name, i.vendor, i.product
                ));
            }
            None => {
                let _ = ui.colored_label(
                    RED,
                    "No controller. Plug the radio in and choose USB Joystick (HID) on it.",
                );
            }
        }
    }

    /// The row of steps: done, current, to come.
    fn steps(&self, ui: &mut egui::Ui) {
        let _ = ui.horizontal_wrapped(|ui| {
            for (i, step) in Step::ASKED.iter().enumerate() {
                let now = *step == self.wizard.step();
                let done = self.wizard.is_done(*step);
                let text = format!("{}. {}", i + 1, step.name());
                let text = if done { format!("{text}  ✔") } else { text };
                let color = if now {
                    BLUE
                } else if done {
                    GREEN
                } else {
                    ui.visuals().weak_text_color()
                };
                let mut rich = RichText::new(text).color(color);
                if now {
                    rich = rich.strong();
                }
                let _ = ui.label(rich);
                ui.add_space(10.0);
            }
        });
    }

    fn instruction(&mut self, ui: &mut egui::Ui, connected: bool) {
        let (headline, detail, cue) = self.wizard.prompt();
        let _ = egui::Frame::group(ui.style()).show(ui, |ui| {
            ui.set_width(ui.available_width());
            let _ = ui.horizontal(|ui| {
                picture(ui, cue);
                ui.add_space(12.0);
                let _ = ui.vertical(|ui| {
                    ui.add_space(8.0);
                    let color = if cue == Cue::Tick {
                        GREEN
                    } else {
                        ui.visuals().strong_text_color()
                    };
                    let _ = ui.label(RichText::new(headline).size(26.0).strong().color(color));
                    let _ = ui.label(RichText::new(detail).size(15.0));
                    ui.add_space(8.0);
                    let waiting =
                        self.wizard.step() != Step::Done && self.wizard.phase() != Phase::Confirmed;
                    if waiting && connected {
                        let _ = ui.add(
                            egui::ProgressBar::new(self.wizard.hold())
                                .desired_width(320.0)
                                .desired_height(14.0),
                        );
                    }
                });
            });
            ui.add_space(6.0);
            let _ = ui.horizontal(|ui| {
                if ui.button("◀ Ask again").clicked() {
                    self.wizard.back();
                    self.saved = None;
                }
                let switch = matches!(self.wizard.step(), Step::Arm | Step::Kill);
                if switch && ui.button("I have no such switch").clicked() {
                    self.wizard.skip();
                }
                if ui.button("Start over").clicked() {
                    self.wizard.restart();
                    self.saved = None;
                }
            });
        });
    }

    /// What the vehicle would get, as two sticks and two lamps.
    fn result(&mut self, ui: &mut egui::Ui, info: Option<&Info>, sample: &Sample) {
        let map = self.wizard.map.clone();
        let _ = ui.label(RichText::new("What the vehicle would get").strong());
        let _ = ui.horizontal(|ui| {
            let yaw = map.yaw.map(|s| s.centred(sample));
            let throttle = map.throttle.map(|s| s.throttle(sample) * 2 - 1000);
            let roll = map.roll.map(|s| s.centred(sample));
            let pitch = map.pitch.map(|s| s.centred(sample));
            gimbal(ui, "yaw", "throttle", yaw, throttle);
            ui.add_space(16.0);
            gimbal(ui, "roll", "pitch", roll, pitch);
            ui.add_space(16.0);
            let _ = ui.vertical(|ui| {
                ui.add_space(20.0);
                lamp(ui, "ARMED", "disarmed", map.arm.map(|s| s.on(sample)), RED);
                ui.add_space(8.0);
                lamp(ui, "STOP", "normal", map.kill.map(|s| s.on(sample)), RED);
                ui.add_space(8.0);
                let _ = ui.label(numbers(&map, sample));
            });
        });
        ui.add_space(6.0);
        let _ = ui.horizontal(|ui| {
            let ready = map.has_sticks() && info.is_some();
            let save = egui::Button::new(RichText::new("Save mapping").size(16.0));
            if ui.add_enabled(ready, save).clicked()
                && let Some(info) = info
            {
                self.saved = Some(save_file(&self.out, &map.to_toml(info)));
            }
            match &self.saved {
                Some((text, ok)) => {
                    let _ = ui.colored_label(if *ok { GREEN } else { RED }, text);
                }
                None if !ready => {
                    let _ = ui.weak("The four sticks are needed before saving.");
                }
                None => {
                    let _ = ui.weak(format!("to {}", self.out.display()));
                }
            }
        });
    }

    /// The bridge from here: Connect runs it with the saved mapping, and
    /// what it prints is shown below the button.
    fn connect(&mut self, ui: &mut egui::Ui) {
        let _ = ui.label(RichText::new("Fly with it").strong());
        let running = self.bridge.as_mut().is_some_and(Bridge::running);
        let _ = ui.horizontal(|ui| {
            let _ = ui.label("Vehicle link");
            let _ = ui.add_enabled(
                !running,
                egui::TextEdit::singleline(&mut self.link).desired_width(220.0),
            );
            if running {
                let stop = egui::Button::new(RichText::new("Disconnect").size(16.0));
                if ui.add(stop).clicked() {
                    self.bridge = None;
                }
                let _ = ui.colored_label(GREEN, "bridge running");
            } else {
                let saved = self.out.is_file();
                let go = egui::Button::new(RichText::new("Connect").size(16.0));
                if ui.add_enabled(saved, go).clicked() {
                    match Bridge::start(&self.out, self.link.trim()) {
                        Ok(b) => {
                            self.bridge = Some(b);
                            self.bridge_error = None;
                        }
                        Err(e) => self.bridge_error = Some(e),
                    }
                }
                if !saved {
                    let _ = ui.weak("Save the mapping first.");
                } else if self.bridge.is_some() {
                    let _ = ui.colored_label(RED, "bridge ended");
                }
            }
        });
        let _ = ui.weak(
            "ble, ble:ADDRESS, serial:PORT or udp:ADDR:PORT. The arm switch arms the vehicle.              The ground station connects on UDP 127.0.0.1:14550. Disconnect while armed              leaves the vehicle to its RC-loss rule.",
        );
        if let Some(e) = &self.bridge_error {
            let _ = ui.colored_label(RED, e);
        }
        if let Some(b) = &self.bridge {
            for line in b.lines() {
                let _ = ui.add(egui::Label::new(RichText::new(line).monospace().size(11.0)).wrap());
            }
        }
    }

    fn raw(&mut self, ui: &mut egui::Ui, sample: &Sample) {
        let _ = ui.checkbox(&mut self.show_raw, "Show everything the radio reports");
        if !self.show_raw {
            return;
        }
        for &(code, v) in &sample.axes {
            let _ = ui.horizontal(|ui| {
                let _ = ui.monospace(format!("axis {code:>6} {v:>6}"));
                #[allow(clippy::cast_precision_loss)]
                let f = (v + 1000) as f32 / 2000.0;
                let _ = ui.add(
                    egui::ProgressBar::new(f)
                        .desired_width(260.0)
                        .desired_height(8.0),
                );
            });
        }
        let down: Vec<String> = sample
            .buttons
            .iter()
            .filter(|b| b.1)
            .map(|b| b.0.to_string())
            .collect();
        let _ = ui.monospace(format!(
            "{} buttons, down: {}",
            sample.buttons.len(),
            if down.is_empty() {
                "none".to_owned()
            } else {
                down.join(" ")
            }
        ));
    }
}

fn numbers(map: &Mapping, sample: &Sample) -> String {
    let show = |v: Option<i32>| v.map_or_else(|| "   -".to_owned(), |v| format!("{v:>5}"));
    format!(
        "roll {}  pitch {}\nthrottle {}  yaw {}",
        show(map.roll.map(|s| s.centred(sample))),
        show(map.pitch.map(|s| s.centred(sample))),
        show(map.throttle.map(|s| s.throttle(sample))),
        show(map.yaw.map(|s| s.centred(sample))),
    )
}

fn save_file(out: &PathBuf, text: &str) -> (String, bool) {
    if let Some(dir) = out.parent().filter(|d| !d.as_os_str().is_empty())
        && let Err(e) = std::fs::create_dir_all(dir)
    {
        return (format!("Not saved: {}: {e}", dir.display()), false);
    }
    match std::fs::write(out, text) {
        Ok(()) => {
            let shown = std::fs::canonicalize(out).unwrap_or_else(|_| out.clone());
            (format!("Saved to {}", shown.display()), true)
        }
        Err(e) => (format!("Not saved: {}: {e}", out.display()), false),
    }
}

/// The picture of the movement asked for: a stick with an arrow, a
/// switch, a hand, or a tick.
#[allow(clippy::many_single_char_names)]
fn picture(ui: &mut egui::Ui, cue: Cue) {
    let (resp, p) = ui.allocate_painter(Vec2::splat(120.0), Sense::hover());
    let r = resp.rect;
    let c = r.center();
    let ink = ui.visuals().text_color();
    let faint = ui.visuals().weak_text_color();
    let _ = p.rect_filled(r, 10.0, ui.visuals().extreme_bg_color);
    let arrow = |dir: Vec2| {
        let _ = p.circle_stroke(c, 34.0, Stroke::new(1.5, faint));
        let _ = p.circle_filled(c + dir * 34.0, 13.0, BLUE);
        p.arrow(c - dir * 8.0, dir * 30.0, Stroke::new(3.0, BLUE));
    };
    match cue {
        Cue::Left => arrow(Vec2::new(-1.0, 0.0)),
        Cue::Right => arrow(Vec2::new(1.0, 0.0)),
        Cue::Up => arrow(Vec2::new(0.0, -1.0)),
        Cue::Down => arrow(Vec2::new(0.0, 1.0)),
        Cue::FlipOn | Cue::FlipBack => {
            let on = cue == Cue::FlipOn;
            let base = Rect::from_center_size(c + Vec2::new(0.0, 22.0), Vec2::new(64.0, 18.0));
            let _ = p.rect_filled(base, 5.0, faint);
            let tip = c + Vec2::new(if on { 24.0 } else { -24.0 }, -26.0);
            let _ = p.line_segment([c + Vec2::new(0.0, 16.0), tip], Stroke::new(7.0, ink));
            let _ = p.circle_filled(tip, 9.0, if on { RED } else { GREEN });
        }
        Cue::HandsOff => {
            let _ = p.text(
                c,
                Align2::CENTER_CENTER,
                "hands\noff",
                FontId::proportional(22.0),
                ink,
            );
        }
        Cue::Tick => {
            let _ = p.circle_filled(c, 36.0, GREEN);
            let a = c + Vec2::new(-16.0, 2.0);
            let b = c + Vec2::new(-4.0, 14.0);
            let d = c + Vec2::new(18.0, -12.0);
            let _ = p.line_segment([a, b], Stroke::new(6.0, Color32::WHITE));
            let _ = p.line_segment([b, d], Stroke::new(6.0, Color32::WHITE));
        }
    }
}

/// One stick of the result: a square with a dot. `x` and `y` are
/// -1000..1000 (right and up positive); an axis not mapped yet stays in
/// the middle and its name is shown faint.
#[allow(clippy::many_single_char_names)]
fn gimbal(ui: &mut egui::Ui, x_name: &str, y_name: &str, x: Option<i32>, y: Option<i32>) {
    const SIZE: f32 = 170.0;
    const HALF: f32 = 62.0;
    let (resp, p) = ui.allocate_painter(Vec2::new(SIZE, SIZE + 22.0), Sense::hover());
    let r = Rect::from_min_size(resp.rect.min, Vec2::splat(SIZE));
    let c = r.center();
    let faint = ui.visuals().weak_text_color();
    let ink = ui.visuals().text_color();
    let _ = p.rect_filled(r, 10.0, ui.visuals().extreme_bg_color);
    let _ = p.line_segment(
        [c - Vec2::new(HALF, 0.0), c + Vec2::new(HALF, 0.0)],
        Stroke::new(1.0, faint),
    );
    let _ = p.line_segment(
        [c - Vec2::new(0.0, HALF), c + Vec2::new(0.0, HALF)],
        Stroke::new(1.0, faint),
    );
    #[allow(clippy::cast_precision_loss)]
    let at = |v: Option<i32>| v.unwrap_or(0) as f32 / 1000.0 * HALF;
    let dot = Pos2::new(c.x + at(x), c.y - at(y));
    let live = x.is_some() || y.is_some();
    let _ = p.circle_filled(dot, 11.0, if live { BLUE } else { faint });
    let label = |name: &str, set: bool| -> (String, Color32) {
        (name.to_owned(), if set { ink } else { faint })
    };
    let (tx, cx) = label(x_name, x.is_some());
    let (ty, cy) = label(y_name, y.is_some());
    let _ = p.text(
        Pos2::new(c.x, r.max.y + 11.0),
        Align2::CENTER_CENTER,
        format!("↔ {tx}"),
        FontId::proportional(14.0),
        cx,
    );
    let _ = p.text(
        Pos2::new(r.min.x + 6.0, r.min.y + 6.0),
        Align2::LEFT_TOP,
        format!("↕ {ty}"),
        FontId::proportional(14.0),
        cy,
    );
}

/// A switch of the result: a lamp that is lit while the switch is on.
fn lamp(ui: &mut egui::Ui, on_text: &str, off_text: &str, state: Option<bool>, lit: Color32) {
    let _ = ui.horizontal(|ui| {
        let (resp, p) = ui.allocate_painter(Vec2::splat(22.0), Sense::hover());
        let faint = ui.visuals().weak_text_color();
        let color = match state {
            Some(true) => lit,
            Some(false) => GREEN,
            None => faint,
        };
        let _ = p.circle_filled(resp.rect.center(), 9.0, color);
        let text = match state {
            Some(true) => RichText::new(on_text).strong().color(lit),
            Some(false) => RichText::new(off_text),
            None => RichText::new(format!("{off_text} (not set)")).color(faint),
        };
        let _ = ui.label(text.size(16.0));
    });
}
