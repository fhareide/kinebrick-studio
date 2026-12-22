//! The splash screen: the logo, the wordmark and a Technic-beam loader, with the logo's gear and
//! crank turning slowly behind. At start it shows while the first model loads (at least
//! [`MIN_SHOWN`], then it fades; a click skips it); Help › About shows it until clicked. Drawn as
//! a card in the middle of the window or over the whole window, as the settings say, with the
//! credits for the data the app runs on where the loader would be. At the very
//! first start it carries the beta notice instead of the loader, and stays until closed.
//! The wordmark wears a BETA badge.

use crate::settings::SplashStyle;
use crate::theme::{self, P};
use egui::{Align2, Color32, ColorImage, FontId, Id, Pos2, Rect, Sense, Shape, Stroke, TextureHandle, TextureOptions, Vec2, pos2, vec2};
use std::f32::consts::{FRAC_PI_2, FRAC_PI_4, PI, TAU};
use std::time::{Duration, Instant};

const MIN_SHOWN: Duration = Duration::from_millis(1400);
/// How long the full beam stays once loading is done, before the fade.
const HOLD: Duration = Duration::from_millis(250);
const FADE: Duration = Duration::from_millis(350);
const GIVE_UP: Duration = Duration::from_secs(20);
/// Holes in the loader beam.
const HOLES: usize = 15;
/// The size the layout is drawn at; a card is a scaled-down copy.
const DESIGN: Vec2 = vec2(960.0, 600.0);

const GROUND: Color32 = Color32::from_rgb(0x1c, 0x1c, 0x1c);
const DOT: Color32 = Color32::from_rgb(0x2c, 0x2c, 0x2c);
const BEAM_FILL: Color32 = Color32::from_rgb(0x22, 0x22, 0x22);
const BEAM_EDGE: Color32 = Color32::from_rgb(0x3e, 0x3e, 0x3e);
const HOLE_EMPTY: Color32 = Color32::from_rgb(0x48, 0x48, 0x48);
const TAGLINE: Color32 = Color32::from_rgb(0xb4, 0xb4, 0xac);

#[derive(Debug)]
pub struct Splash {
    started: Instant,
    /// When the fade starts: set once loading is done, or now on a click.
    fade_from: Option<Instant>,
    style: SplashStyle,
    /// Help › About: no loading, stays until clicked.
    about: bool,
    /// The first start: the beta notice and a Close button; stays until that is pressed.
    notice: bool,
    /// The notice was closed (the caller remembers it in the settings).
    pub notice_closed: bool,
}

/// What the beta notice says.
const NOTICE: &str = "Kinebrick Studio is in beta. Things can change between versions, and some changes may break \
what worked before: the file format, part data, how models simulate. Keep copies of the models you care about, \
and tell us what breaks.";

/// Help › About's credits: what is credited, then its source, licence and any notice. The LDraw
/// wording is the one LDraw.org asks for; CC BY-SA also asks to say that the data was combined.
const CREDITS: [(&str, &str); 2] = [
    ("The LDraw Parts Library", "ldraw.org · CC BY 4.0 · LDraw™ is a trademark owned and licensed by the Estate of James Jessiman"),
    (
        "LDCad Shadow Library by Roland Melkert",
        "Connector data, used with fixes of our own · github.com/RolandMelkert/LDCadShadowLibrary · CC BY-SA 4.0",
    ),
];

impl Splash {
    /// The splash at start; `None` when the settings turn it off.
    pub fn at_start(style: SplashStyle) -> Option<Self> {
        (style != SplashStyle::Off).then(|| Self {
            started: Instant::now(),
            fade_from: None,
            style,
            about: false,
            notice: false,
            notice_closed: false,
        })
    }

    /// The first start: the beta notice with a Close button (a card, even if the splash is off).
    pub fn beta_notice(style: SplashStyle) -> Self {
        let style = if style == SplashStyle::Off { SplashStyle::Card } else { style };
        Self { started: Instant::now(), fade_from: None, style, about: false, notice: true, notice_closed: false }
    }

    /// Help › About (a card when the start-up splash is off).
    pub fn about(style: SplashStyle) -> Self {
        let style = if style == SplashStyle::Off { SplashStyle::Card } else { style };
        Self { started: Instant::now(), fade_from: None, style, about: true, notice: false, notice_closed: false }
    }

    /// Draws the splash over everything. `ready`: the first model is in (or there is none);
    /// `status`: what is loading. Returns `false` once it has faded out (drop it then).
    pub fn show(&mut self, ctx: &egui::Context, ready: bool, status: &str) -> bool {
        let now = Instant::now();
        // A load that never reports back does not keep the window covered.
        let ready = !self.about && !self.notice && (ready || now.duration_since(self.started) > GIVE_UP);
        if ready && self.fade_from.is_none() {
            self.fade_from = Some((self.started + MIN_SHOWN).max(now + HOLD));
        }
        let alpha = match self.fade_from {
            Some(f) if now >= f => 1.0 - now.duration_since(f).as_secs_f32() / FADE.as_secs_f32(),
            _ => 1.0,
        };
        if alpha <= 0.0 {
            return false;
        }
        let t = now.duration_since(self.started).as_secs_f32();
        // Not ready: creeps towards most of the beam; ready (or About): the whole beam.
        let filled = if ready || self.about { HOLES } else { ((1.0 - (-t / 1.5).exp()) * 0.85 * HOLES as f32) as usize };
        let status = if self.about { "Click anywhere to close" } else { status };
        let logo = logo(ctx);
        let screen = ctx.content_rect();
        egui::Area::new(Id::unique("splash")).order(egui::Order::Foreground).fixed_pos(screen.min).show(ctx, |ui| {
            let resp = ui.allocate_rect(screen, Sense::click());
            let escape = (self.about || self.notice) && ui.input(|i| i.key_pressed(egui::Key::Escape));
            // The notice closes by its button (or Esc), not by a stray click.
            if (resp.clicked() && !self.notice) || escape {
                self.notice_closed |= self.notice;
                self.fade_from = Some(self.fade_from.map_or(now, |f| f.min(now)));
            }
            let fade = |c: Color32| c.gamma_multiply(alpha);
            let p = ui.painter();
            let (area, k, gear_k) = match self.style {
                SplashStyle::Card => {
                    // The app stays visible, dimmed, round a card in the middle.
                    p.rect_filled(screen, 0.0, fade(Color32::from_black_alpha(150)));
                    let w = (DESIGN.x * 0.75).min(screen.width() - 48.0).min((screen.height() - 48.0) * DESIGN.x / DESIGN.y).max(240.0);
                    let card = Rect::from_center_size(screen.center(), vec2(w, w * DESIGN.y / DESIGN.x));
                    p.rect_filled(card.translate(vec2(0.0, 16.0)).expand(8.0), 22.0, fade(Color32::from_black_alpha(90)));
                    p.rect_filled(card, 14.0, fade(GROUND));
                    let k = w / DESIGN.x;
                    (card, k, k)
                }
                _ => (screen, 1.0, (screen.height() / DESIGN.y).clamp(0.8, 1.6)),
            };
            let p = p.with_clip_rect(area);
            if self.style != SplashStyle::Card {
                p.rect_filled(area, 0.0, fade(GROUND));
            }
            let notice = self.notice.then_some(NOTICE);
            let close = draw(&p, area, k, gear_k, t, filled, status, notice, self.about, logo.id(), &fade);
            if let Some(r) = close
                && self.fade_from.is_none()
                && ui.put(r, egui::Button::new(egui::RichText::new("Close").size((14.0 * k).max(12.0))).fill(P.accent_bg)).clicked()
            {
                self.notice_closed = true;
                self.fade_from = Some(now);
            }
            if self.style == SplashStyle::Card {
                p.rect_stroke(area, 14.0, Stroke::new(1.0, fade(BEAM_EDGE)), egui::StrokeKind::Inside);
            }
        });
        ctx.request_repaint();
        true
    }
}

/// The splash's contents in `area`: `k` scales the layout, `gear_k` the gear behind. With a
/// `notice`, that text and a button stand where the loader would, and returns where the button
/// goes; with `credits`, the credits do.
#[allow(clippy::too_many_arguments)]
fn draw(
    p: &egui::Painter,
    area: Rect,
    k: f32,
    gear_k: f32,
    t: f32,
    filled: usize,
    status: &str,
    notice: Option<&str>,
    credits: bool,
    logo: egui::TextureId,
    fade: &dyn Fn(Color32) -> Color32,
) -> Option<Rect> {
    let step = 24.0 * k;
    let mut y = area.top() + step / 2.0;
    while y < area.bottom() {
        let mut x = area.left() + step / 2.0;
        while x < area.right() {
            p.circle_filled(pos2(x, y), 1.6 * k.max(0.75), fade(DOT));
            x += step;
        }
        y += step;
    }
    // The logo's gear and crank, faint, low in the right corner.
    let faint = fade(lerp(GROUND, P.accent, 0.08));
    logo_gear(p, area.right_bottom() - vec2(100.0, 60.0) * gear_k, gear_k, t * TAU / 60.0, faint, fade(GROUND));

    // Logo and wordmark, centred on one row.
    let c = area.center();
    let top = c.y - 158.0 * k;
    let kine = p.layout_no_wrap("Kinebrick".into(), FontId::new(64.0 * k, theme::strong()), fade(P.text));
    let studio = p.layout_no_wrap("Studio".into(), FontId::proportional(64.0 * k), fade(P.accent));
    let logo_size = 132.0 * k;
    let row_w = logo_size + 28.0 * k + kine.size().x.max(studio.size().x);
    let left = c.x - row_w / 2.0;
    let logo_rect = Rect::from_min_size(pos2(left, top), Vec2::splat(logo_size));
    p.rect_filled(logo_rect.translate(vec2(0.0, 18.0 * k)).expand(6.0 * k), 36.0 * k, fade(Color32::from_black_alpha(70)));
    p.image(logo, logo_rect, Rect::from_min_max(Pos2::ZERO, pos2(1.0, 1.0)), fade(Color32::WHITE));
    let text_x = left + logo_size + 28.0 * k;
    let line_h = kine.size().y * 0.88;
    let text_top = top + logo_size / 2.0 - line_h;
    let studio_w = studio.size().x;
    p.galley(pos2(text_x, text_top), kine, fade(P.text));
    p.galley(pos2(text_x, text_top + line_h), studio, fade(P.accent));
    // The BETA badge, after "Studio".
    let badge = p.layout_no_wrap("BETA".into(), FontId::new((15.0 * k).max(10.0), theme::strong()), fade(GROUND));
    let pad = vec2(8.0, 3.0) * k.max(0.7);
    let at = pos2(text_x + studio_w + 14.0 * k, text_top + line_h + line_h * 0.42 - badge.size().y / 2.0 - pad.y);
    let b = Rect::from_min_size(at, badge.size() + pad * 2.0);
    p.rect_filled(b, b.height() / 2.0, fade(P.accent));
    p.galley(b.min + pad, badge, fade(GROUND));

    let mut y = top + logo_size + 36.0 * k;
    p.text(
        pos2(c.x, y),
        Align2::CENTER_TOP,
        "Build it. Power it. Watch it move.",
        FontId::proportional((15.0 * k).max(11.0)),
        fade(TAGLINE),
    );
    y += 66.0 * k;

    if let Some(text) = notice {
        let w = 560.0 * k;
        let body = p.layout(text.into(), FontId::proportional((15.0 * k).max(12.0)), fade(P.text), w);
        p.galley(pos2(c.x - body.size().x / 2.0, y - 20.0 * k), body.clone(), fade(P.text));
        let by = y - 20.0 * k + body.size().y + 18.0 * k;
        return Some(Rect::from_center_size(pos2(c.x, by + 16.0 * k.max(0.8)), vec2(120.0, 32.0) * k.max(0.8)));
    }

    if credits {
        y -= 26.0 * k;
        let (title, detail) = (FontId::proportional((14.0 * k).max(11.0)), FontId::proportional((12.0 * k).max(10.0)));
        for (name, about) in CREDITS {
            for (text, font, colour, gap) in [(name, &title, P.text, 2.0), (about, &detail, P.text_weak, 12.0)] {
                let line = p.layout(text.into(), font.clone(), fade(colour), area.width() - 56.0 * k);
                p.galley(pos2(c.x - line.size().x / 2.0, y), line.clone(), fade(colour));
                y += line.size().y + gap * k;
            }
        }
        y += 4.0 * k;
    } else {
        // The beam: one hole fills per step, the next one pulses.
        let (hole, gap, pad) = (14.0 * k, 8.0 * k, vec2(9.0, 7.0) * k);
        let beam = Rect::from_center_size(
            pos2(c.x, y + hole / 2.0 + pad.y),
            vec2(HOLES as f32 * hole + (HOLES - 1) as f32 * gap, hole) + pad * 2.0,
        );
        p.rect_filled(beam, beam.height() / 2.0, fade(BEAM_FILL));
        p.rect_stroke(beam, beam.height() / 2.0, Stroke::new(2.0 * k, fade(BEAM_EDGE)), egui::StrokeKind::Inside);
        let pulse = 0.35 + 0.65 * (0.5 + 0.5 * (t * TAU / 1.1).sin());
        let ring = Stroke::new(3.0 * k, Color32::TRANSPARENT);
        for i in 0..HOLES {
            let hc = pos2(beam.left() + pad.x + hole / 2.0 + i as f32 * (hole + gap), beam.center().y);
            if i < filled {
                p.circle_filled(hc, hole / 2.0, fade(P.accent));
            } else if i == filled {
                p.circle_stroke(hc, hole / 2.0 - ring.width / 2.0, Stroke::new(ring.width, fade(P.accent.gamma_multiply(pulse))));
            } else {
                p.circle_stroke(hc, hole / 2.0 - ring.width / 2.0, Stroke::new(ring.width, fade(HOLE_EMPTY)));
            }
        }
        y = beam.bottom() + 14.0 * k;
    }

    // A small turning gear beside the status line.
    let status = p.layout_no_wrap(status.into(), FontId::monospace((12.0 * k).max(10.0)), fade(P.text_weak));
    let g = 8.0 * k.max(0.8);
    let w = 2.0 * g + 10.0 + status.size().x;
    let gc = pos2(c.x - w / 2.0 + g, y + g);
    gear(p, gc, 10, (g * 0.62, g * 0.94, g * 0.38), t * TAU / 2.4, fade(P.accent));
    p.circle_filled(gc, g * 0.38, fade(GROUND));
    p.galley(pos2(gc.x + g + 10.0, gc.y - status.size().y / 2.0), status, fade(P.text_weak));

    // Footer: the version, and the trademark note.
    let small = (11.0 * k).max(10.0);
    let foot = area.bottom() - 20.0 * k.max(0.8);
    let inset = 28.0 * k.max(0.8);
    let version = format!("v{}", env!("CARGO_PKG_VERSION"));
    p.text(pos2(area.left() + inset, foot), Align2::LEFT_BOTTOM, version, FontId::monospace(small), fade(P.text_weak));
    p.text(
        pos2(area.right() - inset, foot),
        Align2::RIGHT_BOTTOM,
        "LEGO® is a trademark of the LEGO Group, which does not sponsor or endorse this software.",
        FontId::proportional(small),
        fade(P.text_weak),
    );
    None
}

/// The logo as a texture, made once and kept in the context.
fn logo(ctx: &egui::Context) -> TextureHandle {
    let id = Id::unique("kinebrick logo");
    if let Some(t) = ctx.data(|d| d.get_temp::<TextureHandle>(id)) {
        return t;
    }
    let img = crate::logo_rgba().map_or_else(
        || ColorImage::filled([1, 1], P.accent),
        |(rgba, w, h)| ColorImage::from_rgba_unmultiplied([w as usize, h as usize], &rgba),
    );
    let tex = ctx.load_texture("kinebrick logo", img, TextureOptions::LINEAR);
    ctx.data_mut(|d| d.insert_temp(id, tex.clone()));
    tex
}

fn lerp(a: Color32, b: Color32, t: f32) -> Color32 {
    let m = |x: u8, y: u8| (f32::from(x) + (f32::from(y) - f32::from(x)) * t).round() as u8;
    Color32::from_rgb(m(a.r(), b.r()), m(a.g(), b.g()), m(a.b(), b.b()))
}

fn at(c: Pos2, r: f32, a: f32) -> Pos2 {
    c + vec2(a.cos(), a.sin()) * r
}

/// A gear: `n` tapered teeth on a ring. `radii`: (root, tip, inside of the ring).
fn gear(p: &egui::Painter, c: Pos2, n: usize, radii: (f32, f32, f32), angle: f32, col: Color32) {
    let (root, tip, inner) = radii;
    let pitch = TAU / n as f32;
    let (base, top) = (pitch * 0.28, pitch * 0.16);
    for i in 0..n {
        let a = angle + i as f32 * pitch;
        // Starts a little inside the ring so no seam shows between tooth and ring.
        let r0 = root - (root - inner) * 0.25;
        let pts = vec![at(c, r0, a - base), at(c, tip, a - top), at(c, tip, a + top), at(c, r0, a + base)];
        p.add(Shape::convex_polygon(pts, col, Stroke::NONE));
    }
    p.circle_stroke(c, (root + inner) / 2.0, Stroke::new(root - inner, col));
}

/// The logo's mark: the gear with the crank across it (axle hole at the hub, two pin holes).
/// `k`: scale (1 = a 540 px gear); `ground`: the colour inside the crank.
fn logo_gear(p: &egui::Painter, c: Pos2, k: f32, angle: f32, col: Color32, ground: Color32) {
    gear(p, c, 20, (228.0 * k, 270.0 * k, 168.0 * k), angle, col);
    let dir = angle - FRAC_PI_4;
    let d = vec2(dir.cos(), dir.sin());
    // The crank: a stadium from the hub to its far hole.
    let (half, far) = (90.0 * k, 220.0 * k);
    let mut pts = Vec::with_capacity(34);
    for j in 0..=16 {
        pts.push(at(c + d * far, half, dir - FRAC_PI_2 + PI * j as f32 / 16.0));
    }
    for j in 0..=16 {
        pts.push(at(c, half, dir + FRAC_PI_2 + PI * j as f32 / 16.0));
    }
    p.add(Shape::convex_polygon(pts, ground, Stroke::new(22.0 * k, col)));
    p.circle_filled(c, 50.0 * k, col);
    for a in [dir + FRAC_PI_4, dir - FRAC_PI_4] {
        let v = vec2(a.cos(), a.sin()) * 32.0 * k;
        p.line_segment([c - v, c + v], Stroke::new(20.0 * k, ground));
    }
    p.circle_stroke(c + d * 120.0 * k, 36.0 * k, Stroke::new(16.0 * k, col));
    p.circle_stroke(c + d * far, 40.0 * k, Stroke::new(18.0 * k, col));
}
