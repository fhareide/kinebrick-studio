//! The Connections overlay's pictures: each link drawn on the model as what it does. A turn is a
//! ring round its real axis, spinning; a slide a rail along its line with arrows gliding to and
//! fro; gears toothed rings at their real size, turning against each other (a chain's the same
//! way); a cam a lobe pushing; a ratio its numbers; a link taken away a broken red link. Each has
//! a label that says what it means ([`chip`]), and [`legend`] lists them all.
//!
//! Everything is drawn in 3D: rings and rails are points on the model projected to the screen,
//! so they lie in the plane they turn in and foreshorten as the view turns.

use crate::links::Badge;
use crate::theme;
use egui::{Color32, Painter, Pos2, Shape, Stroke, Vec2, pos2, vec2};
use glam::DVec3;
use kb_connect::Line3;
use std::f64::consts::TAU;

/// A gear (or sprocket) of a mesh: where it is, its axis, its pitch radius (LDU), and which way it
/// turns (+1 or −1) against the other.
#[derive(Debug, Clone, Copy)]
pub struct Wheel {
    pub centre: DVec3,
    pub axis: DVec3,
    pub radius: f64,
    pub teeth: u32,
    pub spin: f64,
}

/// One link to draw.
#[derive(Debug, Clone)]
pub struct Glyph {
    pub badge: Badge,
    /// Where the parts meet (model space).
    pub at: DVec3,
    /// The line it turns or slides about.
    pub axis: Option<Line3>,
    /// The gears of a mesh or the wheels of a chain.
    pub wheels: Vec<Wheel>,
    /// A ratio's text ("1 : 3").
    pub ratio: Option<String>,
    pub edited: bool,
}

/// How a glyph is drawn: its size on screen, whether it is lit (pointed at), selected, and moving.
#[derive(Debug, Clone, Copy)]
pub struct Style {
    /// About how wide (points) its ring or rail is on screen.
    pub size: f32,
    pub hot: bool,
    pub selected: bool,
    /// Seconds, for the motion; `None`: still (a crowded view).
    pub t: Option<f64>,
}

/// What a kind means, in a few words, for its label and the legend.
pub fn meaning(b: Badge) -> &'static str {
    match b {
        Badge::Turn => "Turns about this line",
        Badge::Slide => "Slides along this line",
        Badge::TurnSlide => "Turns and slides on one line",
        Badge::Gear => "One gear turns the other",
        Badge::Chain => "Both wheels turn the same way",
        Badge::Ratio => "Turn together at a set ratio",
        Badge::Cam => "One pushes the other as it turns",
        Badge::Removed => "Free of each other",
        Badge::Rigid => "Locked: they move as one",
    }
}

/// A soft glow under a line: wide faint strokes, then the line.
fn glow_line(painter: &Painter, pts: Vec<Pos2>, colour: Color32, width: f32) {
    if pts.len() < 2 {
        return;
    }
    painter.add(Shape::line(pts.clone(), Stroke::new(width * 4.0, colour.gamma_multiply(0.10))));
    painter.add(Shape::line(pts.clone(), Stroke::new(width * 2.2, colour.gamma_multiply(0.22))));
    painter.add(Shape::line(pts, Stroke::new(width, colour)));
}

/// A filled arrowhead at `tip`, pointing along `dir`.
fn head(painter: &Painter, tip: Pos2, dir: Vec2, size: f32, colour: Color32) {
    let d = dir.normalized();
    if !d.is_finite() {
        return;
    }
    let n = d.rot90();
    let pts = vec![tip, tip - d * size + n * size * 0.55, tip - d * size * 0.7, tip - d * size - n * size * 0.55];
    painter.add(Shape::convex_polygon(pts, colour, Stroke::new(1.0, theme::P.overlay_bg)));
}

/// Two unit vectors square to `axis` and to each other.
fn frame(axis: DVec3) -> (DVec3, DVec3) {
    let a = axis.normalize_or_zero();
    let u = a.any_orthonormal_vector();
    (u, a.cross(u))
}

/// Points (screen) of the circle of radius `r` about `axis` through `centre`, from angle `from`
/// over `span` radians.
fn ring(to_screen: &dyn Fn(DVec3) -> Option<Pos2>, centre: DVec3, axis: DVec3, r: f64, from: f64, span: f64, n: usize) -> Vec<Pos2> {
    let (u, v) = frame(axis);
    (0..=n)
        .filter_map(|i| {
            let a = from + span * i as f64 / n as f64;
            to_screen(centre + (u * a.cos() + v * a.sin()) * r)
        })
        .collect()
}

/// Model units per screen point at `at`: the largest a unit step along X, Y or Z shows.
fn units_per_point(to_screen: &dyn Fn(DVec3) -> Option<Pos2>, at: DVec3) -> Option<f64> {
    let o = to_screen(at)?;
    let px = [DVec3::X, DVec3::Y, DVec3::Z]
        .iter()
        .filter_map(|d| to_screen(at + *d * 10.0).map(|p| (p - o).length() as f64 / 10.0))
        .fold(0.0, f64::max);
    (px > 1e-6).then_some(1.0 / px)
}

/// Draws `g` on the model.
pub fn draw(painter: &Painter, to_screen: &dyn Fn(DVec3) -> Option<Pos2>, g: &Glyph, st: &Style) {
    let Some(centre) = to_screen(g.at) else { return };
    let colour = crate::links::kind_colour(g.badge);
    let bright = if st.hot || st.selected { colour.gamma_multiply(1.25) } else { colour };
    let width = if st.hot || st.selected { 2.6 } else { 2.0 };
    let upp = units_per_point(to_screen, g.at).unwrap_or(1.0);
    let r = st.size as f64 * 0.5 * upp;
    let t = st.t.unwrap_or(0.0);
    let moving = st.t.is_some();

    match g.badge {
        Badge::Turn | Badge::TurnSlide => {
            let Some(axis) = g.axis else { return hub(painter, centre, g, bright, st) };
            let dir = axis.dir.normalize_or_zero();
            // The axis, dashed, through the joint.
            if let (Some(a), Some(b)) = (to_screen(g.at - dir * r * 2.2), to_screen(g.at + dir * r * 2.2)) {
                painter.extend(Shape::dashed_line(&[a, b], Stroke::new(1.5, bright.gamma_multiply(0.75)), 6.0, 4.0));
            }
            // The ring, spinning: an arc of 300° whose start runs round.
            let from = if moving { t * 1.6 } else { 0.3 };
            let arc = ring(to_screen, g.at, dir, r, from, TAU * 0.83, 48);
            if let [.., before, end] = arc[..] {
                glow_line(painter, arc.clone(), bright, width);
                head(painter, end, end - before, 9.0, bright);
            }
            // A bead running ahead, for the eye to follow.
            if moving && let Some(&bead) = ring(to_screen, g.at, dir, r, from + TAU * 0.92, 0.0, 1).first() {
                painter.circle_filled(bead, 3.0, bright);
            }
            if g.badge == Badge::TurnSlide {
                rail(painter, to_screen, g.at, dir, r * 1.5, bright, width * 0.8, t, moving);
            }
            hub(painter, centre, g, bright, st);
        }
        Badge::Slide => {
            let Some(axis) = g.axis else { return hub(painter, centre, g, bright, st) };
            rail(painter, to_screen, g.at, axis.dir.normalize_or_zero(), r * 2.8, bright, width + 0.5, t, moving);
            hub(painter, centre, g, bright, st);
        }
        Badge::Gear | Badge::Chain if g.wheels.len() == 2 => {
            for w in &g.wheels {
                gear_ring(painter, to_screen, w, bright, width, t, moving, g.badge == Badge::Chain);
            }
            if g.badge == Badge::Chain
                && let (Some(a), Some(b)) = (to_screen(g.wheels[0].centre), to_screen(g.wheels[1].centre))
            {
                painter.extend(Shape::dashed_line(&[a, b], Stroke::new(1.5, bright.gamma_multiply(0.7)), 5.0, 4.0));
            }
            hub(painter, centre, g, bright, st);
        }
        Badge::Removed => {
            // A broken link: two halves apart, a red slash between.
            let s = st.size * 0.32;
            let stroke = Stroke::new(width + 0.5, bright);
            let half = |c: Pos2, flip: f32| {
                let pts: Vec<Pos2> = (0..=12)
                    .map(|i| std::f32::consts::PI * (0.5 + i as f32 / 12.0))
                    .map(|a| c + vec2(flip * a.cos() * s, a.sin() * s * 0.6))
                    .collect();
                painter.add(Shape::line(pts, stroke));
            };
            half(centre - vec2(s * 0.6, 0.0), 1.0);
            half(centre + vec2(s * 0.6, 0.0), -1.0);
            painter.line_segment([centre + vec2(-s * 0.35, s * 0.9), centre + vec2(s * 0.35, -s * 0.9)], Stroke::new(2.0, bright));
            if st.selected {
                painter.circle_stroke(centre, s * 1.8, Stroke::new(2.0, Color32::WHITE));
            }
        }
        _ => hub(painter, centre, g, bright, st),
    }
}

/// The disc at the joint: the kind's picture in its colour, a white ring when selected, an orange
/// dot when set by hand.
fn hub(painter: &Painter, at: Pos2, g: &Glyph, colour: Color32, st: &Style) {
    let r = if st.hot { 12.0 } else { 10.0 };
    painter.circle_filled(at, r + 4.0, colour.gamma_multiply(0.18));
    painter.circle(at, r, theme::P.overlay_bg, Stroke::new(2.0, colour));
    match (g.badge, &g.ratio) {
        (Badge::Ratio, Some(text)) => {
            painter.text(at, egui::Align2::CENTER_CENTER, text, egui::FontId::proportional(9.0), colour);
        }
        _ => crate::links::paint_badge(painter, at, g.badge, colour, 0),
    }
    if st.selected {
        painter.circle_stroke(at, r + 6.0, Stroke::new(2.0, Color32::WHITE));
    }
    if g.edited {
        painter.circle(at + vec2(r * 0.75, -r * 0.75), 3.5, theme::P.warn, Stroke::new(1.0, theme::P.overlay_bg));
    }
}

/// A rail along `dir` through `at`, `len` long each way: a line with ticks across, and arrows that
/// glide out and back.
#[allow(clippy::too_many_arguments)]
fn rail(
    painter: &Painter,
    to_screen: &dyn Fn(DVec3) -> Option<Pos2>,
    at: DVec3,
    dir: DVec3,
    len: f64,
    colour: Color32,
    width: f32,
    t: f64,
    moving: bool,
) {
    let (Some(a), Some(b)) = (to_screen(at - dir * len), to_screen(at + dir * len)) else { return };
    glow_line(painter, vec![a, b], colour, width);
    let (u, _) = frame(dir);
    for k in -3..=3 {
        let p = at + dir * (len * k as f64 / 3.5);
        if let (Some(x), Some(y)) = (to_screen(p - u * len * 0.08), to_screen(p + u * len * 0.08)) {
            painter.line_segment([x, y], Stroke::new(1.2, colour.gamma_multiply(0.6)));
        }
    }
    // The arrows ride out from the middle and come back.
    let s = if moving { 0.55 + 0.25 * (t * 2.2).sin() } else { 0.7 };
    for sign in [-1.0, 1.0] {
        let (Some(tip), Some(back)) = (to_screen(at + dir * len * (s + 0.3) * sign), to_screen(at + dir * len * s * sign)) else {
            continue;
        };
        head(painter, tip, tip - back, 10.0, colour);
    }
    head(painter, b, b - a, 8.0, colour.gamma_multiply(0.8));
    head(painter, a, a - b, 8.0, colour.gamma_multiply(0.8));
}

/// A gear at its pitch circle: a ring with teeth that turn its way, and an arrow saying which.
#[allow(clippy::too_many_arguments)]
fn gear_ring(
    painter: &Painter,
    to_screen: &dyn Fn(DVec3) -> Option<Pos2>,
    w: &Wheel,
    colour: Color32,
    width: f32,
    t: f64,
    moving: bool,
    chain: bool,
) {
    let r = w.radius.max(4.0);
    let full = ring(to_screen, w.centre, w.axis, r, 0.0, TAU, 64);
    painter.add(Shape::line(full.clone(), Stroke::new(width * 3.0, colour.gamma_multiply(0.10))));
    painter.add(Shape::line(full, Stroke::new(1.2, colour.gamma_multiply(0.7))));
    // Teeth (at most 24 drawn), turning at a speed that keeps the pitch line rolling between the
    // two: the same tooth speed for both.
    let n = w.teeth.clamp(6, 24) as usize;
    let turn = if moving { w.spin * t * 18.0 / r } else { 0.0 };
    let (u, v) = frame(w.axis);
    for k in 0..n {
        let a = turn + TAU * k as f64 / n as f64;
        let d = u * a.cos() + v * a.sin();
        let (inner, outer) = if chain { (r * 1.02, r * 1.14) } else { (r * 0.86, r * 1.06) };
        if let (Some(x), Some(y)) = (to_screen(w.centre + d * inner), to_screen(w.centre + d * outer)) {
            painter.line_segment([x, y], Stroke::new(width, colour));
        }
    }
    // Which way it turns: an arc arrow inside, a quarter round.
    let from = turn + 0.4;
    let span = 1.6 * w.spin;
    let arc = ring(to_screen, w.centre, w.axis, r * 0.62, from, span, 16);
    if let [.., before, end] = arc[..] {
        glow_line(painter, arc.clone(), colour, width);
        head(painter, end, end - before, 8.0, colour);
    }
}

/// The label beside a glyph: the kind's picture, its name, and what it means under it.
pub fn chip(painter: &Painter, at: Pos2, badge: Badge, title: &str, detail: &str) -> egui::Rect {
    let colour = crate::links::kind_colour(badge);
    let name = painter.layout_no_wrap(title.to_string(), egui::FontId::proportional(13.0), theme::P.text);
    let what = painter.layout(detail.to_string(), egui::FontId::proportional(11.5), theme::P.text_weak, 240.0);
    let w = name.size().x.max(what.size().x) + 34.0;
    let h = name.size().y + what.size().y + 12.0;
    let rect = egui::Rect::from_min_size(at, vec2(w, h));
    painter.rect_filled(rect.translate(vec2(0.0, 2.0)).expand(1.0), 7.0, Color32::from_black_alpha(90));
    painter.rect(rect, 7.0, theme::P.overlay_bg, Stroke::new(1.0, colour.gamma_multiply(0.7)), egui::StrokeKind::Inside);
    painter.rect_filled(egui::Rect::from_min_size(rect.min, vec2(4.0, h)), egui::CornerRadius { nw: 7, sw: 7, ne: 0, se: 0 }, colour);
    crate::links::paint_badge(painter, rect.min + vec2(19.0, 6.0 + name.size().y * 0.5), badge, colour, 0);
    painter.galley(rect.min + vec2(30.0, 5.0), name.clone(), theme::P.text);
    painter.galley(rect.min + vec2(30.0, 7.0 + name.size().y), what, theme::P.text_weak);
    rect
}

/// The kinds in the view, each with its picture, colour and meaning: a key in the view's corner,
/// its bottom left at `bottom_left`, or just above `avoid` (the view's hint) when it would cover it.
/// `compact` (a small view): the names alone, without what each means.
pub fn legend(painter: &Painter, bottom_left: Pos2, kinds: &[Badge], avoid: egui::Rect, compact: bool) {
    if kinds.is_empty() {
        return;
    }
    let rows: Vec<_> = kinds
        .iter()
        .map(|&b| {
            let colour = crate::links::kind_colour(b);
            let name = painter.layout_no_wrap(crate::links::badge_label(b).to_string(), egui::FontId::proportional(12.0), colour);
            let what = painter.layout_no_wrap(meaning(b).to_string(), egui::FontId::proportional(10.5), theme::P.text_weak);
            (b, colour, name, what)
        })
        .collect();
    let row = if compact { 24.0 } else { 32.0 };
    let w = rows.iter().map(|(.., n, m)| if compact { n.size().x } else { n.size().x.max(m.size().x) }).fold(0.0, f32::max) + 46.0;
    let h = row * rows.len() as f32 + 30.0;
    let mut rect = egui::Rect::from_min_size(bottom_left - vec2(0.0, h), vec2(w, h));
    if rect.intersects(avoid) {
        rect = rect.translate(vec2(0.0, avoid.min.y - 8.0 - rect.max.y));
    }
    painter.rect(rect, 6.0, theme::P.overlay_bg, Stroke::new(1.0, theme::P.border), egui::StrokeKind::Inside);
    painter.text(
        rect.min + vec2(12.0, 9.0),
        egui::Align2::LEFT_TOP,
        "WHAT THE MARKS MEAN",
        egui::FontId::proportional(10.0),
        theme::P.text_weak,
    );
    for (i, (b, colour, name, what)) in rows.into_iter().enumerate() {
        let top = rect.min.y + 28.0 + row * i as f32;
        let mid = if compact { top + 8.0 } else { top + 13.0 };
        painter.circle(pos2(rect.min.x + 20.0, mid), 10.0, theme::P.overlay_bg, Stroke::new(1.5, colour));
        crate::links::paint_badge(painter, pos2(rect.min.x + 20.0, mid), b, colour, 0);
        let nh = name.size().y;
        let name_top = if compact { mid - nh * 0.5 } else { top };
        painter.galley(pos2(rect.min.x + 38.0, name_top), name, colour);
        if !compact {
            painter.galley(pos2(rect.min.x + 38.0, top + nh), what, theme::P.text_weak);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn every_kind_says_what_it_means() {
        for b in
            [Badge::Turn, Badge::Slide, Badge::TurnSlide, Badge::Gear, Badge::Chain, Badge::Ratio, Badge::Cam, Badge::Removed, Badge::Rigid]
        {
            assert!(!meaning(b).is_empty() && !meaning(b).ends_with('.'), "{b:?}");
        }
    }

    #[test]
    fn a_ring_lies_round_its_axis() {
        let to_screen = |v: DVec3| Some(pos2(v.x as f32, v.y as f32));
        // About Z, seen down Z: a full circle of radius 10 on screen.
        let pts = ring(&to_screen, DVec3::ZERO, DVec3::Z, 10.0, 0.0, TAU, 32);
        assert!(pts.iter().all(|p| (p.to_vec2().length() - 10.0).abs() < 1e-3));
        // About X, seen down Z: edge on, a line along Y.
        let edge = ring(&to_screen, DVec3::ZERO, DVec3::X, 10.0, 0.0, TAU, 32);
        assert!(edge.iter().all(|p| p.x.abs() < 1e-3));
    }
}
