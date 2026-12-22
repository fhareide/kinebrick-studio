//! The chain and tread helper (plan `build-helpers.md` B1): links wrapped round two or more
//! wheels, written as a `FLEX` helper whose anchors are the wheels.
//!
//! ```text
//! 0 !KINEBRICK FLEX BEGIN id=f1
//! 0 !KINEBRICK FLEX family=technic_chain part=3711 colour=0 pitch=16 rear=0,0,0 front=0,0,16 axis=1,0,0
//! 0 !KINEBRICK FLEX wheel=p3 n=8 at=0,0,0 axis=0,0,1 side=in
//! 0 !KINEBRICK FLEX wheel=p4 n=12 at=0,0,0 axis=0,0,1 side=out
//! 0 !KINEBRICK FLEX link=5 part=3873 rear=0,0,0 front=0,0,16 axis=1,0,0
//! …generated links…
//! 0 !KINEBRICK FLEX END
//! ```
//!
//! The intent carries what generating needs (the link's pins, each wheel's engagement circle in
//! its part's frame), so the links regenerate from the wheels' poses alone.
//!
//! - **Path:** the wheels in order round their centroid, anticlockwise about the chain's normal:
//!   [`kb_connect::ChainPath`], the same path the simulation runs the links on.
//! - **Sides:** by default the wheels on the convex hull of the centres are wrapped from inside;
//!   a wheel inside the hull that reaches the chain is a tensioner, wrapped from outside; other
//!   wheels inside are left out ([`default_sides`]).
//! - **Links:** enough to go round, spread evenly (`L / n`, as `kb_mech::chain` runs them):
//!   tight by at most 1/16 of a link (the hinges' play), else a link more and loose by up to a
//!   link ([`Fit::slack`]). A count of its own (`links=N`, `[`/`]` while placing) may be more
//!   (the slack hangs in a sag on the lowest run, [`ChainPath::hang`]) or fewer, stretched up to
//!   [`MAX_STRETCH`].
//! - **Swapped links:** a `link=K part=…` line makes link `K` (from the chain's first link) a
//!   part of its own from the family, placed by its own pins ([`LinkSwap`]); changing the
//!   chain's part changes only the plain links.

use crate::helpers::{Generated, Helper};
use glam::{DAffine3, DMat3, DVec3};
use kb_connect::{ChainPath, PathWheel};
use kb_ldraw::{ColorCode, Line, PartName, format_line};
use kb_math::det::Det;
use kb_partdata::flex::pin_circle_radius;
use smol_str::SmolStr;

/// The wrapper word.
pub const WORD: &str = "FLEX";
/// Wheel axes may differ by this much (radians, about 2°).
const PARALLEL: f64 = 0.035;
/// Wheel centres may sit this far off the chain's plane (LDU).
pub const OFF_PLANE: f64 = 4.0;
/// A chain may be this much tight (in links) and still go on: the play in its hinges.
const TIGHT_PLAY: f64 = 1.0 / 16.0;
/// The most a chain stretches under tension: 100 small tread links measured 64.7 cm slack and
/// 65.9 cm at the most tension (Lego48, 2026), 1.85 %.
pub const MAX_STRETCH: f64 = 0.0185;

/// Which side of a wheel the chain runs on.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Side {
    /// Round it, the wheel inside the loop (a sprocket).
    In,
    /// Against it from inside the loop (a tensioner or reverse bend).
    Out,
}

#[derive(Debug, Clone, PartialEq)]
pub struct ChainWheel {
    /// The wheel part's `!KINEBRICK ID`.
    pub id: SmolStr,
    /// Links per revolution.
    pub n: u32,
    /// Engagement circle centre and axis in the part's frame.
    pub at: DVec3,
    pub axis: DVec3,
    pub side: Side,
    /// A gear's teeth, so the pins can sit between them; `None` for other wheels.
    pub teeth: Option<Teeth>,
}

/// A gear's teeth in its part's frame: how many, and the angle of one tooth tip about the axis
/// from `ref_dir`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Teeth {
    pub count: u32,
    pub tip_deg: f64,
    pub ref_dir: DVec3,
}

#[derive(Debug, Clone, PartialEq)]
pub struct Chain {
    pub family: SmolStr,
    /// The link part, without `.dat`.
    pub part: SmolStr,
    pub colour: u32,
    pub pitch: f64,
    /// The link's pins and pin axis in its own frame.
    pub rear: DVec3,
    pub front: DVec3,
    pub link_axis: DVec3,
    pub wheels: Vec<ChainWheel>,
    /// The link count chosen (`None`: as many as fit, [`Chain::layout`]).
    pub links: Option<u32>,
    /// Links of another part of the family or another colour, by index (sorted; each changes
    /// something).
    pub swaps: Vec<LinkSwap>,
}

/// One link of a chain unlike the others: link `index`, counted from the chain's first link as
/// generated, of another part of its family (one with a pin or a fitting, say) and/or another
/// colour. Swaps past the chain's link count are kept but not generated.
#[derive(Debug, Clone, PartialEq)]
pub struct LinkSwap {
    pub index: u32,
    /// Its own part (`None`: the chain's).
    pub part: Option<LinkPin>,
    /// Its own LDraw colour (`None`: the chain's).
    pub colour: Option<u32>,
}

/// A link part and its pins and pin axis in its own frame: its own pins place it, so any link
/// of the family fits.
#[derive(Debug, Clone, PartialEq)]
pub struct LinkPin {
    /// The link part, without `.dat`.
    pub part: SmolStr,
    pub rear: DVec3,
    pub front: DVec3,
    pub axis: DVec3,
}

/// How the chain fits its wheels.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Fit {
    pub links: u32,
    /// Path length round the wheels (LDU).
    pub length: f64,
    /// `links × pitch − length`: over 0 the chain is loose (and sags), under 0 tight.
    pub slack: f64,
    /// How far the slack hangs below the tight run (LDU; 0 for a tight chain).
    pub sag: f64,
}

impl Fit {
    /// How much the links stretch to go round (a share: 0.01 is 1 %; 0 when loose).
    pub fn stretch(&self, pitch: f64) -> f64 {
        (-self.slack / (f64::from(self.links) * pitch)).max(0.0)
    }
}

/// A chain laid out round its wheels in model space.
#[derive(Debug, Clone)]
pub struct Layout {
    pub path: ChainPath,
    pub fit: Fit,
    /// World centre of each wheel, in path order, with its index in [`Chain::wheels`].
    pub order: Vec<usize>,
    /// Where the first link's rear pin sits along the path: chosen so the pins fall between the
    /// teeth of the first gear ([`Chain::turns`] gives the other gears' turns to match).
    pub s0: f64,
}

fn v3(v: DVec3) -> String {
    format!("{},{},{}", round(v.x), round(v.y), round(v.z))
}

/// Six decimals at most, no trailing zeros.
fn round(x: f64) -> f64 {
    let r = (x * 1e6).round() / 1e6;
    if r == 0.0 { 0.0 } else { r }
}

fn parse_v3(s: &str) -> Option<DVec3> {
    let mut it = s.split(',').map(|t| t.trim().parse::<f64>().ok());
    let v = DVec3::new(it.next()??, it.next()??, it.next()??);
    it.next().is_none().then_some(v)
}

fn get<'a>(line: &'a str, key: &str) -> Option<&'a str> {
    line.split_whitespace().find_map(|w| w.split_once('=').filter(|(k, _)| k.eq_ignore_ascii_case(key)).map(|(_, v)| v))
}

/// The rotation taking the frame (`dir`, `axis` made perpendicular) to the world axes.
fn frame(dir: DVec3, axis: DVec3) -> Option<DMat3> {
    let e1 = dir.normalize_or_zero();
    let e2 = axis.reject_from(e1).normalize_or_zero();
    (e1 != DVec3::ZERO && e2 != DVec3::ZERO).then(|| DMat3::from_cols(e1, e2, e1.cross(e2)))
}

impl Chain {
    /// Reads the intent lines of a `FLEX` helper.
    pub fn parse(intent: &[String]) -> Option<Chain> {
        let head = intent.iter().find(|l| get(l, "family").is_some())?;
        let wheels = intent
            .iter()
            .filter_map(|l| {
                Some(ChainWheel {
                    id: get(l, "wheel")?.into(),
                    n: get(l, "n")?.parse().ok()?,
                    at: parse_v3(get(l, "at")?)?,
                    axis: parse_v3(get(l, "axis")?)?,
                    side: match get(l, "side")? {
                        s if s.eq_ignore_ascii_case("in") => Side::In,
                        s if s.eq_ignore_ascii_case("out") => Side::Out,
                        _ => return None,
                    },
                    teeth: (|| {
                        Some(Teeth {
                            count: get(l, "teeth")?.parse().ok().filter(|t: &u32| *t > 0)?,
                            tip_deg: get(l, "tip")?.parse().ok()?,
                            ref_dir: parse_v3(get(l, "ref")?)?,
                        })
                    })(),
                })
            })
            .collect();
        Some(Chain {
            family: get(head, "family")?.into(),
            part: get(head, "part")?.into(),
            colour: get(head, "colour").and_then(|c| c.parse().ok()).unwrap_or(0),
            pitch: get(head, "pitch")?.parse().ok().filter(|p: &f64| *p > 0.0)?,
            rear: parse_v3(get(head, "rear")?)?,
            front: parse_v3(get(head, "front")?)?,
            link_axis: parse_v3(get(head, "axis")?)?,
            wheels,
            links: get(head, "links").and_then(|n| n.parse().ok()).filter(|n: &u32| *n >= 3),
            swaps: {
                let mut swaps: Vec<LinkSwap> = intent
                    .iter()
                    .filter_map(|l| {
                        let index = get(l, "link")?.parse().ok()?;
                        let part = match get(l, "part") {
                            Some(p) => Some(LinkPin {
                                part: p.into(),
                                rear: parse_v3(get(l, "rear")?)?,
                                front: parse_v3(get(l, "front")?)?,
                                axis: parse_v3(get(l, "axis")?)?,
                            }),
                            None => None,
                        };
                        let colour = get(l, "colour").and_then(|c| c.parse().ok());
                        (part.is_some() || colour.is_some()).then_some(LinkSwap { index, part, colour })
                    })
                    .collect();
                swaps.sort_by_key(|w| w.index);
                swaps.dedup_by_key(|w| w.index);
                swaps
            },
        })
    }

    /// Changes link `index`'s entry with `f` (a new one if it has none); an entry left changing
    /// nothing goes.
    fn edit_swap(&mut self, index: u32, f: impl FnOnce(&mut LinkSwap)) {
        let at = self.swaps.partition_point(|o| o.index < index);
        if self.swaps.get(at).is_none_or(|w| w.index != index) {
            self.swaps.insert(at, LinkSwap { index, part: None, colour: None });
        }
        f(&mut self.swaps[at]);
        let (part, colour) = (self.part.clone(), self.colour);
        let w = &mut self.swaps[at];
        if w.part.as_ref().is_some_and(|p| p.part.eq_ignore_ascii_case(&part)) {
            w.part = None;
        }
        if w.colour == Some(colour) {
            w.colour = None;
        }
        if w.part.is_none() && w.colour.is_none() {
            self.swaps.remove(at);
        }
    }

    /// Link `index` becomes `part`, or goes back to the chain's own part (`None`, or the chain's
    /// part). Its colour stays.
    pub fn swap(&mut self, index: u32, part: Option<LinkPin>) {
        self.edit_swap(index, |w| w.part = part);
    }

    /// Link `index` takes `colour`, or the chain's again (`None`, or the chain's colour). Its
    /// part stays.
    pub fn recolour(&mut self, index: u32, colour: Option<u32>) {
        self.edit_swap(index, |w| w.colour = colour);
    }

    /// Every plain link becomes `part` (with its pins); swapped links stay, but a swap to `part`
    /// itself is plain now.
    pub fn set_part(&mut self, part: &str, rear: DVec3, front: DVec3, axis: DVec3) {
        (self.part, self.rear, self.front, self.link_axis) = (part.into(), rear, front, axis);
        let own = |w: &LinkSwap| w.part.as_ref().is_some_and(|p| p.part.eq_ignore_ascii_case(part));
        for w in self.swaps.iter_mut().filter(|w| own(w)) {
            w.part = None;
        }
        self.swaps.retain(|w| w.part.is_some() || w.colour.is_some());
    }

    /// Link `index`'s part and its pins and axis.
    pub fn link_part(&self, index: u32) -> (&str, DVec3, DVec3, DVec3) {
        match self.swaps.iter().find(|w| w.index == index).and_then(|w| w.part.as_ref()) {
            Some(p) => (&p.part, p.rear, p.front, p.axis),
            None => (&self.part, self.rear, self.front, self.link_axis),
        }
    }

    /// Link `index`'s colour.
    pub fn link_colour(&self, index: u32) -> u32 {
        self.swaps.iter().find(|w| w.index == index).and_then(|w| w.colour).unwrap_or(self.colour)
    }

    /// Links of another part than the chain's.
    pub fn swapped_parts(&self) -> usize {
        self.swaps.iter().filter(|w| w.part.is_some()).count()
    }

    /// The chain round its wheels, given each wheel part's transform (in [`Chain::wheels`]
    /// order).
    pub fn layout(&self, poses: &[DAffine3]) -> Result<Layout, String> {
        if self.wheels.len() < 2 || poses.len() != self.wheels.len() {
            return Err("a chain needs two wheels or more".into());
        }
        let centres: Vec<DVec3> = self.wheels.iter().zip(poses).map(|(w, p)| p.transform_point3(w.at)).collect();
        let axes: Vec<DVec3> = self.wheels.iter().zip(poses).map(|(w, p)| (p.matrix3 * w.axis).normalize_or_zero()).collect();
        let mut normal = DVec3::ZERO;
        for (k, a) in axes.iter().enumerate() {
            let a = if a.dot(axes[0]) < 0.0 { -*a } else { *a };
            if a.angle_between(axes[0]) > PARALLEL {
                return Err(format!("wheel {} is not parallel to wheel {}", self.wheels[k].id, self.wheels[0].id));
            }
            normal += a;
        }
        let normal = normal.normalize_or_zero();
        if normal == DVec3::ZERO {
            return Err("the wheels have no axis".into());
        }
        let mid = centres.iter().map(|c| c.dot(normal)).sum::<f64>() / centres.len() as f64;
        for (k, c) in centres.iter().enumerate() {
            let off = c.dot(normal) - mid;
            if off.abs() > OFF_PLANE {
                return Err(format!("wheel {} is {:.1} LDU out of the chain's plane", self.wheels[k].id, off.abs()));
            }
        }
        let flat: Vec<DVec3> = centres.iter().map(|c| *c - normal * (c.dot(normal) - mid)).collect();
        let centroid = flat.iter().sum::<DVec3>() / flat.len() as f64;
        let u = normal.any_orthonormal_vector();
        let v = normal.cross(u);
        let mut order: Vec<usize> = (0..flat.len()).collect();
        order.sort_by(|&a, &b| {
            let ang = |i: usize| (flat[i] - centroid).dot(v).datan2((flat[i] - centroid).dot(u));
            ang(a).total_cmp(&ang(b))
        });
        let wheels: Vec<PathWheel> = order
            .iter()
            .map(|&i| {
                let w = &self.wheels[i];
                PathWheel {
                    centre: flat[i],
                    pin_radius: pin_circle_radius(self.pitch, w.n),
                    links_per_rev: f64::from(w.n),
                    outside: w.side == Side::Out,
                    wrap: None,
                }
            })
            .collect();
        let path = ChainPath::new(&wheels, normal);
        if !path.length.is_finite() || path.length < 3.0 * self.pitch {
            return Err("the wheels are too close for a chain".into());
        }
        // Never tight beyond the links' play (1/16 of a link): a link more instead, loose. A count
        // of its own may stretch the chain, up to what links stretch under tension.
        let fewest = ((path.length / self.pitch - TIGHT_PLAY).ceil() as u32).max(3);
        let links = self.links.unwrap_or(fewest);
        let slack = f64::from(links) * self.pitch - path.length;
        let fit = Fit { links, length: path.length, slack, sag: 0.0 };
        if links < fewest && fit.stretch(self.pitch) > MAX_STRETCH {
            return Err(format!(
                "{links} links are too few: they would stretch {:.1} %, and links stretch {:.2} % at the most",
                fit.stretch(self.pitch) * 100.0,
                MAX_STRETCH * 100.0
            ));
        }
        // More than a link's slack hangs on the lowest run (LDraw's +Y is down).
        let path = path.hang(slack, self.pitch, DVec3::Y);
        let fit = Fit { sag: path.sag_depth(), ..fit };
        let mut layout = Layout { path, fit, order, s0: 0.0 };
        layout.s0 = self.phase(&layout, poses);
        Ok(layout)
    }

    /// The rear pin of each link along a layout.
    pub fn pins(&self, layout: &Layout) -> Vec<DVec3> {
        let spacing = layout.path.length / f64::from(layout.fit.links);
        (0..layout.fit.links).map(|k| layout.path.point(layout.s0 + f64::from(k) * spacing)).collect()
    }

    /// How far wheel `w` (pose `pose`) must turn about its axis, as it points in the model
    /// (radians, within half a tooth), for its tooth gaps to meet `pins`. `None`: not a gear, or no
    /// pin runs round it.
    fn gap_error(&self, w: usize, pose: &DAffine3, pins: &[DVec3]) -> Option<f64> {
        let wheel = &self.wheels[w];
        let t = wheel.teeth?;
        let c = pose.transform_point3(wheel.at);
        let a = (pose.matrix3 * wheel.axis).normalize_or_zero();
        let r = (pose.matrix3 * t.ref_dir).reject_from(a).normalize_or_zero();
        let b = a.cross(r);
        let radius = pin_circle_radius(self.pitch, wheel.n);
        let n = f64::from(t.count);
        let gap = (t.tip_deg + 180.0 / n).to_radians();
        let (mut cs, mut sn, mut k) = (0.0, 0.0, 0);
        for p in pins {
            let d = *p - c;
            let flat = d.reject_from(a);
            if (flat.length() - radius).abs() > 3.0 || d.dot(a).abs() > 12.0 {
                continue;
            }
            let ang = flat.dot(b).datan2(flat.dot(r));
            cs += (n * (ang - gap)).dcos();
            sn += (n * (ang - gap)).dsin();
            k += 1;
        }
        (k > 0 && r != DVec3::ZERO).then(|| sn.datan2(cs) / n)
    }

    /// The path offset that puts the pins between the first gear's teeth (0 without gears).
    fn phase(&self, layout: &Layout, poses: &[DAffine3]) -> f64 {
        let Some(w) = self.wheels.iter().position(|w| w.teeth.is_some()) else { return 0.0 };
        let spacing = layout.path.length / f64::from(layout.fit.links);
        let error = |s0: f64| {
            let l = Layout { s0, ..layout.clone() };
            self.gap_error(w, &poses[w], &self.pins(&l)).map(f64::abs)
        };
        // Coarse samples over one link, then halving steps round the best.
        let mut best = (0.0, f64::MAX);
        for k in 0..32 {
            let s0 = spacing * f64::from(k) / 32.0;
            if let Some(e) = error(s0).filter(|e| *e < best.1) {
                best = (s0, e);
            }
        }
        if best.1 == f64::MAX {
            return 0.0;
        }
        let mut step = spacing / 64.0;
        while step > 1e-4 {
            for s0 in [best.0 - step, best.0 + step] {
                if let Some(e) = error(s0).filter(|e| *e < best.1) {
                    best = (s0, e);
                }
            }
            step *= 0.5;
        }
        best.0
    }

    /// For each wheel, how far it must turn about its axis (radians, about the axis as it points
    /// in the model) for its teeth to meet the chain: 0 for the first gear (the chain is placed
    /// on it) and for wheels without teeth.
    pub fn turns(&self, poses: &[DAffine3]) -> Result<Vec<f64>, String> {
        let layout = self.layout(poses)?;
        let pins = self.pins(&layout);
        Ok((0..self.wheels.len()).map(|w| self.gap_error(w, &poses[w], &pins).unwrap_or(0.0)).collect())
    }

    /// The link transforms along a layout. Each link's +Y side faces into the loop, towards the
    /// wheels, as in built models (the pin axis then points along or against the normal,
    /// depending on the link's pins).
    pub fn links(&self, layout: &Layout) -> Vec<DAffine3> {
        let n = layout.fit.links;
        let spacing = layout.path.length / f64::from(n);
        let normal = layout.path.normal;
        (0..n)
            .map(|k| {
                let (_, rear, front, axis) = self.link_part(k);
                let local = frame(front - rear, axis)?;
                let r = layout.path.point(layout.s0 + f64::from(k) * spacing);
                let f = layout.path.point(layout.s0 + f64::from(k + 1) * spacing);
                // The path runs anticlockwise about the normal: inside is to the left.
                let inside = normal.cross(f - r);
                let m = frame(f - r, normal)? * local.transpose();
                let m = if (m * DVec3::Y).dot(inside) < 0.0 { frame(f - r, -normal)? * local.transpose() } else { m };
                Some(DAffine3::from_mat3_translation(m, r - m * rear))
            })
            .collect::<Option<Vec<_>>>()
            .unwrap_or_default()
    }
}

impl Helper for Chain {
    fn word(&self) -> &str {
        WORD
    }

    fn intent(&self) -> Vec<String> {
        let links = self.links.map(|n| format!(" links={n}")).unwrap_or_default();
        let mut out = vec![format!(
            "family={} part={} colour={} pitch={} rear={} front={} axis={}{links}",
            self.family,
            self.part,
            self.colour,
            round(self.pitch),
            v3(self.rear),
            v3(self.front),
            v3(self.link_axis)
        )];
        for w in &self.wheels {
            let side = if w.side == Side::In { "in" } else { "out" };
            let teeth = w.teeth.map(|t| format!(" teeth={} tip={} ref={}", t.count, round(t.tip_deg), v3(t.ref_dir))).unwrap_or_default();
            out.push(format!("wheel={} n={} at={} axis={} side={side}{teeth}", w.id, w.n, v3(w.at), v3(w.axis)));
        }
        for w in &self.swaps {
            let part = w.part.as_ref().map(|p| format!(" part={} rear={} front={} axis={}", p.part, v3(p.rear), v3(p.front), v3(p.axis)));
            let colour = w.colour.map(|c| format!(" colour={c}"));
            out.push(format!("link={}{}{}", w.index, part.unwrap_or_default(), colour.unwrap_or_default()));
        }
        out
    }

    fn anchors(&self) -> Vec<SmolStr> {
        self.wheels.iter().map(|w| w.id.clone()).collect()
    }

    fn generate(&self, anchors: &[DAffine3]) -> Result<Generated, String> {
        let layout = self.layout(anchors)?;
        let lines = (0..)
            .zip(self.links(&layout))
            .map(|(k, xform)| {
                let file = PartName::new(&format!("{}.dat", self.link_part(k).0));
                format_line(&Line::Ref { color: ColorCode(self.link_colour(k)), xform: snap(xform), file })
            })
            .collect();
        Ok(Generated { lines, files: Vec::new() })
    }
}

/// Rounds a transform for writing (positions to 1/1000 LDU, the matrix to 6 decimals).
pub(crate) fn snap(x: DAffine3) -> DAffine3 {
    let r = |v: DVec3| DVec3::new(round(v.x), round(v.y), round(v.z));
    let t = x.translation;
    DAffine3 {
        matrix3: DMat3::from_cols(r(x.matrix3.x_axis), r(x.matrix3.y_axis), r(x.matrix3.z_axis)),
        translation: DVec3::new((t.x * 1e3).round() / 1e3, (t.y * 1e3).round() / 1e3, (t.z * 1e3).round() / 1e3),
    }
}

/// Reads a `FLEX` helper (for [`crate::helpers::Kinds`]).
pub fn parse(intent: &[String]) -> Option<Box<dyn Helper>> {
    Chain::parse(intent).map(|c| Box::new(c) as Box<dyn Helper>)
}

/// The links from `a` to `b` (both in) along a loop of `n` links, the shorter way round (ahead
/// on a tie).
pub fn link_run(n: u32, a: u32, b: u32) -> Vec<u32> {
    if n == 0 {
        return Vec::new();
    }
    let (a, b) = (a % n, b % n);
    let ahead = (b + n - a) % n;
    if ahead <= n - ahead { (0..=ahead).map(|k| (a + k) % n).collect() } else { (0..=n - ahead).map(|k| (b + k) % n).collect() }
}

/// Every `step`-th link of a loop of `n` links, from link `from`, once round (`step` 2:
/// alternate links). A step that doesn't divide `n` leaves a shorter gap where the loop closes.
pub fn every_nth(n: u32, step: u32, from: u32) -> Vec<u32> {
    if n == 0 || step == 0 {
        return Vec::new();
    }
    let mut out: Vec<u32> = (0..n.div_ceil(step)).map(|j| (from + j * step) % n).collect();
    out.sort_unstable();
    out.dedup();
    out
}

/// The default side of each wheel (centres in one plane about `normal`, pin circle radii):
/// on the convex hull of the centres, inside; inside the hull and reaching the chain between its
/// two neighbours, outside (a tensioner); otherwise `None` (left out).
pub fn default_sides(centres: &[DVec3], radii: &[f64], normal: DVec3) -> Vec<Option<Side>> {
    let u = normal.any_orthonormal_vector();
    let v = normal.cross(u);
    let p: Vec<(f64, f64)> = centres.iter().map(|c| (c.dot(u), c.dot(v))).collect();
    let hull = hull(&p);
    let mut out = vec![None; centres.len()];
    for &h in &hull {
        out[h] = Some(Side::In);
    }
    if hull.len() < 2 {
        return out;
    }
    for i in 0..centres.len() {
        if out[i].is_some() {
            continue;
        }
        // The hull edge nearest the wheel: the chain runs outside it at about the two end
        // wheels' radii.
        let reach = (0..hull.len())
            .map(|k| {
                let (a, b) = (hull[k], hull[(k + 1) % hull.len()]);
                let d = segment_distance(p[i], p[a], p[b]);
                d - (radii[a] + radii[b]) * 0.5
            })
            .fold(f64::MAX, f64::min);
        if reach < radii[i] {
            out[i] = Some(Side::Out);
        }
    }
    out
}

fn segment_distance(q: (f64, f64), a: (f64, f64), b: (f64, f64)) -> f64 {
    let (dx, dy) = (b.0 - a.0, b.1 - a.1);
    let len2 = dx * dx + dy * dy;
    let t = if len2 > 0.0 { (((q.0 - a.0) * dx + (q.1 - a.1) * dy) / len2).clamp(0.0, 1.0) } else { 0.0 };
    ((q.0 - a.0 - t * dx).powi(2) + (q.1 - a.1 - t * dy).powi(2)).sqrt()
}

/// Indices of the convex hull, anticlockwise (Andrew's monotone chain). Collinear points on an
/// edge are left out; two points are their own hull.
fn hull(p: &[(f64, f64)]) -> Vec<usize> {
    let mut idx: Vec<usize> = (0..p.len()).collect();
    idx.sort_by(|&a, &b| p[a].0.total_cmp(&p[b].0).then(p[a].1.total_cmp(&p[b].1)));
    if idx.len() < 3 {
        return idx;
    }
    let cross = |o: usize, a: usize, b: usize| (p[a].0 - p[o].0) * (p[b].1 - p[o].1) - (p[a].1 - p[o].1) * (p[b].0 - p[o].0);
    let mut lower: Vec<usize> = Vec::new();
    for &i in &idx {
        while lower.len() >= 2 && cross(lower[lower.len() - 2], lower[lower.len() - 1], i) <= 1e-9 {
            lower.pop();
        }
        lower.push(i);
    }
    let mut upper: Vec<usize> = Vec::new();
    for &i in idx.iter().rev() {
        while upper.len() >= 2 && cross(upper[upper.len() - 2], upper[upper.len() - 1], i) <= 1e-9 {
            upper.pop();
        }
        upper.push(i);
    }
    lower.pop();
    upper.pop();
    lower.extend(upper);
    lower
}
