//! The flex family catalogue (`data/flex.ron`, S09 §1; plan `conveyors-chains.md` §3.1): chains
//! and treads made of placed links. Each link part gives its two pin points and pin axis, so
//! links that share a pin can be joined into a loop; wheels are spur gears (via
//! `gear_teeth_per_link`) and [`crate::Sprocket`] features naming the family.
//!
//! Path families (plan `flex-editing.md` §3.1) are parts bent along a path: flexible axles,
//! hoses, pneumatic tubes and strings. Each gives its end pieces and its body, so any length is
//! drawn the way the library draws its own ([`PathFamily::pieces`]).

use crate::{Feature, FeatureR, GearKind, PartDataStore};
use glam::{DAffine3, DVec3};
use kb_ldraw::{Library, Line, PartName};
use kb_math::det::Det;
use serde::{Deserialize, Serialize};
use smol_str::SmolStr;

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct FlexCatalogue {
    pub schema: u32,
    pub families: Vec<FlexFamily>,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum FlexKind {
    Chain,
    Tread,
    /// Rubber belts round pulley grooves (one part each, stretched).
    Band,
    /// Parts bent along a path: flexible axles, hoses, tubes and strings ([`PathFamily`]).
    Path,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct FlexFamily {
    pub id: SmolStr,
    pub kind: FlexKind,
    /// Distance between a link's two pins (LDU). Not used by bands.
    #[serde(default)]
    pub pitch: f64,
    /// Spur and double-bevel gears are wheels for this family, one link per this many teeth.
    #[serde(default)]
    pub gear_teeth_per_link: Option<u32>,
    #[serde(default)]
    pub links: Vec<LinkPart>,
    /// Bands: the belt parts, smallest first.
    #[serde(default)]
    pub bands: Vec<BandPart>,
    /// Bands: the most a belt is stretched round its pulleys, as a factor of its length.
    #[serde(default)]
    pub max_stretch: Option<f64>,
    /// Path families: how the part bends and is drawn.
    #[serde(default)]
    pub path: Option<PathFamily>,
    #[serde(default)]
    pub notes: Option<String>,
}

/// A family of parts bent along a path. Pieces are given in the **run frame**: +X along the
/// part, `s` from the start end's origin to the far end's at `length`.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct PathFamily {
    pub length: PathLength,
    pub slack: Slack,
    /// Turns its ends' parts together (flexible axles).
    #[serde(default)]
    pub transmits: bool,
    /// The tightest bend (radius, LDU) before it is warned about.
    pub min_bend: f64,
    /// Straight from each end's origin before the path may bend (LDU).
    pub straight_end: f64,
    /// How far in from an end's origin the point that sits in its hole is (LDU): the middle of
    /// a flexible axle's cross, 0 for a hose's end.
    #[serde(default)]
    pub seat: f64,
    /// Outer radius (LDU), for drawing the path and checking interference.
    pub radius: f64,
    /// What its ends go in or on.
    pub fit: EndFit,
    /// How the library parts lie in their own frame.
    pub frame: PartFrame,
    /// Pieces `s` from the start end.
    pub start: Vec<PathPiece>,
    /// Pieces `s` back from the far end.
    pub end: Vec<PathPiece>,
    pub body: PathBody,
    /// The library parts, shortest first.
    pub parts: Vec<PathPart>,
    /// Cut families with no library parts: the longest cut (LDU).
    #[serde(default)]
    pub max_cut: Option<f64>,
    /// Its ends keep the way they face (a flat cable's plugs): the path twists between them.
    #[serde(default)]
    pub twist: bool,
    /// What the start end goes in or on, when not `fit` (a PF extension wire's 9V-bottom plug).
    #[serde(default)]
    pub start_fit: Option<EndFit>,
    /// The lengths it is sold in, shortest first (a cable: wire between its plugs' exits, LDU).
    /// A curve of the family keeps one of them; none: cut to any length.
    #[serde(default)]
    pub stock: Vec<Stock>,
    /// Library parts that draw a device with this wire fixed to it, coiled: dropped in, they
    /// become the device and its wire (a lead family; its length is the device's).
    #[serde(default)]
    pub coiled: Vec<Coiled>,
    /// Its weight against its stiffness, for *Relax* in Build: how far each rod step pulls its
    /// middle down (LDU). A thin wire hangs and lies on what is under it; a stiff hose barely
    /// sags. None: from `min_bend` (the tighter it bends easily, the floppier).
    #[serde(default)]
    pub sag: Option<f64>,
}

/// A length a cable is sold in.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Stock {
    /// What it is called (the set or element: `8886`).
    pub name: String,
    /// Wire between its plugs' exits (LDU).
    pub length: f64,
    /// The library part that draws it coiled (`60656`): dropped in, it becomes this cable.
    #[serde(default)]
    pub part: Option<String>,
}

/// What a library cable part is ([`FlexCatalogue::cable_part`]).
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum CablePart<'a> {
    /// A wire with a plug at each end, of that length.
    Stock(&'a Stock),
    /// A device and its own wire.
    Coiled(&'a Coiled),
}

/// A library part drawing a device and its coiled wire (`58120c01`).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Coiled {
    pub part: String,
    /// The bare device (`58120`), placed in it as it is in the library part.
    pub device: String,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum PathLength {
    /// Each part is its own length: it bends to fit and reaches no further.
    Fixed,
    /// Cut to any length up to the longest part.
    Cut,
}

/// What a path part's end goes in or on.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub enum EndFit {
    /// Into a hole at least this round (LDU): a pin or axle hole, or a clip for a 3 mm hose.
    Hole { min_radius: f64 },
    /// Over a male cylinder about this round (LDU): a pneumatic nozzle (or a bar: they are the
    /// same shape), an axle end.
    Over { radius: f64 },
    /// Onto an anti-stud (a string's end stud).
    Stud,
    /// Its plug onto a socket of that system (a cable).
    Plug(crate::schema::PlugSystem),
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum Slack {
    /// Bends smoothly between its ends (Bézier fit).
    Stiff,
    /// Hangs under gravity when its ends are closer than its length.
    Hang,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum PartFrame {
    /// Along X, centred on the origin (axles, tubes, ribbed hoses, strings).
    CentredX,
    /// Along +Y from the origin (Flex-System hoses).
    StartY,
}

/// A piece at a fixed place from one end: `file` at `s`, turned by `rows` (an LDraw matrix,
/// row by row) and moved by `off`, in a frame at that point.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct PathPiece {
    pub file: String,
    pub s: f64,
    pub rows: [f64; 9],
    #[serde(default)]
    pub off: [f64; 3],
    /// How some library parts turn this piece instead (a round end mirrored or turned about the
    /// run: the same shape). Only `validate-data` reads it; we draw `rows`.
    #[serde(default)]
    pub alt: Option<[f64; 9]>,
}

/// The middle of the part, between its end pieces.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub enum PathBody {
    /// `file` every `pitch`, from `first` after the start to `last` before the end (both
    /// included), unscaled. `centred`: as many as fit between them, the row centred on the part
    /// (strings). `alt` as for [`PathPiece::alt`], piece by piece.
    Pitch {
        file: String,
        rows: [f64; 9],
        #[serde(default)]
        off: [f64; 3],
        first: f64,
        last: f64,
        pitch: f64,
        #[serde(default)]
        centred: bool,
        #[serde(default)]
        alt: Option<[f64; 9]>,
    },
    /// A tube one LDU long along its own +Y, scaled along it from `from` after the start to `to`
    /// before the end. A plain tube has no seams, so scaling it along its axis draws cleanly.
    Stretch {
        file: String,
        rows: [f64; 9],
        #[serde(default)]
        off: [f64; 3],
        from: f64,
        to: f64,
    },
}

/// A library part of a path family: its run, end origin to end origin (LDU).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct PathPart {
    /// LDraw part name without `.dat`.
    pub part: String,
    pub length: f64,
}

impl PathFamily {
    /// The pieces of a part `length` long, start end first. A stretched body is drawn in pieces
    /// at most `most` long, so it follows a bend.
    pub fn pieces(&self, length: f64, most: f64) -> Vec<Piece> {
        let at = |file: &str, s: f64, rows: &[f64; 9], off: &[f64; 3], scale: f64, len: f64| Piece {
            file: file.into(),
            s,
            local: DAffine3::from_mat3_translation(mat(*rows) * glam::DMat3::from_diagonal(DVec3::new(1.0, scale, 1.0)), (*off).into()),
            len,
        };
        let mut out: Vec<Piece> = self.start.iter().map(|p| at(&p.file, p.s, &p.rows, &p.off, 1.0, 0.0)).collect();
        match &self.body {
            PathBody::Pitch { file, rows, off, first, last, pitch, centred, .. } => {
                let room = length - first - last;
                if room >= -1e-9 {
                    let n = (room / pitch + 1e-6).floor();
                    let s0 = if *centred { first + (room - n * pitch) / 2.0 } else { *first };
                    for k in 0..=n as usize {
                        out.push(at(file, s0 + pitch * k as f64, rows, off, 1.0, *pitch));
                    }
                }
            }
            PathBody::Stretch { file, rows, off, from, to } => {
                let body = length - from - to;
                if body > 1e-9 {
                    let n = (body / most).ceil().max(1.0);
                    let step = body / n;
                    for k in 0..n as usize {
                        out.push(at(file, from + step * k as f64, rows, off, step, step));
                    }
                }
            }
        }
        out.extend(self.end.iter().map(|p| at(&p.file, length - p.s, &p.rows, &p.off, 1.0, 0.0)));
        out
    }

    /// Where a piece sits in a straight part `length` long, in the part's own frame.
    pub fn placed(&self, length: f64, p: &Piece) -> DAffine3 {
        match self.frame {
            PartFrame::CentredX => DAffine3::from_translation(DVec3::new(p.s - length / 2.0, 0.0, 0.0)) * p.local,
            PartFrame::StartY => {
                DAffine3::from_mat3(y_to_x().transpose()) * DAffine3::from_translation(DVec3::new(p.s, 0.0, 0.0)) * p.local
            }
        }
    }

    /// What end `end` (0 the start) goes in or on.
    pub fn fit_at(&self, end: usize) -> EndFit {
        match (end, self.start_fit) {
            (0, Some(f)) => f,
            _ => self.fit,
        }
    }

    /// The shortest stock at least `length` long.
    pub fn stock_for(&self, length: f64) -> Option<&Stock> {
        self.stock.iter().find(|s| s.length >= length - 1e-6)
    }

    /// The longest part (cut families are cut from it), or the longest cut.
    pub fn longest(&self) -> f64 {
        self.parts.iter().map(|p| p.length).fold(self.max_cut.unwrap_or(0.0), f64::max)
    }
}

/// A piece of a flexible part: the subfile `file` placed `s` along its run from the start end,
/// with `local` its placement in a frame at that point whose +X runs along the part.
#[derive(Debug, Clone, PartialEq)]
pub struct Piece {
    pub file: SmolStr,
    pub s: f64,
    pub local: DAffine3,
    /// How much of the run a body piece covers, from `s` (0 for an end piece).
    pub len: f64,
}

fn mat(rows: [f64; 9]) -> glam::DMat3 {
    glam::DMat3::from_cols_array(&rows).transpose()
}

/// The run (+Y in the part) turned onto +X (Flex-System hoses).
fn y_to_x() -> glam::DMat3 {
    mat([0.0, 1.0, 0.0, -1.0, 0.0, 0.0, 0.0, 0.0, 1.0])
}

/// A rubber belt: a ring as modelled, measured from its LDraw torus.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct BandPart {
    /// LDraw part name without `.dat`.
    pub part: String,
    /// Radius of the ring's centreline (LDU).
    pub radius: f64,
    /// Radius of its round cross-section (LDU).
    pub thickness: f64,
    /// LDraw colour LEGO makes it in: belts are colour-coded by size. A band put in or switched
    /// to this belt takes it.
    #[serde(default)]
    pub colour: Option<u32>,
}

impl BandPart {
    /// Length round the centreline, unstretched (LDU).
    pub fn length(&self) -> f64 {
        std::f64::consts::TAU * self.radius
    }
}

/// A link part: its pins in its own frame. The next link's `rear` pin sits on this one's `front`
/// (or the other way round: links may be placed reversed).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct LinkPart {
    /// LDraw part name without `.dat`.
    pub part: String,
    pub rear: [f64; 3],
    pub front: [f64; 3],
    /// Pin axis direction.
    pub axis: [f64; 3],
}

impl FlexFamily {
    /// Links per revolution of `f` as a wheel of this family, if it is one: a spur gear whose
    /// teeth divide by `gear_teeth_per_link`, or a sprocket of this family.
    pub fn links_per_rev(&self, f: &FeatureR) -> Option<u32> {
        wheel_links(&self.id, self.gear_teeth_per_link, f)
    }

    /// Radius of the circle the pins lie on when `n` links wrap a wheel (each link a chord).
    pub fn pin_circle_radius(&self, n: u32) -> f64 {
        pin_circle_radius(self.pitch, n)
    }
}

/// A link part as resolved for a placed part: what connectivity needs to join links into loops
/// and find their wheels (positions in the part's frame).
#[derive(Debug, Clone, PartialEq)]
pub struct LinkR {
    pub family: SmolStr,
    pub pitch: f64,
    pub gear_teeth_per_link: Option<u32>,
    pub rear: DVec3,
    pub front: DVec3,
    /// Unit pin axis.
    pub axis: DVec3,
}

impl LinkR {
    pub fn new(f: &FlexFamily, l: &LinkPart) -> Self {
        LinkR {
            family: f.id.clone(),
            pitch: f.pitch,
            gear_teeth_per_link: f.gear_teeth_per_link,
            rear: l.rear.into(),
            front: l.front.into(),
            axis: DVec3::from(l.axis).normalize_or_zero(),
        }
    }

    /// Links per revolution of `f` as a wheel of this link's family ([`FlexFamily::links_per_rev`]).
    pub fn links_per_rev(&self, f: &FeatureR) -> Option<u32> {
        wheel_links(&self.family, self.gear_teeth_per_link, f)
    }
}

fn wheel_links(family_id: &str, gear_teeth_per_link: Option<u32>, f: &FeatureR) -> Option<u32> {
    match f {
        FeatureR::Gear { teeth, kind: GearKind::Spur | GearKind::DoubleBevel, .. } => {
            let k = gear_teeth_per_link?;
            (k > 0 && teeth % k == 0).then(|| teeth / k)
        }
        FeatureR::Sprocket { family, links_per_rev, .. } if *family == family_id => Some(*links_per_rev),
        _ => None,
    }
}

/// Radius of the circle the pins lie on when `n` links of `pitch` wrap a wheel (each link a
/// chord).
pub fn pin_circle_radius(pitch: f64, n: u32) -> f64 {
    pitch / (2.0 * (std::f64::consts::PI / f64::from(n)).dsin())
}

impl FlexCatalogue {
    /// Reads `dir/flex.ron`.
    pub fn load(dir: &std::path::Path) -> Result<Self, String> {
        let path = dir.join("flex.ron");
        let text = std::fs::read_to_string(&path).map_err(|e| format!("{}: {e}", path.display()))?;
        ron::from_str(text.trim_start_matches('\u{feff}')).map_err(|e| format!("{}: {e}", path.display()))
    }

    /// The family a library part draws coiled (an extension wire, or a device with its wire), and
    /// which: dropped in, it becomes a cable of that family.
    pub fn cable_part(&self, part: &PartName) -> Option<(&FlexFamily, CablePart<'_>)> {
        let stem = part.stem();
        self.families.iter().find_map(|f| {
            let p = f.path.as_ref()?;
            p.stock
                .iter()
                .find(|s| s.part.as_deref().is_some_and(|x| x.eq_ignore_ascii_case(stem)))
                .map(CablePart::Stock)
                .or_else(|| p.coiled.iter().find(|c| c.part.eq_ignore_ascii_case(stem)).map(CablePart::Coiled))
                .map(|c| (f, c))
        })
    }

    pub fn get(&self, id: &str) -> Option<&FlexFamily> {
        self.families.iter().find(|f| f.id == id)
    }

    /// The family and link entry of a part, if it is a link.
    pub fn link(&self, part: &PartName) -> Option<(&FlexFamily, &LinkPart)> {
        let stem = part.stem();
        self.families.iter().find_map(|f| f.links.iter().find(|l| l.part.eq_ignore_ascii_case(stem)).map(|l| (f, l)))
    }
}

/// The catalogue's schema: 2 brought path families.
pub const SCHEMA: u32 = 2;

/// Problems in a path family's own numbers.
fn check_path(id: &str, p: &PathFamily) -> Vec<String> {
    let mut out = Vec::new();
    if p.min_bend <= 0.0 || p.radius <= 0.0 || p.straight_end < 0.0 || !(0.0..=p.straight_end).contains(&p.seat) {
        out.push(format!("{id}: min_bend and radius must be > 0, 0 ≤ seat ≤ straight_end"));
    }
    match (p.length, p.parts.is_empty(), p.max_cut) {
        (PathLength::Fixed, true, _) => out.push(format!("{id}: a fixed-length family lists its parts")),
        (PathLength::Fixed, _, Some(_)) => out.push(format!("{id}: max_cut is for cut families")),
        (PathLength::Cut, true, None) => out.push(format!("{id}: a cut family lists its parts or gives max_cut")),
        _ => {}
    }
    if p.parts.windows(2).any(|w| w[0].length >= w[1].length) {
        out.push(format!("{id}: parts go shortest first"));
    }
    if p.stock.windows(2).any(|w| w[0].length >= w[1].length) {
        out.push(format!("{id}: stock goes shortest first"));
    }
    if p.stock.iter().any(|s| s.length <= 2.0 * p.straight_end) {
        out.push(format!("{id}: stock must be longer than its straight ends"));
    }
    if !p.coiled.is_empty() && !p.start.is_empty() {
        out.push(format!("{id}: coiled devices are for a lead family (no start piece: the device is its start)"));
    }
    if matches!(p.start_fit, Some(f) if !matches!(f, EndFit::Plug(_))) || (p.start_fit.is_some() && !matches!(p.fit, EndFit::Plug(_))) {
        out.push(format!("{id}: start_fit is for a cable whose ends plug onto different sockets"));
    }
    let (head, tail) = match &p.body {
        PathBody::Pitch { first, last, pitch, .. } => {
            if *pitch <= 0.0 {
                out.push(format!("{id}: pitch must be > 0"));
            }
            (*first, *last)
        }
        PathBody::Stretch { from, to, .. } => (*from, *to),
    };
    for a in &p.parts {
        if a.length < head + tail {
            out.push(format!("{id}: {} is shorter than its end pieces ({} LDU)", a.part, head + tail));
        }
        if let PathBody::Pitch { pitch, centred: false, .. } = &p.body
            && p.length == PathLength::Fixed
        {
            let n = (a.length - head - tail) / pitch;
            if (n - n.round()).abs() > 1e-6 {
                out.push(format!("{id}: {} is not whole {pitch} LDU pieces between its ends", a.part));
            }
        }
    }
    out
}

/// Donors of our own (`kb-*.dat`, in `dir/donors`) that a path family names but that are
/// missing.
pub fn check_donors(cat: &FlexCatalogue, dir: &std::path::Path) -> Vec<String> {
    let mut out = Vec::new();
    for f in &cat.families {
        let Some(p) = &f.path else { continue };
        let body = match &p.body {
            PathBody::Pitch { file, .. } | PathBody::Stretch { file, .. } => file,
        };
        let files = p.start.iter().chain(&p.end).map(|x| &x.file).chain(std::iter::once(body));
        for file in files.filter(|x| is_own_donor(x)) {
            if !dir.join("donors").join(file).is_file() {
                out.push(format!("{}: donor {file} is not in data/donors", f.id));
            }
        }
    }
    out
}

/// A donor of ours: `kb-rigid3mm-seg.dat`, kept in `data/donors` and embedded in the models
/// that use it.
pub fn is_own_donor(file: &str) -> bool {
    file.get(..3).is_some_and(|p| p.eq_ignore_ascii_case("kb-"))
}

/// Problems in the catalogue and between it and the part data: repeated family ids or link
/// parts, pins not one pitch apart or not across the pin axis, and sprockets naming a family
/// the catalogue lacks.
pub fn check(cat: &FlexCatalogue, store: &PartDataStore) -> Vec<String> {
    let mut out = Vec::new();
    if cat.schema != SCHEMA {
        out.push(format!("schema {} (expected {SCHEMA})", cat.schema));
    }
    let mut ids = std::collections::HashSet::new();
    let mut parts = std::collections::HashMap::new();
    for f in &cat.families {
        if !ids.insert(f.id.clone()) {
            out.push(format!("family {} appears twice", f.id));
        }
        if f.path.is_some() != (f.kind == FlexKind::Path) {
            out.push(format!("{}: a path family, and only one, has `path`", f.id));
        }
        if let Some(p) = &f.path {
            if !f.links.is_empty() {
                out.push(format!("{}: a path family has no links", f.id));
            }
            let coils = p.stock.iter().filter_map(|s| s.part.as_ref()).chain(p.coiled.iter().map(|c| &c.part));
            for a in p.parts.iter().map(|a| &a.part).chain(coils) {
                if let Some(other) = parts.insert(a.to_ascii_lowercase(), f.id.clone()) {
                    out.push(format!("part {} is in {other} and {}", a, f.id));
                }
            }
            out.extend(check_path(&f.id, p));
            continue;
        }
        if f.kind == FlexKind::Band {
            if f.bands.is_empty() || !f.links.is_empty() {
                out.push(format!("{}: a band family has belt parts and no links", f.id));
            }
            if f.max_stretch.is_none_or(|s| s <= 1.0) {
                out.push(format!("{}: max_stretch must be > 1", f.id));
            }
            for b in &f.bands {
                if let Some(other) = parts.insert(b.part.to_ascii_lowercase(), f.id.clone()) {
                    out.push(format!("band part {} is in {other} and {}", b.part, f.id));
                }
                if b.radius <= 0.0 || b.thickness <= 0.0 || b.thickness >= b.radius {
                    out.push(format!("{}: {} needs 0 < thickness < radius", f.id, b.part));
                }
            }
            if f.bands.windows(2).any(|w| w[0].radius >= w[1].radius) {
                out.push(format!("{}: belts go smallest first", f.id));
            }
            continue;
        }
        if f.pitch <= 0.0 {
            out.push(format!("{}: pitch must be > 0", f.id));
        }
        if f.gear_teeth_per_link == Some(0) {
            out.push(format!("{}: gear_teeth_per_link must be > 0", f.id));
        }
        for l in &f.links {
            if let Some(other) = parts.insert(l.part.to_ascii_lowercase(), f.id.clone()) {
                out.push(format!("link part {} is in {other} and {}", l.part, f.id));
            }
            let span = DVec3::from(l.front) - DVec3::from(l.rear);
            let axis = DVec3::from(l.axis);
            if (span.length() - f.pitch).abs() > 0.01 {
                out.push(format!("{}: {} pins are {:.2} LDU apart, not the pitch {}", f.id, l.part, span.length(), f.pitch));
            }
            if axis.length() < 1e-9 || span.normalize_or_zero().dot(axis.normalize_or_zero()).abs() > 1e-6 {
                out.push(format!("{}: {} pin axis must be a direction across the pins", f.id, l.part));
            }
        }
    }
    // A coiled device's bare part says where its wire leaves it and how long the wire is.
    for f in &cat.families {
        for c in f.path.iter().flat_map(|p| &p.coiled) {
            let wire = store.get(&PartName::new(&format!("{}.dat", c.device))).and_then(|d| {
                d.features.iter().find_map(|x| match x {
                    Feature::Electric(e) => e.cable.as_ref().map(|k| k.length),
                    _ => None,
                })
            });
            match wire {
                None => out.push(format!("{}: {}'s device {} has no cable exit in the part data", f.id, c.part, c.device)),
                Some(l) if l <= 0.0 => out.push(format!("{}: {}'s device {} has no cable length", f.id, c.part, c.device)),
                Some(_) => {}
            }
        }
    }
    let mut files: Vec<_> = store.files().collect();
    files.sort_by(|a, b| a.0.cmp(b.0));
    for (name, data) in files {
        for feat in &data.features {
            if let Feature::Sprocket(s) = feat
                && cat.get(&s.family).is_none()
            {
                out.push(format!("{name}: sprocket family {} is not in the catalogue", s.family));
            }
        }
    }
    out
}

/// Pins without a cylinder under them in the link part's LDraw geometry: every pin point must
/// lie on the axis line of some cylinder primitive (`4-4cylo`, `4-4cyli`, ...) along the pin axis
/// (within 0.25 LDU). Parts missing from the library are reported too.
pub fn check_geometry(cat: &FlexCatalogue, lib: &Library) -> Vec<String> {
    let mut out = Vec::new();
    // Belts: a torus primitive in the part whose radii are the ones given (within 0.05 LDU).
    for f in &cat.families {
        for b in &f.bands {
            let name = PartName::new(&format!("{}.dat", b.part));
            let mut rings = Vec::new();
            if !tori(lib, &name, DAffine3::IDENTITY, 0, &mut rings) {
                out.push(format!("{}: band part {} is not in the library", f.id, b.part));
                continue;
            }
            let fits = rings.iter().any(|&(r, t)| (r - b.radius).abs() < 0.05 && (t - b.thickness).abs() < 0.05);
            if !fits {
                out.push(format!(
                    "{}: {} has no torus of radius {} and thickness {} (found {rings:?})",
                    f.id, b.part, b.radius, b.thickness
                ));
            }
        }
    }
    // Path families: each part's own lines are the pieces we bend, in any order.
    for f in &cat.families {
        let Some(path) = &f.path else { continue };
        for a in &path.parts {
            let part = &a.part;
            // Each piece as we draw it, and as the library may draw it instead (`alt`).
            let mut turned = path.clone();
            for p in turned.start.iter_mut().chain(turned.end.iter_mut()) {
                p.rows = p.alt.unwrap_or(p.rows);
            }
            if let PathBody::Pitch { rows, alt: Some(alt), .. } = &mut turned.body {
                *rows = *alt;
            }
            let pieces = |fam: &PathFamily| fam.pieces(a.length, f64::INFINITY).into_iter().map(|p| path.placed(a.length, &p));
            let want: Vec<_> =
                path.pieces(a.length, f64::INFINITY).into_iter().zip(pieces(path).zip(pieces(&turned))).map(|(p, x)| (x, p.file)).collect();
            let name = PartName::new(&format!("{part}.dat"));
            let Some(have) = lib.load(&name).ok().and_then(|d| {
                d.main().map(|file| {
                    file.lines
                        .iter()
                        .filter_map(|e| match &e.line {
                            Line::Ref { xform, file, .. } => Some((file.file_name().to_ascii_lowercase(), *xform)),
                            _ => None,
                        })
                        .collect::<Vec<_>>()
                })
            }) else {
                out.push(format!("{}: {part} is not in the library", f.id));
                continue;
            };
            let mut left = have;
            let same = want.iter().all(|((wx, ax), wf)| {
                let wf = wf.rsplit('\\').next().unwrap_or(wf).to_ascii_lowercase();
                let hit = left.iter().position(|(hf, hx)| *hf == wf && (hx.abs_diff_eq(*wx, 1e-6) || hx.abs_diff_eq(*ax, 1e-6)));
                hit.map(|k| left.swap_remove(k)).is_some()
            }) && left.is_empty();
            if !same {
                out.push(format!("{}: {part}'s lines are not the pieces we bend it from", f.id));
            }
        }
        // A stretched tube is as round as its donor's outer cylinder.
        if let PathBody::Stretch { file, .. } = &path.body
            && !is_own_donor(file)
        {
            let mut cyls = Vec::new();
            cylinders(lib, &PartName::new(file), DAffine3::IDENTITY, 0, &mut cyls);
            let r = cyls.iter().map(|c| c.2).fold(0.0, f64::max);
            if (r - path.radius).abs() > 0.01 {
                out.push(format!("{}: {file} is {r} LDU round, not {}", f.id, path.radius));
            }
        }
    }
    for f in &cat.families {
        for l in &f.links {
            let name = PartName::new(&format!("{}.dat", l.part));
            let mut cyls = Vec::new();
            if !cylinders(lib, &name, DAffine3::IDENTITY, 0, &mut cyls) {
                out.push(format!("{}: link part {} is not in the library", f.id, l.part));
                continue;
            }
            let axis = DVec3::from(l.axis).normalize_or_zero();
            for (label, pin) in [("rear", l.rear), ("front", l.front)] {
                let pin = DVec3::from(pin);
                let on = cyls.iter().any(|(o, d, _)| d.dot(axis).abs() > 0.9999 && (pin - *o).reject_from(*d).length() < 0.25);
                if !on {
                    out.push(format!("{}: {} {label} pin {pin:?} has no cylinder along {axis:?} in the geometry", f.id, l.part));
                }
            }
        }
    }
    out
}

/// Collects (point, unit axis, radius) of every cylinder primitive under `name`. False if `name` can't
/// be loaded.
fn cylinders(lib: &Library, name: &PartName, xf: DAffine3, depth: u32, out: &mut Vec<(DVec3, DVec3, f64)>) -> bool {
    let Ok(doc) = lib.load(name) else { return false };
    let Some(file) = doc.main() else { return false };
    if depth > 16 {
        return true;
    }
    for e in &file.lines {
        let Line::Ref { xform, file: child, .. } = &e.line else { continue };
        let x = xf * *xform;
        if is_cylinder(child.file_name()) {
            // Primitive cylinders run along +Y from the origin.
            out.push((x.translation, x.matrix3.y_axis.normalize_or_zero(), x.matrix3.x_axis.length()));
        } else {
            cylinders(lib, child, x, depth + 1, out);
        }
    }
    true
}

/// Collects (centreline radius, cross-section radius) of every torus primitive under `name`
/// (`t04i1111.dat`: the major radius is the scale, the minor its ratio `1111` / 10000 of it).
/// False if `name` can't be loaded.
fn tori(lib: &Library, name: &PartName, xf: DAffine3, depth: u32, out: &mut Vec<(f64, f64)>) -> bool {
    let Ok(doc) = lib.load(name) else { return false };
    let Some(file) = doc.main() else { return false };
    if depth > 16 {
        return true;
    }
    for e in &file.lines {
        let Line::Ref { xform, file: child, .. } = &e.line else { continue };
        let x = xf * *xform;
        let f = child.file_name().rsplit(['\\', '/']).next().unwrap_or("").to_ascii_lowercase();
        let b = f.as_bytes();
        let torus = b.len() >= 8
            && b[0] == b't'
            && b[1..3].iter().all(u8::is_ascii_digit)
            && b"ioq".contains(&b[3])
            && b[4..8].iter().all(u8::is_ascii_digit);
        if torus {
            let ratio: f64 = f[4..8].parse::<f64>().unwrap_or(0.0) / 10000.0;
            let r = x.matrix3.x_axis.length();
            let (r, t) = (r, r * ratio);
            if !out.iter().any(|(a, c): &(f64, f64)| (a - r).abs() < 1e-6 && (c - t).abs() < 1e-6) {
                out.push((r, t));
            }
        } else {
            tori(lib, child, x, depth + 1, out);
        }
    }
    true
}

/// `4-4cylo.dat`, `1-4cyli.dat`, `48\4-4cyli.dat`, ...: an LDraw cylinder primitive.
fn is_cylinder(file: &str) -> bool {
    let f = file.rsplit(['\\', '/']).next().unwrap_or(file).to_ascii_lowercase();
    let mut it = f.split('-');
    let (Some(a), Some(b)) = (it.next(), it.next()) else { return false };
    !a.is_empty() && a.chars().all(|c| c.is_ascii_digit()) && b.chars().next().is_some_and(|c| c.is_ascii_digit()) && b.contains("cyl")
}

#[cfg(test)]
mod tests {
    use super::*;

    fn data_dir() -> std::path::PathBuf {
        std::path::PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../data")
    }

    #[test]
    fn the_catalogue_reads_and_agrees_with_the_part_data() {
        let cat = FlexCatalogue::load(&data_dir()).unwrap();
        let store = PartDataStore::load(&data_dir());
        let problems = check(&cat, &store);
        assert!(problems.is_empty(), "{problems:#?}");
        let (fam, link) = cat.link(&PartName::new("3711.DAT")).unwrap();
        assert_eq!((fam.id.as_str(), fam.pitch), ("technic_chain", 16.0));
        assert_eq!(link.front, [0.0, 0.0, 16.0]);
        assert_eq!(cat.link(&PartName::new("57518.dat")).unwrap().0.id, "tread_5w");
        assert!(cat.link(&PartName::new("3001.dat")).is_none());
    }

    #[test]
    fn cable_parts_name_their_family_lengths_and_ends() {
        use crate::schema::PlugSystem;
        let cat = FlexCatalogue::load(&data_dir()).unwrap();
        // The PF extension wire: its 9V-bottom end first, on 9V sockets; the PF end on PF ones.
        let (fam, what) = cat.cable_part(&PartName::new("60656.dat")).unwrap();
        let path = fam.path.as_ref().unwrap();
        assert_eq!(fam.id, "pf_cable");
        assert!(matches!(what, CablePart::Stock(s) if s.name == "8886" && s.length == 500.0));
        assert_eq!((path.fit_at(0), path.fit_at(1)), (EndFit::Plug(PlugSystem::NineV), EndFit::Plug(PlugSystem::Pf)));
        assert_eq!(path.start[0].file, "58124c02.dat");
        assert_eq!(path.stock_for(600.0).map(|s| s.name.as_str()), Some("8871"));
        assert!(path.stock_for(1300.0).is_none());
        // A device with its coiled wire, and the 9V wire.
        let (fam, what) = cat.cable_part(&PartName::new("58120C01.DAT")).unwrap();
        assert_eq!(fam.id, "pf_lead");
        assert!(matches!(what, CablePart::Coiled(c) if c.device == "58120"));
        assert_eq!(cat.cable_part(&PartName::new("21980c01.dat")).unwrap().0.id, "pup_lead");
        assert_eq!(cat.cable_part(&PartName::new("75652.dat")).unwrap().0.id, "9v_cable");
        assert!(cat.cable_part(&PartName::new("58120.dat")).is_none());
    }

    #[test]
    fn the_check_reports_bad_pins_repeats_and_unknown_families() {
        let mut cat = FlexCatalogue::load(&data_dir()).unwrap();
        cat.families[0].links[0].front = [0.0, 0.0, 17.0];
        cat.families[0].links[1].axis = [0.0, 0.0, 1.0];
        let dup = cat.families[0].links[0].clone();
        cat.families[1].links.push(dup);
        let sprocket = ron::from_str::<crate::PartData>(
            "(schema: 1, features: [Sprocket((id: \"s\", family: \"bicycle\", links_per_rev: 8, center: (0, 0, 0), axis: (0, 0, 1), width: 10))])",
        )
        .unwrap();
        let store = PartDataStore::from_entries([(PartName::new("x.dat"), sprocket)]);
        let problems = check(&cat, &store);
        assert!(problems.iter().any(|p| p.contains("3711 pins are 17.00 LDU apart")), "{problems:#?}");
        assert!(problems.iter().any(|p| p.contains("3873 pin axis")), "{problems:#?}");
        assert!(problems.iter().any(|p| p.contains("link part 3711 is in technic_chain and tread_5w")), "{problems:#?}");
        assert!(problems.iter().any(|p| p.contains("sprocket family bicycle")), "{problems:#?}");
    }

    #[test]
    fn wheels_take_links_from_teeth_or_their_sprocket() {
        let cat = FlexCatalogue::load(&data_dir()).unwrap();
        let chain = cat.get("technic_chain").unwrap();
        let tread = cat.get("tread_5w").unwrap();
        let gear = |teeth, kind| FeatureR::Gear {
            id: "g".into(),
            teeth,
            kind,
            center: DVec3::ZERO,
            axis: DVec3::Z,
            pitch_radius: 1.25 * f64::from(teeth),
            face_width: 8.0,
            ref_dir: DVec3::X,
            tooth_phase_deg: 0.0,
        };
        assert_eq!(chain.links_per_rev(&gear(24, GearKind::Spur)), Some(12));
        assert_eq!(chain.links_per_rev(&gear(12, GearKind::DoubleBevel)), Some(6));
        assert_eq!(chain.links_per_rev(&gear(20, GearKind::Bevel)), None);
        assert_eq!(chain.links_per_rev(&gear(15, GearKind::Spur)), None);
        assert_eq!(tread.links_per_rev(&gear(24, GearKind::Spur)), None, "treads don't run on gears");
        let sprocket = FeatureR::Sprocket {
            id: "s".into(),
            family: "tread_5w".into(),
            links_per_rev: 6,
            center: DVec3::ZERO,
            axis: DVec3::Z,
            width: 13.0,
        };
        assert_eq!(tread.links_per_rev(&sprocket), Some(6));
        assert_eq!(chain.links_per_rev(&sprocket), None);
        // 57520's six links sit on r 30; a 16T gear's eight chain links on r 20.9.
        assert!((tread.pin_circle_radius(6) - 30.0).abs() < 1e-9);
        assert!((chain.pin_circle_radius(8) - 20.9).abs() < 0.01);
    }

    #[test]
    fn a_centred_row_sits_in_the_middle_and_a_stretch_is_cut_in_pieces() {
        let cat = FlexCatalogue::load(&data_dir()).unwrap();
        let string = cat.get("string_end_studs").unwrap().path.as_ref().unwrap();
        // 21L: 65 pieces from 8 to 392, between studs at 0 and 400.
        let p = string.pieces(400.0, f64::INFINITY);
        let body: Vec<f64> = p.iter().filter(|x| x.file == "71149k02.dat").map(|x| x.s).collect();
        assert_eq!((body.len(), body[0], body[64]), (65, 8.0, 392.0));
        assert_eq!(p.iter().filter(|x| x.file == "71149k01.dat").map(|x| x.s).collect::<Vec<_>>(), [0.0, 400.0]);
        let tube = cat.get("pneumatic_tube").unwrap().path.as_ref().unwrap();
        let segs: Vec<_> = tube.pieces(30.0, 4.0).into_iter().filter(|x| x.file == "71533k03.dat").collect();
        assert_eq!(segs.len(), 8);
        let total: f64 = segs.iter().map(|x| x.local.matrix3.y_axis.length()).sum();
        assert!((total - 30.0).abs() < 1e-9, "{total}");
        assert_eq!(tube.longest(), 1600.0);
        assert_eq!(cat.get("hose_rigid_3mm").unwrap().path.as_ref().unwrap().longest(), 640.0);
    }

    #[test]
    fn the_check_reports_bad_path_families_and_missing_donors() {
        let mut cat = FlexCatalogue::load(&data_dir()).unwrap();
        let store = PartDataStore::load(&data_dir());
        let at = |cat: &FlexCatalogue, id: &str| cat.families.iter().position(|f| f.id == id).unwrap();
        let ribbed = at(&cat, "technic_ribbed_hose");
        cat.families[ribbed].path.as_mut().unwrap().parts[0].length = 33.0;
        let axle = at(&cat, "technic_axle_flexible");
        cat.families[axle].path.as_mut().unwrap().max_cut = Some(500.0);
        let string = at(&cat, "string_end_studs");
        cat.families[string].path = None;
        let problems = check(&cat, &store);
        assert!(problems.iter().any(|p| p.contains("72504 is not whole 6.25 LDU pieces")), "{problems:#?}");
        assert!(problems.iter().any(|p| p.contains("technic_axle_flexible: max_cut is for cut families")), "{problems:#?}");
        assert!(problems.iter().any(|p| p.contains("string_end_studs: a path family, and only one, has `path`")), "{problems:#?}");
        assert!(check_donors(&cat, &data_dir()).is_empty());
        let rigid = at(&cat, "hose_rigid_3mm");
        cat.families[rigid].path.as_mut().unwrap().start[0].file = "kb-missing.dat".into();
        assert_eq!(check_donors(&cat, &data_dir()), ["hose_rigid_3mm: donor kb-missing.dat is not in data/donors"]);
    }

    #[test]
    fn cylinder_primitives_are_recognised() {
        for f in ["4-4cylo.dat", "1-4cyli.dat", "48\\4-4cyli.dat", "p/4-4CYLC.DAT", "2-4cylo.dat"] {
            assert!(is_cylinder(f), "{f}");
        }
        for f in ["4-4edge.dat", "axlehole.dat", "s\\3711s01.dat", "4-4disc.dat", "cyl.dat"] {
            assert!(!is_cylinder(f), "{f}");
        }
    }
}
