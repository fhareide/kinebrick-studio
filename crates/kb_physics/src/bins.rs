//! Finding a module's input bin (GBC standard, plan p7a-balls §2 *Finding the bins*).
//!
//! A top-down height map of the frame, then a search for open basins of about the standard
//! opening (8 × 8 studs, a stud of play either way) with walls on all four sides. Of the bins
//! found, the leftmost (−X: LDraw models face −Z) is the input; a second bin to its right, in
//! line, is the next module's input and so the sink. Without one, a standard bin is placed in line
//! to the right of the model.

use crate::BodyMesh;
use crate::setup::{BallSetup, GbcStandard, SetupOrigin, Source, Zone};

/// Height map cell (LDU): half a stud, so a one-stud wall shows.
pub const CELL: f64 = 10.0;
const STUD: f64 = 20.0;
const BRICK: f64 = 24.0;
/// Walls must stand at least this far above the bin floor (LDU). Input bins often have a raised,
/// sloped floor, so this is well under the standard's 10 bricks.
const MIN_DEPTH: f64 = 1.5 * BRICK;

/// The highest surface over a grid of columns, seen from above (heights up, `−y`, in LDU).
#[derive(Debug, Clone)]
pub struct HeightMap {
    /// Model X and Z of cell (0, 0)'s low corner.
    pub x0: f64,
    pub z0: f64,
    pub nx: usize,
    pub nz: usize,
    /// Per cell (`ix + iz × nx`): the top height, `NaN` where there is nothing.
    pub top: Vec<f64>,
}

impl HeightMap {
    /// Rasterizes `mesh` (model LDU): each triangle at every cell centre it covers, and each vertex
    /// in its cell (so walls seen edge-on still count).
    pub fn new(mesh: &BodyMesh) -> Self {
        let (mut lo, mut hi) = ([f64::MAX; 2], [f64::MIN; 2]);
        for p in &mesh.vertices {
            lo = [lo[0].min(p[0]), lo[1].min(p[2])];
            hi = [hi[0].max(p[0]), hi[1].max(p[2])];
        }
        if lo[0] > hi[0] {
            return Self { x0: 0.0, z0: 0.0, nx: 0, nz: 0, top: Vec::new() };
        }
        let (x0, z0) = ((lo[0] / CELL).floor() * CELL, (lo[1] / CELL).floor() * CELL);
        let nx = ((hi[0] - x0) / CELL).floor() as usize + 1;
        let nz = ((hi[1] - z0) / CELL).floor() as usize + 1;
        let mut top = vec![f64::NAN; nx * nz];
        let mut put = |ix: usize, iz: usize, h: f64| {
            let t = &mut top[ix + iz * nx];
            if t.is_nan() || h > *t {
                *t = h;
            }
        };
        let cell_of = |x: f64, z: f64| {
            (((x - x0) / CELL).floor().clamp(0.0, (nx - 1) as f64) as usize, ((z - z0) / CELL).floor().clamp(0.0, (nz - 1) as f64) as usize)
        };
        for p in &mesh.vertices {
            let (ix, iz) = cell_of(p[0], p[2]);
            put(ix, iz, -p[1]);
        }
        for t in &mesh.indices {
            let [a, b, c] = t.map(|i| mesh.vertices[i as usize]);
            let det = (b[0] - a[0]) * (c[2] - a[2]) - (c[0] - a[0]) * (b[2] - a[2]);
            if det.abs() < 1e-9 {
                continue;
            }
            let (ix0, iz0) = cell_of(a[0].min(b[0]).min(c[0]), a[2].min(b[2]).min(c[2]));
            let (ix1, iz1) = cell_of(a[0].max(b[0]).max(c[0]), a[2].max(b[2]).max(c[2]));
            for iz in iz0..=iz1 {
                for ix in ix0..=ix1 {
                    let (x, z) = (x0 + (ix as f64 + 0.5) * CELL, z0 + (iz as f64 + 0.5) * CELL);
                    let u = ((x - a[0]) * (c[2] - a[2]) - (c[0] - a[0]) * (z - a[2])) / det;
                    let v = ((b[0] - a[0]) * (z - a[2]) - (x - a[0]) * (b[2] - a[2])) / det;
                    if u >= -1e-9 && v >= -1e-9 && u + v <= 1.0 + 1e-9 {
                        put(ix, iz, -(a[1] + u * (b[1] - a[1]) + v * (c[1] - a[1])));
                    }
                }
            }
        }
        Self { x0, z0, nx, nz, top }
    }

    pub fn at(&self, ix: usize, iz: usize) -> f64 {
        self.top[ix + iz * self.nx]
    }

    /// Which of this map's cells `mesh` covers, seen from above (its vertices and its triangles'
    /// cell centres, as [`HeightMap::new`] puts them).
    pub fn covered_by(&self, mesh: &BodyMesh) -> Vec<bool> {
        let mut out = vec![false; self.nx * self.nz];
        if self.nx == 0 {
            return out;
        }
        let other = HeightMap::new(mesh);
        for iz in 0..other.nz {
            for ix in 0..other.nx {
                if other.at(ix, iz).is_nan() {
                    continue;
                }
                let (x, z) = (other.x0 + (ix as f64 + 0.5) * CELL, other.z0 + (iz as f64 + 0.5) * CELL);
                let (jx, jz) = (((x - self.x0) / CELL).floor(), ((z - self.z0) / CELL).floor());
                if jx >= 0.0 && jz >= 0.0 && (jx as usize) < self.nx && (jz as usize) < self.nz {
                    out[jx as usize + jz as usize * self.nx] = true;
                }
            }
        }
        out
    }
}

/// A bin found in the frame.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Bin {
    /// The opening (model X and Z, LDU).
    pub lo: [f64; 2],
    pub hi: [f64; 2],
    /// Model Y of the floor (its mean) and of the lowest wall top (LDraw: −Y is up).
    pub floor_y: f64,
    pub rim_y: f64,
    /// Share of the opening with no part under it: the table is the floor there. A bin that is
    /// all table is a stand-in for the next module's input.
    pub open_floor: f64,
}

impl Bin {
    pub fn center(&self) -> [f64; 2] {
        [(self.lo[0] + self.hi[0]) * 0.5, (self.lo[1] + self.hi[1]) * 0.5]
    }

    /// Wall height over the floor (LDU).
    pub fn depth(&self) -> f64 {
        self.floor_y - self.rim_y
    }

    /// The bin's inside, from the floor up to a ball above the rim.
    pub fn zone(&self, ball_radius: f64) -> Zone {
        Zone { lo: [self.lo[0], self.rim_y - 2.0 * ball_radius, self.lo[1]], hi: [self.hi[0], self.floor_y + ball_radius, self.hi[1]] }
    }
}

/// Summed-area tables of the floor heights, of the cells with a part, and of the cells moving
/// parts pass over.
struct Sums {
    nx: usize,
    h: Vec<f64>,
    n: Vec<f64>,
    busy: Vec<f64>,
}

impl Sums {
    /// Empty cells count as the table (height `table`).
    fn new(m: &HeightMap, table: f64, busy: Option<&[bool]>) -> Self {
        let w = m.nx + 1;
        let mut h = vec![0.0; w * (m.nz + 1)];
        let mut n = vec![0.0; w * (m.nz + 1)];
        let mut b = vec![0.0; w * (m.nz + 1)];
        for iz in 0..m.nz {
            for ix in 0..m.nx {
                let t = m.at(ix, iz);
                let (dh, dn) = if t.is_nan() { (table, 0.0) } else { (t, 1.0) };
                let db = if busy.is_some_and(|v| v[ix + iz * m.nx]) { 1.0 } else { 0.0 };
                let i = (ix + 1) + (iz + 1) * w;
                h[i] = dh + h[i - 1] + h[i - w] - h[i - w - 1];
                n[i] = dn + n[i - 1] + n[i - w] - n[i - w - 1];
                b[i] = db + b[i - 1] + b[i - w] - b[i - w - 1];
            }
        }
        Self { nx: w, h, n, busy: b }
    }

    /// (sum of heights, cells with a part, cells moving parts cover) over cells `ix0..ix1`,
    /// `iz0..iz1`.
    fn rect(&self, ix0: usize, iz0: usize, ix1: usize, iz1: usize) -> (f64, f64, f64) {
        let w = self.nx;
        let f = |v: &[f64]| v[ix1 + iz1 * w] - v[ix0 + iz1 * w] - v[ix1 + iz0 * w] + v[ix0 + iz0 * w];
        (f(&self.h), f(&self.n), f(&self.busy))
    }
}

/// An opening mostly filled by moving parts (a lift's pit, the stairs) is not a bin.
const MAX_BUSY: f64 = 0.5;
/// Openings may be this many studs longer than the standard's (raised, sloped input bins often
/// are).
const LONGER_STUDS: usize = 3;

/// Finds bins in the frame mesh (model LDU), best first. The table is at the mesh's lowest point.
pub fn find_bins(frame: &BodyMesh, std: &GbcStandard) -> Vec<Bin> {
    let table_y = frame.vertices.iter().fold(f64::MIN, |a, p| a.max(p[1]));
    find_bins_in(&HeightMap::new(frame), std, table_y, None)
}

/// Finds bins in a height map; `table_y` is the model Y of the table the model stands on, `busy`
/// the cells moving parts cover ([`HeightMap::covered_by`]).
pub fn find_bins_in(m: &HeightMap, std: &GbcStandard, table_y: f64, busy: Option<&[bool]>) -> Vec<Bin> {
    let open = (std.bin_opening_studs * STUD / CELL).round() as usize;
    let play = (STUD / CELL).round() as usize;
    let band = play; // a wall a stud thick
    let sums = Sums::new(m, -table_y, busy);
    // (score, ix, iz, sx, sz, floor, rim, open floor share)
    type Candidate = (f64, usize, usize, usize, usize, f64, f64, f64);
    let mut found: Vec<Candidate> = Vec::new();
    let mut side = Vec::with_capacity(64);
    // Sizes a stud apart: the band takes the highest of two cells, so a wall is not missed.
    let sizes: Vec<usize> = (open.saturating_sub(play)..=open + LONGER_STUDS * play).step_by(play).collect();
    for &sx in &sizes {
        for &sz in &sizes {
            // Long one way only, and no more than the standard's play the other.
            if sx.min(sz) > open + play || m.nx < sx + 2 * band || m.nz < sz + 2 * band {
                continue;
            }
            for iz in band..=m.nz - sz - band {
                for ix in band..=m.nx - sx - band {
                    let (hs, n, b) = sums.rect(ix, iz, ix + sx, iz + sz);
                    let cells = (sx * sz) as f64;
                    if b > MAX_BUSY * cells {
                        continue;
                    }
                    let floor = hs / cells;
                    // Each side: per position along it, the highest cell across the band; the
                    // side's height is its lower quartile (an exit hole or a gap may be lower).
                    let mut rim = f64::MAX;
                    for s in 0..4 {
                        side.clear();
                        let len = if s < 2 { sx } else { sz };
                        for k in 0..len {
                            let mut best = f64::NAN;
                            for d in 0..band {
                                let (cx, cz) = match s {
                                    0 => (ix + k, iz - 1 - d),
                                    1 => (ix + k, iz + sz + d),
                                    2 => (ix - 1 - d, iz + k),
                                    _ => (ix + sx + d, iz + k),
                                };
                                let t = m.at(cx, cz);
                                if best.is_nan() || t > best {
                                    best = t;
                                }
                            }
                            side.push(if best.is_nan() { -table_y } else { best });
                        }
                        side.sort_by(f64::total_cmp);
                        rim = rim.min(side[side.len() / 4]);
                        if rim - floor < MIN_DEPTH {
                            break;
                        }
                    }
                    let depth = rim - floor;
                    if depth >= MIN_DEPTH {
                        // Prefer deep bins of the standard size.
                        let off = (sx.abs_diff(open) + sz.abs_diff(open)) as f64;
                        let score = depth.min(std.bin_height_bricks * BRICK) - off * 2.0;
                        found.push((score, ix, iz, sx, sz, floor, rim, 1.0 - n / cells));
                    }
                }
            }
        }
    }
    found.sort_by(|a, b| b.0.total_cmp(&a.0));
    let mut bins: Vec<Bin> = Vec::new();
    for (_, ix, iz, sx, sz, floor, rim, open_floor) in found {
        let lo = [m.x0 + ix as f64 * CELL, m.z0 + iz as f64 * CELL];
        let hi = [lo[0] + sx as f64 * CELL, lo[1] + sz as f64 * CELL];
        let c = [(lo[0] + hi[0]) * 0.5, (lo[1] + hi[1]) * 0.5];
        // One bin per place: skip any whose centre falls in a better one (or the other way).
        if bins.iter().any(|b| {
            let bc = b.center();
            (c[0] > b.lo[0] && c[0] < b.hi[0] && c[1] > b.lo[1] && c[1] < b.hi[1])
                || (bc[0] > lo[0] && bc[0] < hi[0] && bc[1] > lo[1] && bc[1] < hi[1])
        }) {
            continue;
        }
        bins.push(Bin { lo, hi, floor_y: -floor, rim_y: -rim, open_floor });
        if bins.len() == 8 {
            break;
        }
    }
    bins
}

/// The input and the sink among the bins found, as indices.
///
/// Two bins in line (one bin apart or more along X or Z, within half a bin across) are a module's
/// input and the next module's input. Along X the standard decides: the input is on the left
/// (−X). Along Z (a model turned a quarter turn) the input is the one with a floor of its own; the
/// other, standing on the table, is a stand-in for the next module. With no such pair, the input is
/// the leftmost bin and there is no sink bin.
pub fn input_and_sink(bins: &[Bin], std: &GbcStandard) -> Option<(usize, Option<usize>)> {
    let outside = std.bin_outside_studs * STUD;
    let mut best: Option<(f64, usize, usize)> = None;
    for (i, a) in bins.iter().enumerate() {
        for (j, b) in bins.iter().enumerate().skip(i + 1) {
            let (ca, cb) = (a.center(), b.center());
            let (dx, dz) = ((cb[0] - ca[0]).abs(), (cb[1] - ca[1]).abs());
            let along_x = dx >= outside * 0.75 && dz <= outside * 0.5;
            let along_z = dz >= outside * 0.75 && dx <= outside * 0.5;
            let pair = if along_x {
                if ca[0] < cb[0] { (i, j) } else { (j, i) }
            } else if along_z {
                if a.open_floor <= b.open_floor { (i, j) } else { (j, i) }
            } else {
                continue;
            };
            // The deepest pair wins (bins are sorted best first, so ties keep the earlier pair).
            let score = a.depth().min(b.depth());
            if best.is_none_or(|(s, _, _)| score > s) {
                best = Some((score, pair.0, pair.1));
            }
        }
    }
    if let Some((_, i, s)) = best {
        return Some((i, Some(s)));
    }
    let left = bins.iter().enumerate().min_by(|a, b| a.1.center()[0].total_cmp(&b.1.center()[0]))?.0;
    Some((left, None))
}

/// The standard setup from the bins found ([`input_and_sink`]): balls drop into the input; the
/// sink is the paired bin, or else a standard bin placed in line right of `model_hi_x`.
/// `model_bottom_y` is the model's lowest point (largest Y). `None` without a bin.
pub fn standard_setup(bins: &[Bin], std: &GbcStandard, model_hi_x: f64, model_bottom_y: f64, ball_radius: f64) -> Option<BallSetup> {
    let (i, sink) = input_and_sink(bins, std)?;
    let input = bins[i];
    let sink = sink.map(|s| bins[s].zone(ball_radius));
    Some(bin_setup(&input, sink, std, input.center()[1], model_hi_x, model_bottom_y, ball_radius))
}

/// Balls poured into `input`; the sink given, or a standard bin on the table right of the model
/// in line with `line_z`.
fn bin_setup(
    input: &Bin,
    sink: Option<Zone>,
    std: &GbcStandard,
    line_z: f64,
    model_hi_x: f64,
    model_bottom_y: f64,
    ball_radius: f64,
) -> BallSetup {
    let c = input.center();
    let sink = sink.unwrap_or_else(|| placed_sink(std, line_z, model_hi_x, model_bottom_y));
    let half = (input.hi[0] - input.lo[0]).min(input.hi[1] - input.lo[1]) * 0.5;
    let source = Source {
        at: [c[0], input.rim_y - 2.0 * ball_radius, c[1]],
        spread: (half - ball_radius - 4.0).max(0.0),
        rate: std.balls_per_second,
        count: None,
        batch: None,
    };
    BallSetup { sources: vec![source], sinks: vec![sink], bins: vec![input.zone(ball_radius)], origin: SetupOrigin::Detected, bin: None }
}

/// A standard bin's floor: two plates.
const BIN_FLOOR: f64 = 16.0;

/// The size of a standard bin's inside (X, Y, Z; LDU): the size a sink is made with.
pub fn standard_sink_size(std: &GbcStandard) -> [f64; 3] {
    let open = std.bin_opening_studs * STUD;
    [open, std.bin_height_bricks * BRICK - BIN_FLOOR, open]
}

/// The inside of a standard bin standing on the table right of the model, its middle at `z`.
fn placed_sink(std: &GbcStandard, z: f64, model_hi_x: f64, model_bottom_y: f64) -> Zone {
    let [w, h, d] = standard_sink_size(std);
    let x = model_hi_x + (std.bin_outside_studs * STUD - w) * 0.5;
    let floor = model_bottom_y - BIN_FLOOR;
    Zone { lo: [x, floor - h, z - d * 0.5], hi: [x + w, floor, z + d * 0.5] }
}

impl HeightMap {
    /// Where a ray (model LDU) first meets the top surfaces, or the table (`table_y`) where there
    /// is nothing. Marches in steps of a quarter cell.
    pub fn raycast(&self, origin: [f64; 3], dir: [f64; 3], table_y: f64) -> Option<[f64; 3]> {
        let len = (dir[0] * dir[0] + dir[1] * dir[1] + dir[2] * dir[2]).sqrt();
        if len < 1e-12 || self.nx == 0 {
            return None;
        }
        let d = dir.map(|x| x / len);
        // Only the part of the ray over the map matters: clip it to the map's X/Z extent.
        let (lo, hi) = ([self.x0, self.z0], [self.x0 + self.nx as f64 * CELL, self.z0 + self.nz as f64 * CELL]);
        let (mut t0, mut t1) = (0.0f64, f64::MAX);
        for (k, a) in [(0, 0), (2, 1)] {
            if d[k].abs() < 1e-12 {
                if origin[k] < lo[a] || origin[k] > hi[a] {
                    return None;
                }
                continue;
            }
            let (ta, tb) = ((lo[a] - origin[k]) / d[k], (hi[a] - origin[k]) / d[k]);
            t0 = t0.max(ta.min(tb));
            t1 = t1.min(ta.max(tb));
        }
        if t0 > t1 {
            return None;
        }
        let step = CELL * 0.25;
        let mut t = t0;
        while t <= t1 {
            let p = [origin[0] + d[0] * t, origin[1] + d[1] * t, origin[2] + d[2] * t];
            let ix = (((p[0] - self.x0) / CELL).floor().max(0.0) as usize).min(self.nx - 1);
            let iz = (((p[2] - self.z0) / CELL).floor().max(0.0) as usize).min(self.nz - 1);
            let top = self.at(ix, iz);
            let surface_y = if top.is_nan() { table_y } else { -top };
            // −Y is up: at or below the surface once y reaches it.
            if p[1] >= surface_y {
                return Some([p[0], surface_y, p[2]]);
            }
            t += step;
        }
        None
    }
}

/// The setup for balls poured where the user clicked (`at`, on the frame's surface, model LDU).
/// Inside a bin found: that bin is the input. Elsewhere: balls drop just above that spot, spread
/// over a ball's width. The sink is a found bin in line with the input (one bin apart or more
/// along X or Z; the deepest), else a standard bin placed right of the model.
pub fn setup_at(bins: &[Bin], at: [f64; 3], std: &GbcStandard, model_hi_x: f64, model_bottom_y: f64, ball_radius: f64) -> BallSetup {
    let outside = std.bin_outside_studs * STUD;
    let chosen = bins.iter().position(|b| at[0] >= b.lo[0] && at[0] <= b.hi[0] && at[2] >= b.lo[1] && at[2] <= b.hi[1]);
    let c = chosen.map_or([at[0], at[2]], |i| bins[i].center());
    let sink = bins
        .iter()
        .enumerate()
        .filter(|(j, b)| {
            let bc = b.center();
            let (dx, dz) = ((bc[0] - c[0]).abs(), (bc[1] - c[1]).abs());
            Some(*j) != chosen && ((dx >= outside * 0.75 && dz <= outside * 0.5) || (dz >= outside * 0.75 && dx <= outside * 0.5))
        })
        .max_by(|a, b| a.1.depth().total_cmp(&b.1.depth()))
        .map(|(_, b)| b.zone(ball_radius));
    if let Some(i) = chosen {
        return BallSetup { origin: SetupOrigin::Sidecar, ..bin_setup(&bins[i], sink, std, c[1], model_hi_x, model_bottom_y, ball_radius) };
    }
    let sink = sink.unwrap_or_else(|| placed_sink(std, at[2], model_hi_x, model_bottom_y));
    let source =
        Source { at: [at[0], at[1] - 4.0 * ball_radius, at[2]], spread: ball_radius, rate: std.balls_per_second, count: None, batch: None };
    // Balls wait around the spot without counting as jammed.
    let wait = Zone::around([at[0], at[1] - 3.0 * ball_radius, at[2]], [8.0 * ball_radius, 8.0 * ball_radius, 8.0 * ball_radius]);
    BallSetup { sources: vec![source], sinks: vec![sink], bins: vec![wait], origin: SetupOrigin::Sidecar, bin: None }
}
