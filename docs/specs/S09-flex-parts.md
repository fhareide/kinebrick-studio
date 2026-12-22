# S09 — Flexible parts (`kb_flex`)

## Purpose

Chains, treads, rubber bands, strings, hoses, cables, and springs/shock absorbers, **all simulated
in v1** (decision D12). Flex parts must:

1. be authored as editable paths in the editor;
2. take part in the mechanism: chains drive sprockets, bands slip, strings wind on drums, and cable
   paths create electrical wires;
3. save as plain LDraw, using generated fallback geometry plus `!KINEBRICK` control metas.

## Ideas borrowed

From LDCad ([research/ldcad.md](../research/ldcad.md) §3):

- paths made of **control points**: bezier points, plus **wrap circles** that represent a pulley or
  sprocket;
- two skin modes: **rigid links placed at a fixed pitch** (chains, treads), or a **deformed donor
  segment** (hoses, bands);
- caps at the ends;
- generated fallback geometry that other tools can display.

Additions of ours: **physics behind the path**, wrap circles found automatically from sprocket and
pulley features, link-count validation, and two-way coupling with the mechanism.

## 1. Data

`data/flex.ron` holds the flex families:

```rust
pub struct FlexFamily {
    pub id: SmolStr,              // "technic_chain", "tread_small", "tread_large", "band_xs".."band_xl",
                                  // "string", "string_studs", "pneumatic_hose", "flex_axle", "pf_cable", "pup_cable", ...
    pub kind: FlexKind,           // Chain | Tread | Band | String | Hose | Cable | FlexAxle
    pub link_part: Option<PartName>,  // donor for rigid links (chain link, tread link)
    pub segment_part: Option<PartName>, // donor for deformed skins
    pub pitch_ldu: Option<f64>,   // link pitch (measured from part geometry at authoring; must agree with sprocket tooth pitch)
    pub engages: Vec<SmolStr>,    // which Sprocket/Pulley chain_family values it engages
    pub rest_length_mm: Option<f64>, // bands: unstretched loop length per size
    pub stiffness: FlexStiffness, // stretch / bend / twist compliance (XPBD α), damping
    pub mass_per_mm_g: f64,
    pub caps: Vec<CapDef>,        // end fittings (hose ends, cable plugs)
}
```

The path instance is stored in the document and serialized as `!KINEBRICK FLEX` (S13):

```rust
pub struct FlexPath {
    pub id: FlexId, pub family: SmolStr, pub looped: bool,
    pub points: Vec<PathPoint>,          // Bezier{pose, in_len, out_len, roll} | Wrap{feature: FeatRef /* sprocket/pulley */, side: Cw|Ccw} | Anchor{part: PartId, conn: ConnId}
    pub mode: FlexSimMode,               // Kinematic | Dynamic (per path, default by kind)
    pub length_override: Option<f64>,
}
```

**Wrap points reference features, not poses.** When a gear moves, the path follows it.

## 2. Path geometry

- Wrap circles become circles in the plane of the sprocket. Their radius is the pitch radius, or the
  groove radius for pulleys.
- The loop is solved as **tangent segments between consecutive circles**: external or internal
  tangents, picked from each point's Cw/Ccw side. Arcs follow each circle. Bezier points insert
  free curve segments, as G1-continuous splines.
- Non-planar paths are allowed for strings and hoses. Chains and treads require a common plane; a
  diagnostic is raised if the sprocket planes diverge by more than 2°.
- **Length:** the analytic sum of segments and arcs.
  - For chains and treads, the **link count** is `round(L / pitch)`, and the residual must be below
    10% of the pitch. Otherwise it is flagged "won't close: add or remove a link, or move a sprocket
    by X LDU".
  - The editor offers "fix tension": slide the selected sprocket along a chosen axis until the
    length gives an integer link count.

## 3. Simulation modes

### 3.1 Chains and treads

| Mode | When | Model |
|---|---|---|
| **Kinematic-taut** (default) | Path closed around ≥ 2 wrap circles, no slack | A chain coupling in S05 (§4 there): all engaged sprockets turn at `T_i θ_i` equal. The chain coordinate `s = r θ` positions every link along the path. Attachments (lifter cups, tread plates with arms) become kinematic bodies in S08, at the pose `path(s + offset)` |
| **Dynamic** | Slack paths, chains hanging loose, user opt-in | XPBD chain: each link is a rigid segment, with distance constraints between pins and bending limits. Sprocket engagement constraints act when a pin lies within the tooth zone (snap to the nearest tooth slot along the arc). Driven sprockets apply impulses. Tension is reported back to S06 as a sprocket torque |

Load feedback in kinematic-taut mode: the forces on attachments, from ball contacts, are projected
onto the path tangent. The result is a chain tension, which becomes a torque on the driving sprocket
(as `τ_ext`).

### 3.2 Rubber bands (and belts)

- **XPBD loop**, about 2 particles per mm of circumference, capped at 400. Stretch compliance comes
  from the band's size data. Rest length comes from the size, so a band placed around 2 pulleys is
  pre-tensioned.
- Pulley contact: particles are constrained to the groove circle while they are wrapped (an
  unilateral radial constraint). **Friction with capstan behaviour:** the band moves with the pulley
  surface unless the tension ratio exceeds `e^{μ φ}`, in which case it slips.
- Coupling to the mechanism: each pulley gets a torque `(T_tight − T_slack) · r` as `τ_ext`. The
  pulley's velocity drives the band surface. This makes slip automatic: an overloaded output pulley
  slows down while the motor keeps spinning.
- A kinematic shortcut is used when no slip occurs, for speed: if the band has been non-slipping for
  1 s and the tensions are steady, switch to a belt coupling in S05 and keep monitoring. Switch back
  when the tension-ratio test fails.

### 3.3 Strings

- An XPBD rope with distance constraints (near-inextensible, slight compliance) and bending ≈ 0.
- **Anchors** on parts (string with end studs, or tied to holes) attach the rope to a body, via a
  two-way XPBD attachment that turns into a wrench on the body for S06.
- **Winch drums:** wrapping onto a drum is modelled as length transfer. The spooled length changes
  by `r_drum · Δθ`, and the free rope's first particle sits on the drum tangent point. The rope does
  not tangle in v1.
- Rope contact with frame parts (pulley wheels, guides): rope particles collide with nearby
  wrap-circle features only (analytic cylinders). They do not collide with arbitrary meshes in v1.
  Arbitrary contact is a stretch goal, via a parry point-vs-trimesh query.

### 3.4 Hoses, cables, flex axles

- **XPBD rod** (Cosserat-lite): stretch, bend and twist constraints between oriented segments. The
  ends are anchored to connectors (pneumatic ports, PF plugs, flex axle ends), both position and
  orientation.
- Hoses and cables are **one-way** by default: they follow the mechanism, and do not push back.
  Flex axles can transmit rotation as a torsion-rod coupling: `θ_out = θ_in` if the twist
  compliance is low enough, otherwise a lag spring.
- Cables with `PowerPort` anchors at both ends create electrical wires (S07 §4).

### 3.5 Springs and shock absorbers

The mechanical behaviour lives in S06 §7. Here, only the **visual coil** is regenerated: a helix
whose winding count, wire and coil diameters come from data, and whose proportional sections stretch
between the two end frames. Regeneration happens only when the length changes by more than 0.1 LDU.

## 4. Rendering

- Rigid links are instanced at their computed poses (S11 instancing), roughly 1–5k links per GBC
  module.
- Deformed skins: the CPU builds a sweep mesh along the solved centreline each frame for dynamic
  paths, and on change for static ones. The vertex buffer is updated in place. Cap parts are
  instanced at the ends.

## 5. Fallback geometry in files

On save, each flex path writes this:

```
0 !KINEBRICK FLEX BEGIN id=f3 family=technic_chain looped=true mode=kinematic
0 !KINEBRICK FLEX POINT wrap=p12:spr1 side=cw
0 !KINEBRICK FLEX POINT wrap=p40:spr1 side=cw
0 !KINEBRICK GENERATED BEGIN by=kb-flex hash=9c1e…   (do not edit)
1 0 x y z a b c d e f g h i 3711.dat
... one type-1 line per link at the saved pose
0 !KINEBRICK GENERATED END
0 !KINEBRICK FLEX END
```

- Other tools render the links normally.
- On load, the generated block is discarded and rebuilt from the control data. If its hash doesn't
  match the regenerated output, keep the user's lines as plain parts and show a warning.

**Import:** LDCad `PATH_*` content and LSynth constraints are read from their metas as **hints**,
converted to `FlexPath` when the donor maps to a known family. Otherwise the generated geometry is
kept as plain parts.

## 6. API

```rust
pub struct FlexWorld { paths: Vec<FlexSim>, /* particles, rods, chains */ }
impl FlexWorld {
    pub fn build(doc: &Model, graph: &ConnectivityGraph, fams: &FlexCatalogue) -> (Self, Vec<Coupling>, Vec<Diagnostic>);
    pub fn step(&mut self, body_poses: &[Pose], body_vel: &[Twist], dt: f64, out: &mut FlexReport); // wrenches + slip state
    pub fn geometry(&self, out: &mut FlexGeometry);   // link poses + deformed vertex streams for S11
    pub fn validate(&self) -> Vec<Diagnostic>;        // lengths, link counts, plane alignment
}
```

## Performance budget (per 240 Hz step)

| Item | Budget |
|---|---|
| Kinematic chain with 200 links | < 10 µs (pose evaluation only) |
| Rubber band, 300 particles, 10 XPBD iterations | < 60 µs |
| String, 200 particles | < 40 µs |
| Hose/cable rod, 60 segments | < 30 µs |

## Tests

- Chain ratio: 8T to 24T via chain gives a 3:1 ratio, same direction.
- Link-count validation: a known-good layout passes; moving a sprocket by 3 LDU flags it.
- Band slip: hold the output pulley and the motor-side pulley keeps turning, with the band slipping
  on the lower-wrap pulley first.
- Winch: lifting a 50 g weight on a 5 mm drum gives the expected torque on the drum axle, ±3%.
- Round-trip: save, then load, gives identical control data, and the generated geometry hash
  matches.
