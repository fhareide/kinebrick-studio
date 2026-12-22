# S03 — Part metadata: connectors + mechanics (`kb_partdata`)

## Purpose

LDraw describes shape only. This crate defines, loads and validates **our own overlay data**: where
a part connects, how, and what it does mechanically. That covers gears, motor outputs, turntables,
clutches, differentials, chain sprockets, ball contact and mass.

Decision D10: **auto-detected from primitives + authored by us**. Everything here is written from
scratch. We do not import LDCad's shadow library (CC BY-SA) or Studio data.

## Ideas borrowed (and what we do differently)

| Idea | From | Our take |
|---|---|---|
| Overlay keyed by LDraw filename, merged at load | LDCad shadow library | Same concept, but **typed RON files with a versioned schema**, not free-form bracketed strings |
| Connectors on **primitives**, inherited through type-1 references | LDCad | Same. `connhole.dat`, `axlehole.dat`, `axle.dat`, `stud*.dat` carry most data |
| Cylinder connector = **profile** of (shape, radius, length) sections + gender + caps | LDCad `SNAP_CYL` | Same idea, explicit enums. Matching is computed from profiles (S04 §3) |
| Grid replication, `clear(id)`, `include(ref)`, axis-only scaling | LDCad | Same |
| Group tags to stop wrong pairings | LDCad `group=` | `family` field |
| **Mechanical semantics** (gears, motors, clutches, differentials, ...) | missing in LDCad and Studio | **New**, and the heart of this project |

## 1. File layout

```
data/
  p/connhole.ron          # primitives
  p/axlehole.ron
  p/axle.ron
  parts/3648b.ron         # Technic Gear 24 Tooth
  parts/99499c01.ron      # example motor id; real ids are verified when authoring
  families.ron            # connector family compatibility table
  aliases.ron             # our part-number aliases (e.g. LDraw <-> BrickLink <-> LEGO element ids, if known)
```

The file stem is the LDraw `PartName` without `.dat`. Subfolders mirror LDraw (`p/48/…` is rarely
needed, because inheritance covers it).

## 2. Schema (v1)

```rust
#[derive(Serialize, Deserialize)]
pub struct PartData {
    pub schema: u32,                               // = 1
    pub part: PartName,                            // must match the file stem (validated)
    #[serde(default)] pub clear: ClearSpec,        // None | All | Ids(Vec<ConnId>): drop inherited entries
    #[serde(default)] pub include: Vec<Include>,   // import another file's connectors+features (no geometry)
    #[serde(default)] pub connectors: Vec<Connector>,
    #[serde(default)] pub features: Vec<Feature>,  // mechanical semantics
    #[serde(default)] pub physical: Option<Physical>,
    #[serde(default)] pub collision: Option<CollisionOverride>,
    #[serde(default)] pub hints: Hints,            // bin orientation, default pivot, is_frame_part, mirror_of (left/right twin), ball: bool
    #[serde(default)] pub provenance: Provenance,  // author, date, method: Measured | FromGeometry | FromDescription
}

pub struct Include { pub part: PartName, pub at: Xform, pub grid: Option<Grid> }

pub struct Connector {
    pub id: ConnId,                 // unique within the part *after* resolution; used by clear and by joints
    pub at: Frame,                  // pos (LDU) + orientation; **axis = local +Y** (LDraw down)
    pub grid: Option<Grid>,         // replicate along local X/Y/Z: counts (centered flag) + steps
    pub shape: ConnShape,
    pub family: Option<Family>,     // e.g. "technic", "system", "ball_joint_std", "turntable_60", "pf_connector"
    pub scale: ScalePolicy,         // None | AxisOnly (axles) | Any
    pub mirror: bool,               // default true
}

pub enum ConnShape {
    /// Pins, holes, axles, studs, anti-studs, bars, tubes.
    Cyl { gender: Gender, caps: Caps, profile: Vec<Section>, slide: Slide, centered: bool },
    /// Bar clips: female for round male cylinders of matching radius.
    Clip { radius: f64, length: f64, centered: bool },
    /// Hinge fingers: alternating finger/gap widths along the axis.
    Fingers { seq: Vec<f64>, first: Gender, radius: f64 },
    /// Ball joints, sockets, odd shapes.
    Generic { gender: Gender, bound: Bound, matching: GenericMatch, dof: GenericDof },
}
pub enum Gender { Male, Female }
pub enum Caps { None, Start, End, Both }   // closed ends block passage/insertion
pub struct Section { pub kind: SecKind, pub radius: f64, pub length: f64 }
pub enum SecKind {
    Round,              // free rotation
    Axle,               // + cross, keys rotation
    Square,             // keys at 90° steps
    Flare { at_start: bool },  // chamfer / pin ridge
    Stop,               // a collar that stops insertion (pin collar, axle stop)
}
pub enum Slide { No, Free, Step(f64) }          // may the partner slide along the axis (and in what step)
pub enum Bound { Sphere(f64), Cyl(f64, f64), Box(DVec3) }
pub enum GenericMatch { Size, Family }
pub enum GenericDof { Rigid, Spherical, Revolute }  // ball joint = Spherical
```

### 2.1 Mechanical features

```rust
pub enum Feature {
    Gear(Gear),
    Rack(Rack),
    Worm(Worm),
    Sprocket(Sprocket),            // chain/tread engagement (often the same part as a Gear)
    Pulley(Pulley),                // bands/strings groove
    Turntable(Turntable),          // two-part rotary joint with internal gear teeth
    Clutch(Clutch),                // slip torque (white 24T clutch gear, motor internal clutches)
    Differential(Differential),    // a 3-port planetary relation, or explicit bevel geometry
    Driver(DriverPort),            // motor/actuator output: references S07 catalogue
    PowerPort(PowerPort),          // electrical connector (PF plug, PUp port, 9V contacts)
    Spring(SpringFeat),            // shock absorber: rest length, stiffness, damping, travel
    LinearActuator(LinAct),        // screw ratio, stroke, end clutch torque
    FrictionJoint(FrictionFeat),   // friction pin / friction axle: holding torque
    BallSurface(BallSurface),      // hints for GBC: ball-contact material/roughness
    JointLimit(JointLimitFeat),    // angular/linear limits for hinge-like parts
    Weight(f64),                   // grams: an explicit load, e.g. a counterweight or ball
}

pub struct Gear {
    pub id: FeatId,
    pub at: Frame,                 // axis = gear rotation axis (local +Y), origin = centre of tooth face mid-plane
    pub teeth: u32,
    pub module_mm: f64,            // Technic standard 1.0 → pitch radius = teeth * 1.25 LDU
    pub kind: GearKind,            // Spur | Bevel{cone_half_angle_deg} | DoubleBevel | Crown | Internal | Knob
    pub face_width: f64,           // LDU, along the axis
    pub hub: ConnId,               // which connector the gear rotates with
    pub backlash_deg: f64,         // used for visuals and an optional jitter model; default from kind
}
pub struct Worm { pub id: FeatId, pub at: Frame, pub starts: u32, pub module_mm: f64, pub length: f64,
                  pub lead_angle_deg: f64, pub hub: ConnId, pub efficiency_fwd: f64, pub efficiency_back: f64 }
pub struct Rack { pub id: FeatId, pub at: Frame, pub module_mm: f64, pub length: f64, pub teeth: u32 }
pub struct Sprocket { pub id: FeatId, pub at: Frame, pub teeth: u32, pub chain_family: SmolStr, pub hub: ConnId }
pub struct Pulley { pub id: FeatId, pub at: Frame, pub groove_radius: f64, pub hub: ConnId }
pub struct Clutch { pub id: FeatId, pub between: (ConnId, FeatId), pub slip_torque_ncm: f64 }
pub struct Differential { pub id: FeatId, pub case_hub: ConnId, pub side_a: ConnId, pub side_b: ConnId,
                          pub ring: Option<FeatId> }          // explicit when spider gears are inside the part
pub struct DriverPort { pub id: FeatId, pub motor: MotorModelId, pub output: ConnId, pub housing: ConnId }
pub struct Turntable { pub id: FeatId, pub top: ConnId, pub bottom: ConnId, pub gear: Option<FeatId> }
pub struct Physical { pub mass_g: Option<f64>, pub material: MaterialId, pub com: Option<DVec3> }
```

**The Technic gear rule** (validated): pitch radius `r = teeth × module / 2` mm, which for
module 1.0 is `1.25 × teeth` LDU. Two spur gears mesh at centre distance `(T1+T2)/16` studs
(8T+24T = 2 studs, 12T+20T = 2 studs, 16T+16T = 2 studs). The validator checks every authored gear
against this rule unless `kind` is exempt (worms, knobs, crowns).

## 3. Resolution (per part, cached)

`resolve(part) -> ResolvedPartData`:

1. Walk the part's LDraw type-1 tree (from S01) depth-first. For each referenced file with data, take
   its connectors and features, transformed by the accumulated matrix.
   - Respect `scale` policy. `AxisOnly` connectors accept a Y-scaled matrix and stretch section
     lengths. Any other scaling drops the entry, with a diagnostic.
   - Mirrored matrices (negative determinant) flip the frame handedness. Connectors with
     `mirror: false` are dropped under mirroring.
2. Apply the part's own `clear` (drop inherited entries by id, or all), then `include`, then its own
   `connectors` and `features`.
3. Expand `grid`s into individual connectors with derived ids (`id#i,j,k`).
4. Deduplicate coincident identical connectors (common with primitive stacking): same shape, frame
   within 0.01 LDU and 0.1°.
5. Output: `Vec<ConnectorDef>` in **part space**, `Vec<FeatureDef>`, `Physical`, `CollisionOverride`.
   Store in `cache/<lib-hash>/conn/<part>.rkyv`, keyed by (library hash, data hash).

## 4. Auto-detection (when no data exists)

For parts without a data file that reference known primitives, step 1 covers most connectors. On
top of that, **suggesters** produce *proposals* that the validator and the authoring UI show. They
are never used silently for mechanics:

| Suggester | Heuristic | Output |
|---|---|---|
| Gear teeth | Description regex `Gear (\d+) Tooth`, `(\d+)T`, plus a radial tooth count from geometry (peaks of the radius around the axis) | Proposed `Gear { teeth, kind }` |
| Bevel | Description contains `Bevel`, or tooth tips lie on a cone | `kind: Bevel` |
| Worm | Description `Worm`, a helix detected | `Worm` |
| Motor | Category `Electric` + description `Motor` | Ask which catalogue model |
| Frame part | Studs/holes only, no round-section connectors | `hints.is_frame_part` |

**Rule:** mechanics only run on gear features that are authored, or proposals the author accepted.
The UI marks unaccepted proposals with a badge, and the simulator can use them in "speculative mode"
(off by default).

## 5. Families and compatibility

`families.ron` lists which families may pair, and with what joint behaviour. For example:
`ball_joint_std` with `ball_joint_std` gives `Spherical`. `turntable_60_top` with
`turntable_60_bottom` gives `Revolute`. `pf_plug` with `pf_socket` is electrical only (no mechanical
joint). Connectors with no family pair purely by shape (S04 §3).

## 6. Validation (`cargo xtask validate-data`, and live in the app)

- Schema version, `part` equals the file stem, the part exists in the library index.
- Ids are unique after resolution. `hub` and `between` references resolve.
- Every gear obeys the gear rule (§2.1). Face width > 0. The gear axis is parallel to its hub
  connector's axis (within 0.1°), and its origin lies on that axis.
- The geometry cross-check (`--geometry`) runs four tests:
  - A connector frame lies inside or on the part's mesh hull, within 0.5 LDU.
  - A female cylinder has empty space along its profile (a ray test against the baked mesh).
  - The gear pitch circle lies between the root and tip radii measured from the mesh.
  - The detected tooth count equals the authored count.
- Each data file must state its provenance.
- CI fails on any error. Warnings go into a coverage report.

### 6.1 Generated reports (kept in the repository)

Two generated docs replace any hand-kept list of exceptions. Regenerate both after changing data
or connection rules and read the diff: it shows what the change did.

- `cargo xtask data-report` writes [`docs/part-data.md`](../part-data.md): every data file,
  grouped (shape families in `data/p`; per-part exceptions in `data/parts` by kind), with its
  contents, provenance, note and which benchmark models use it.
- `cargo xtask floating` writes [`docs/floating-parts.md`](../floating-parts.md): per benchmark
  model (`bench/models.txt`), the parts attached to nothing. Groups of up to 10 parts are *loose
  parts*, the to-do list for new data, rules or placement fixes, totalled by part with whether
  it has connector data at all. Larger groups are separate assemblies (modules on baseplates or
  held by connections we cannot see yet), listed apart.

## 7. Authoring mode (in-app)

A dedicated workspace in `kb_app` for writing data fast:

- Load a part. Show its mesh, the inherited connectors (grey) and its own connectors (coloured).
- Gizmos for connector frames. Snap the frame to a mesh feature: circle centre picked from 3
  points, face normal, or edge midpoint.
- A profile editor for cylinder sections, with a live preview of the inserted partner (axle, pin).
- One-click **accept suggestion** (gear teeth, bevel, frame-part).
- A test bench: auto-place a reference partner (axle 3L, pin, 24T gear) at each connector and run S04
  matching to confirm the joint type.
- Writes RON with stable key order and short floats (6 decimals for LDU, 4 for degrees), so diffs
  stay minimal.
- Hot reload: changing a data file re-resolves the affected parts and refreshes any open model.

## As built (P2)

**Schema v1** (`crates/kb_partdata/src/schema.rs`) is a deliberate subset of §2:
- **Connector shapes:** `Cyl` (sections of `Round`/`Axle`, plus caps and friction), `Stud`, `Ball`.
- **Features:** `Gear` and `Worm`.
- **Connector options:** `clear`, `grid` and `scale: AxisOnly`.
- **`gender_by_winding`:** a surface primitive is male facing out and female when drawn inverted.
- **Deferred to later phases:** clips, fingers, racks, sprockets, pulleys, clutches, differentials,
  drivers and power ports.
- **Part name:** comes from the file path (`data/p/peghole.ron` → `peghole.dat`). There is no
  `part` field.

**Resolution** walks the reference tree and tracks `INVERTNEXT` and mirroring for
`gender_by_winding`. Inherited connectors with scaling the source does not allow are dropped and
counted. Then **coaxial cylinder pieces of the same gender are merged**: two `peghole.dat` ends
become one `[R8 2, R6 16, R8 2]` hole, two pin halves become one 40 LDU pin, and an axle-pin
becomes `[Axle 17.5, Round 20]`.

**Primitive data** (`data/p/`, 50 files) is all derived from inspecting the primitives' own
geometry:
- hole ends `peghole*`;
- pin halves `confric*` (friction) and `connect*`;
- axle holes `axlehole`, `axl2hole`, `axl3hole`, `axl4hole`, `axlehol4`, `axlehol5`, and the
  `axlehol0` hint;
- axle surfaces `axlehol8`, `axle`;
- the System studs `stud*`;
- `bush.dat`.

**Gears** (`data/parts/`, 43 files) come from `cargo xtask gen-gears`:
- **Tooth count and kind** come from the description.
- **Axis:** the direction the part is round about, with the tooth-pattern score as a tie-breaker.
- **Pitch radius:** `1.25·T` for spur and double-bevel gears, and tip radius minus 2.4 LDU for
  bevel gears.
- **Face width, ring centre and tooth phase** are measured from the tip vertices.
- **Hub:** a centred axle hole through the full thickness.
- Files marked `provenance: "measured"` are never regenerated. 24014 and 3590 are skipped; 24014
  has hand data (below), 3590 still needs it.

**24014** (12T double bevel with axle extension) has the tooth ring of 32270 about Z (pitch radius
15, face 5.85, tips at 15° + 30°·k from +X) on a round pin hole, not an axle hole. Its connectors
come from the primitives: the `connhole` and a 30 LDU axle along +X from the rim. Two of its twelve
teeth are left out where the axle leaves the rim; it is treated as a full ring. In Akiyuki's Catch
and Spin robots a centre 24014 drives two side 24014s at right angles (bevel, ratio 1). Test:
`a_24014_double_bevel_meshes_like_a_32270`.

**28-tooth turntable** (99009 base, 99010 top, placed on one origin): the top's bore (r27,
y = 6..10) turns on the base's ring (r27, y = 7..10). Its 28 teeth (tips at r36.8, straight for
y = -3..4, bevelled below) mesh like a 28T double bevel (pitch radius 35, centre y = 3.5, face
13). Test: `a_28_tooth_turntable_turns_and_meshes_with_a_gear`. In Catch and Spin each pair of
robot bodies (99010 without a base) is geared together by a 20T between their teeth (60 LDU from
both). In the robots-only MPD, whose motor turns nothing, auto drive now picks that train and
binds at a dead point of the linkage one robot rides on.

**Gears still without data** in the test-pass models (models, part uses):
- 24121 Gear Ring Quarter 11 × 11, 35 teeth (9, 157) and 78442 Quarter 6 × 6, 15 teeth (3, 24).
  These are arcs of a 140T/60T ring, and four rigid quarters would give one ring four coaxial
  gears. They need an arc limit or a ring-assembly rule.
- 32072 Gear 4 Knob (4, 20): needs a `Knob` gear kind (S03 §2.1), not in schema v1.
- 35442/35443 Plate Gear 6T/10T (4, 17; 2, 10), 2855/2856 Turntable Type 1 and 48168/48452
  Type 2 (4 and 1 models), 62821 differential with 28T bevel (1), racks 18942, 87761 and 64781
  (1 each), 42529 sprocket (1), and 3590.

**Coverage** on four of the author's GBC models (77k part instances): 87%. The remaining gaps are
mostly tiles and slopes. They need no connectors of their own, since studs from the part below
probe into them.

**P4S additions.** Female axle holes `axl2hol8`, `axl3hol8` and `axl5hol8` (unit length,
`AxisOnly`). They give the angle connectors 32013–32192 their axle holes; without them a vertical
shaft through a stack of angle connectors looked floating.

**Gender by winding, corrected.** Only `INVERTNEXT` turns a surface inside out. LDraw BFC
compensates a mirrored matrix (negative determinant), so a mirrored axle surface is still a shaft.
32209 (Axle 5.5 with Stop) draws its perimeter mirrored and was read as an axle hole, so its gears
and bushes were attached to nothing.

**Clips and bars.** These use plain `Round` cylinders of radius 4 LDU:
- the clip primitives `clip1` (vertical flag clip) and `clip3` (horizontal U-clip);
- 4081b (light clip plate, clip drawn in the part);
- the bars 87994 (3L) and 30374 (4L blade), and 2540's handle.

Bars use the generic `4-4cyli` primitive, so each bar part needs its own data file.

**`Feature::UJoint`:** one end of a universal joint, with the cross centre, the shaft direction
pointing away from it, and `yoke`, the direction of the cross pin its fork holds. Authored for
62520, 3712 and 575 (fork prongs at x = ±6.4…9, so the yoke is X).

**`Feature::JointLimit`** (T3): `JointLimit((id, conn, insert: (min, max)))`. A mating part may be
engaged in cylinder connector `conn` by `min..max` LDU. This expresses a shock absorber's or
actuator's stroke, or a rod that must stay in its guide. It is engagement depth, not position:
a sleeve fully on a long axle keeps its full engagement however far it slides. Revolute stops are
not part data yet; use the `LIMIT` override.

**`takes_studs: Option<bool>`** (T6): whether other parts' studs lock into this part. The
default is yes for parts with studs or without Technic holes. It is meant for Technic tiles with
holes pressed onto studs; not yet set for any part (see S08 T6 notes on 32530).

**Technic plates and tiles with holes** draw their holes with plain cylinders, so they need part
data: 3709b, 32001 and 3738 (a hole between every pair of studs, r6 through the top 4 LDU and an
r8 counterbore below), and 15535 (round 2 × 2 tile, central r6 hole, `takes_studs`). The steps of
Akiyuki's Zig Zag Stairs are guided by axles running through such holes.

**`Feature::UJointCross`:** the centre cross (3326a, 3326b, and 62519/3326 through inheritance).
A cross that touches nothing rides with the end it sits in.

**`assembly: true`** (P4S part 2, T1) marks a one-piece mechanism whose file only references
parts. The scene splits it into those pieces (`kb_mesh::flatten_scene_with`); each piece keeps the
assembly's file line (`SceneInstance::assembly`, `origin`), so selection and labels still name the
assembly. Pieces that touch nothing ride with the first piece. Set for the complete universal
joints 61903, 3712c01–c03 and 575c01, and the 2 × 2 turntables 3680c01/c02. The turntable top 3679
has a spindle that turns in the base 3680's centre hole, and `takes_studs: Some(false)`: its
bounding box reaches down through the base, so the studs of a brick under the base locked into the
top too and welded the turntable (BasketBall_shooter's turning tower held its 40T, which a worm
drives, so the whole gearbox bound). The base keeps taking studs (`Some(true)`). Test:
`a_turntable_top_turns_on_its_base`. Shock absorbers, actuators and pneumatic cylinders follow in
T4, together with the slide data that keeps their pieces together.

**P3S additions.**
- **`Feature::Motor`:** model, output points and approximate no-load rpm. Cylinder connectors whose
  axis passes through an output point get `spins = true`.
- **Motor data** for PF M/L/XL, Control+ L/XL, the two 9V motors and the SPIKE medium angular
  motor. The rpm values are rough until the S07 catalogue.

**Planned:** see [P4S part 2](../plans/p4s-part2.md) for the next additions to this spec.

## 8. Coverage plan

| Wave | Parts |
|---|---|
| W0 (P2) | ~40 primitives (stud family, connhole, axlehole, axle, peghole, beam ends, bush/half bush, ball joint), 120 Technic structure parts, **all** current Technic gears, both differentials, turntables, worm, racks, clutch gear, chain links + tread links, PF/PUp/Spike/9V motors + battery boxes + receivers + hubs |
| W1 (P6–P8) | Linear actuators, shock absorbers, pulleys, wheels/tyres, GBC-favourite parts (ball 43702 variants, containers/bins, slopes/tiles used as ramps), string/winch parts, hoses/cable ends |
| W2 (P9) | Top 1000 Technic parts by Rebrickable set-inventory usage |

## Tests

- Snapshot of `ResolvedPartData` for 30 representative parts (insta).
- A property test: for random grid specs, the expanded count is the product of the counts, and the
  positions are centered when flagged.
- A gear-rule test over all authored gears.
- A round-trip test: deserialize, serialize, deserialize gives the same value, with stable formatting.
