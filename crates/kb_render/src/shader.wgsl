// Kinebrick Studio scene shaders: lit triangles, edge lines and LDraw conditional lines.
// Colours arrive as packed sRGB RGBA8; lighting is done in linear space and the result is
// encoded back to sRGB because the swapchain format is non-sRGB (egui shares it).

struct Globals {
    view_proj: mat4x4<f32>,
    eye: vec4<f32>,
    // xyz: direction the key light travels (from light into the scene)
    light_dir: vec4<f32>,
    // x: line depth pull towards the camera (relative), y: selection pulse 0..1
    params: vec4<f32>,
    // xy: the viewport in pixels, z: the width of part edges in pixels (wide pipelines only)
    viewport: vec4<f32>,
};

@group(0) @binding(0) var<uniform> g: Globals;

struct Instance {
    @location(4) m0: vec4<f32>,
    @location(5) m1: vec4<f32>,
    @location(6) m2: vec4<f32>,
    @location(7) m3: vec4<f32>,
    @location(8) color: u32,
    @location(9) edge: u32,
    @location(10) pick: u32,
    @location(11) flags: u32,
};

const INHERIT_MAIN: u32 = 1u;
const INHERIT_EDGE: u32 = 2u;
const INST_SELECTED: u32 = 1u;
const INST_HOVERED: u32 = 2u;
const INST_GHOST: u32 = 8u;
const INST_PROBLEM: u32 = 16u;
const INST_MUTED: u32 = 32u;
const INST_GHOST_TINT: u32 = 64u;
const INST_FIXED: u32 = 512u;

fn model_of(i: Instance) -> mat4x4<f32> {
    return mat4x4<f32>(i.m0, i.m1, i.m2, i.m3);
}

fn srgb_to_linear(c: vec3<f32>) -> vec3<f32> {
    let lo = c / 12.92;
    let hi = pow((c + 0.055) / 1.055, vec3<f32>(2.4));
    return select(hi, lo, c <= vec3<f32>(0.04045));
}

fn linear_to_srgb(c: vec3<f32>) -> vec3<f32> {
    let lo = c * 12.92;
    let hi = 1.055 * pow(c, vec3<f32>(1.0 / 2.4)) - 0.055;
    return select(hi, lo, c <= vec3<f32>(0.0031308));
}

fn base_colour(vcolor: u32, vflags: u32, i: Instance) -> vec4<f32> {
    var c = vcolor;
    if (vflags & INHERIT_MAIN) != 0u { c = i.color; }
    if (vflags & INHERIT_EDGE) != 0u { c = i.edge; }
    let u = unpack4x8unorm(c);
    return vec4<f32>(srgb_to_linear(u.rgb), u.a);
}

// ---------------------------------------------------------------- triangles

struct MeshIn {
    @location(0) pos: vec3<f32>,
    @location(1) normal: vec3<f32>,
    @location(2) color: u32,
    @location(3) flags: u32,
};

struct MeshOut {
    @builtin(position) clip: vec4<f32>,
    @location(0) world: vec3<f32>,
    @location(1) normal: vec3<f32>,
    @location(2) color: vec4<f32>,
    @location(3) @interpolate(flat) pick: u32,
    @location(4) @interpolate(flat) iflags: u32,
};

@vertex
fn vs_mesh(v: MeshIn, i: Instance) -> MeshOut {
    let m = model_of(i);
    let w = m * vec4<f32>(v.pos, 1.0);
    var o: MeshOut;
    o.clip = g.view_proj * w;
    o.world = w.xyz;
    o.normal = (m * vec4<f32>(v.normal, 0.0)).xyz;
    o.color = base_colour(v.color, v.flags, i);
    if (i.flags & INST_GHOST) != 0u {
        o.color = vec4<f32>(0.42, 0.45, 0.50, 0.035);
        if (i.flags & INST_GHOST_TINT) != 0u {
            let t = unpack4x8unorm(i.color);
            o.color = vec4<f32>(srgb_to_linear(t.rgb), t.a);
        }
    }
    o.pick = i.pick;
    o.iflags = i.flags;
    return o;
}

fn shade(o: MeshOut) -> vec4<f32> {
    var n = normalize(o.normal);
    let view = normalize(g.eye.xyz - o.world);
    if dot(n, view) < 0.0 { n = -n; }
    let up = vec3<f32>(0.0, -1.0, 0.0); // LDraw is −Y up
    let sky = vec3<f32>(0.60, 0.63, 0.70);
    let ground = vec3<f32>(0.30, 0.28, 0.26);
    let hemi = mix(ground, sky, dot(n, up) * 0.5 + 0.5);
    let l = -g.light_dir.xyz;
    let key = max(dot(n, l), 0.0) * 0.85;
    let fill = max(dot(n, view), 0.0) * 0.25;
    let h = normalize(l + view);
    // Rubber (5) and fabric (7) have no shine: a faint, wide sheen instead (see `finish_params`
    // in look.wgsl for the finish codes).
    let finish = o.iflags >> 16u;
    let matte = finish == 5u || finish == 7u;
    let spec = select(pow(max(dot(n, h), 0.0), 64.0) * 0.35, pow(max(dot(n, h), 0.0), 6.0) * 0.04, matte);
    var rgb = o.color.rgb * (hemi * 0.55 + key + fill) + vec3<f32>(spec);
    // A hovered part shows its own colours (Edit connections lights up what a click takes).
    if (o.iflags & INST_MUTED) != 0u && (o.iflags & INST_HOVERED) == 0u {
        let grey = dot(rgb, vec3<f32>(0.3, 0.55, 0.15));
        rgb = mix(rgb, vec3<f32>(grey), 0.8);
    }
    if (o.iflags & INST_PROBLEM) != 0u {
        rgb = mix(rgb, vec3<f32>(1.0, 0.06, 0.04), 0.75 + 0.2 * g.params.y);
    } else if (o.iflags & INST_FIXED) != 0u {
        rgb = mix(rgb, vec3<f32>(0.35, 0.85, 0.25), 0.7);
    } else if (o.iflags & INST_HOVERED) != 0u {
        rgb = mix(rgb, vec3<f32>(1.0, 1.0, 1.0), 0.15);
    }
    return vec4<f32>(linear_to_srgb(clamp(rgb, vec3<f32>(0.0), vec3<f32>(1.0))), o.color.a);
}

@fragment
fn fs_mesh(o: MeshOut) -> @location(0) vec4<f32> {
    return vec4<f32>(shade(o).rgb, 1.0);
}

// The pick pass: the instance's id.
@fragment
fn fs_pick(@location(3) @interpolate(flat) pick: u32) -> @location(0) u32 {
    return pick;
}

@fragment
fn fs_mesh_trans(o: MeshOut) -> @location(0) vec4<f32> {
    let c = shade(o);
    // Premultiplied alpha; at least 0.25 so very clear parts stay visible (ghosts go fainter).
    let a = select(max(c.a, 0.25), c.a, (o.iflags & INST_GHOST) != 0u);
    return vec4<f32>(c.rgb * a, a);
}

// ---------------------------------------------------------------- edge lines

struct LineOut {
    @builtin(position) clip: vec4<f32>,
    @location(0) color: vec4<f32>,
};

fn pull_towards_camera(c: vec4<f32>) -> vec4<f32> {
    // Reverse-Z: larger z is nearer. Scaling z moves the line slightly towards the viewer so it
    // wins the depth test against the faces it lies on.
    return vec4<f32>(c.xy, c.z * (1.0 + g.params.x), c.w);
}

@vertex
fn vs_line(v: MeshIn, i: Instance) -> LineOut {
    let m = model_of(i);
    var o: LineOut;
    o.clip = pull_towards_camera(g.view_proj * (m * vec4<f32>(v.pos, 1.0)));
    o.color = base_colour(v.color, v.flags, i);
    return o;
}

@fragment
fn fs_line(o: LineOut) -> @location(0) vec4<f32> {
    return vec4<f32>(linear_to_srgb(o.color.rgb), 1.0);
}

// Overlay fans: unlit, see-through (premultiplied alpha).
@fragment
fn fs_overlay(o: LineOut) -> @location(0) vec4<f32> {
    return vec4<f32>(linear_to_srgb(o.color.rgb) * o.color.a, o.color.a);
}

// ---------------------------------------------------------------- conditional lines

struct CondIn {
    @location(0) pos: vec3<f32>,
    @location(1) other: vec3<f32>,
    @location(2) ctrl_a: vec3<f32>,
    @location(3) ctrl_b: vec3<f32>,
    @location(12) color: u32,
    @location(13) flags: u32,
};

fn to_screen(c: vec4<f32>) -> vec2<f32> {
    return c.xy / max(abs(c.w), 1e-6) * sign(c.w);
}

fn cross2(a: vec2<f32>, b: vec2<f32>) -> f32 {
    return a.x * b.y - a.y * b.x;
}

@vertex
fn vs_cond(v: CondIn, i: Instance) -> LineOut {
    let mvp = g.view_proj * model_of(i);
    let p = mvp * vec4<f32>(v.pos, 1.0);
    let q = to_screen(mvp * vec4<f32>(v.other, 1.0));
    let a = to_screen(mvp * vec4<f32>(v.ctrl_a, 1.0));
    let b = to_screen(mvp * vec4<f32>(v.ctrl_b, 1.0));
    let ps = to_screen(p);
    let d = q - ps;
    // LDraw rule: draw the line only when both control points lie on the same side of it.
    // Both endpoints compute the same product, so the whole segment is kept or dropped.
    let visible = cross2(d, a - ps) * cross2(d, b - ps) > 0.0;
    var o: LineOut;
    o.clip = select(vec4<f32>(0.0, 0.0, -2.0, 1.0), pull_towards_camera(p), visible);
    o.color = base_colour(v.color, v.flags, i);
    return o;
}

// ---------------------------------------------------------------- wide lines
// Hardware lines are one pixel wide. For wider part edges each segment becomes a quad of six
// vertices facing the screen, read from the edge arenas by vertex index (each segment's first
// vertex is even: the arenas keep pairs aligned).

@group(1) @binding(0) var<storage, read> edge_words: array<u32>;
@group(1) @binding(1) var<storage, read> cond_words: array<u32>;

// Storage pointers can't be passed to functions, so one reader per arena.
fn edge_vec3(at: u32) -> vec3<f32> {
    return vec3<f32>(bitcast<f32>(edge_words[at]), bitcast<f32>(edge_words[at + 1u]), bitcast<f32>(edge_words[at + 2u]));
}

fn cond_vec3(at: u32) -> vec3<f32> {
    return vec3<f32>(bitcast<f32>(cond_words[at]), bitcast<f32>(cond_words[at + 1u]), bitcast<f32>(cond_words[at + 2u]));
}

// Corner `k` (0..6, two triangles) of the quad round the clip-space segment a-b, with square caps.
fn wide_corner(a_in: vec4<f32>, b_in: vec4<f32>, k: u32) -> vec4<f32> {
    // Cut the segment where it passes behind the eye, so both ends project.
    let eps = 1e-5;
    var a = a_in;
    var b = b_in;
    if a.w < eps && b.w < eps {
        return vec4<f32>(0.0, 0.0, -2.0, 1.0);
    }
    if a.w < eps {
        a = mix(a, b, (eps - a.w) / (b.w - a.w));
    } else if b.w < eps {
        b = mix(b, a, (eps - b.w) / (a.w - b.w));
    }
    let px = max(g.viewport.xy, vec2<f32>(1.0));
    let d_px = (b.xy / b.w - a.xy / a.w) * px;
    let len = length(d_px);
    let d = select(vec2<f32>(1.0, 0.0), d_px / len, len > 1e-6);
    let n = vec2<f32>(-d.y, d.x);
    // Triangles (a-, b-, b+) and (a-, b+, a+).
    let at_b = k == 1u || k == 2u || k == 4u;
    let side = select(-1.0, 1.0, k == 2u || k == 4u || k == 5u);
    let p = select(a, b, at_b);
    // Half the width in pixels is width / px in NDC (which spans 2).
    let off = (n * side + d * select(-1.0, 1.0, at_b)) * g.viewport.z / px;
    return vec4<f32>(p.xy + off * p.w, p.z, p.w);
}

@vertex
fn vs_line_wide(@builtin(vertex_index) vi: u32, i: Instance) -> LineOut {
    let first = vi / 6u * 2u;
    let a = first * 8u;
    let b = a + 8u;
    let mvp = g.view_proj * model_of(i);
    let pa = pull_towards_camera(mvp * vec4<f32>(edge_vec3(a), 1.0));
    let pb = pull_towards_camera(mvp * vec4<f32>(edge_vec3(b), 1.0));
    var o: LineOut;
    o.clip = wide_corner(pa, pb, vi % 6u);
    o.color = base_colour(edge_words[a + 6u], edge_words[a + 7u], i);
    return o;
}

@vertex
fn vs_cond_wide(@builtin(vertex_index) vi: u32, i: Instance) -> LineOut {
    let at = vi / 6u * 2u * 14u;
    let mvp = g.view_proj * model_of(i);
    let p = mvp * vec4<f32>(cond_vec3(at), 1.0);
    let q = mvp * vec4<f32>(cond_vec3(at + 3u), 1.0);
    let ps = to_screen(p);
    let d = to_screen(q) - ps;
    let a = to_screen(mvp * vec4<f32>(cond_vec3(at + 6u), 1.0));
    let b = to_screen(mvp * vec4<f32>(cond_vec3(at + 9u), 1.0));
    // The same LDraw rule as `vs_cond`, once for the whole quad.
    let visible = cross2(d, a - ps) * cross2(d, b - ps) > 0.0;
    var o: LineOut;
    o.clip = select(vec4<f32>(0.0, 0.0, -2.0, 1.0), wide_corner(pull_towards_camera(p), pull_towards_camera(q), vi % 6u), visible);
    o.color = base_colour(cond_words[at + 12u], cond_words[at + 13u], i);
    return o;
}
