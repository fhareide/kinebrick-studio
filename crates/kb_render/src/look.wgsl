// The raster "Rendered" look. G-buffer, then a full-screen lighting pass with a
// screen-space bevel, AO, shadow maps and image-based light; translucent parts forward on top.
// Passes are averaged in linear light and tone mapped at the end (Khronos PBR Neutral).

const KEY_MAPS: i32 = 8;
const SKY_MAPS: i32 = 8;

struct Globals {
    view_proj: mat4x4<f32>,
    inv_view_proj: mat4x4<f32>,
    // The shadow maps: the key's, then the sky's.
    maps: array<mat4x4<f32>, 16>,
    // Towards each sky map's direction, and its radiance over its probability.
    sky_dir: array<vec4<f32>, 8>,
    sky_weight: array<vec4<f32>, 8>,
    eye: vec4<f32>,
    // xyz: the light's place. w: irradiance at `key_ref` from it.
    key_pos: vec4<f32>,
    // xyz: the way the light faces. w: its distance from the model's middle.
    key_axis: vec4<f32>,
    // width, height, pixels per unit at distance 1, pass index
    res: vec4<f32>,
    // bevel radius (LDU), AO radius (LDU), exposure multiplier, environment strength
    look: vec4<f32>,
    // floor y, floor's bounce, blur per unit of depth in a key map (texels), shadow map size
    misc: vec4<f32>,
    // x: blur of a sky map (texels). yzw: the floor's colour (linear).
    res2: vec4<f32>,
    // rgb: what the camera sees behind the model (linear). w: 1 to see the light's map instead.
    backdrop: vec4<f32>,
    // x: 1 when the floor only catches shadows, over the backdrop.
    stage: vec4<f32>,
};

@group(0) @binding(0) var<uniform> g: Globals;

@group(1) @binding(0) var env: texture_2d<f32>;
@group(1) @binding(1) var irr: texture_2d<f32>;
@group(1) @binding(2) var samp: sampler;
@group(1) @binding(3) var shadow_maps: texture_depth_2d_array;
@group(1) @binding(5) var cmp: sampler_comparison;
// What colour the light keeps through translucent parts, per shadow map (white where none).
@group(1) @binding(6) var tint_maps: texture_2d_array<f32>;

@group(2) @binding(0) var g_albedo: texture_2d<f32>;
@group(2) @binding(1) var g_normal: texture_2d<f32>;
@group(2) @binding(2) var g_id: texture_2d<u32>;
@group(2) @binding(3) var g_depth: texture_depth_2d;

// The light a shadow map is being drawn from. info: x the map's layer, y depth-map texels per
// tint-map texel.
struct MapLight {
    vp: mat4x4<f32>,
    info: vec4<f32>,
};
@group(3) @binding(0) var<uniform> map_light: MapLight;

// This frame and the picture so far, for `fs_blend`.
@group(3) @binding(1) var blend_new: texture_2d<f32>;
@group(3) @binding(2) var blend_old: texture_2d<f32>;

struct Instance {
    @location(4) m0: vec4<f32>,
    @location(5) m1: vec4<f32>,
    @location(6) m2: vec4<f32>,
    @location(7) m3: vec4<f32>,
    @location(8) color: u32,
    @location(9) edge: u32,
    @location(10) pick: u32,
    @location(11) flags: u32,
    @location(12) center: vec3<f32>,
    @location(13) scale: vec3<f32>,
};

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
    @location(2) color: vec3<f32>,
    @location(3) @interpolate(flat) pick: u32,
    @location(4) @interpolate(flat) flags: u32,
};

const INHERIT_MAIN: u32 = 1u;
const INHERIT_EDGE: u32 = 2u;
const INST_HOVERED: u32 = 2u;
const INST_PROBLEM: u32 = 16u;
const INST_MUTED: u32 = 32u;
const PI: f32 = 3.14159265;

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

fn world_pos(v: MeshIn, i: Instance) -> vec3<f32> {
    let m = mat4x4<f32>(i.m0, i.m1, i.m2, i.m3);
    // The gap between parts: each shrinks about the middle of its box.
    let p = i.center + (v.pos - i.center) * i.scale;
    return (m * vec4<f32>(p, 1.0)).xyz;
}

@vertex
fn vs_shadow(v: MeshIn, i: Instance) -> @builtin(position) vec4<f32> {
    return map_light.vp * vec4<f32>(world_pos(v, i), 1.0);
}

struct TintOut {
    @builtin(position) clip: vec4<f32>,
    @location(0) color: vec3<f32>,
};

// A translucent part, seen from a shadow map's light.
@vertex
fn vs_shadow_tint(v: MeshIn, i: Instance) -> TintOut {
    var o: TintOut;
    o.clip = map_light.vp * vec4<f32>(world_pos(v, i), 1.0);
    var c = v.color;
    if (v.flags & INHERIT_MAIN) != 0u { c = i.color; }
    o.color = srgb_to_linear(unpack4x8unorm(c).rgb);
    return o;
}

// Each face of a translucent part between the light and the nearest opaque surface filters the
// light by its colour (multiplied in), and keeps a little back as reflection. Behind an opaque
// surface it does not count: that surface is in full shadow anyway, and what lies in front of it
// must not take the colour.
@fragment
fn fs_shadow_tint(o: TintOut) -> @location(0) vec4<f32> {
    let t = vec2<i32>(o.clip.xy * map_light.info.y);
    let opaque = textureLoad(shadow_maps, t, i32(map_light.info.x), 0);
    if o.clip.z > opaque + 0.0005 { discard; }
    return vec4<f32>(mix(vec3<f32>(1.0), o.color, 0.55) * 0.96, 1.0);
}

@vertex
fn vs_mesh(v: MeshIn, i: Instance) -> MeshOut {
    let m = mat4x4<f32>(i.m0, i.m1, i.m2, i.m3);
    let w = world_pos(v, i);
    var o: MeshOut;
    o.clip = g.view_proj * vec4<f32>(w, 1.0);
    o.world = w;
    o.normal = (m * vec4<f32>(v.normal, 0.0)).xyz;
    var c = v.color;
    if (v.flags & INHERIT_MAIN) != 0u { c = i.color; }
    if (v.flags & INHERIT_EDGE) != 0u { c = i.edge; }
    o.color = srgb_to_linear(unpack4x8unorm(c).rgb);
    o.pick = i.pick;
    o.flags = i.flags;
    return o;
}

// (roughness, metallic) per finish, as `FINISHES` in tools/render/render_gltf.py.
fn finish_params(f: u32) -> vec2<f32> {
    switch f {
        case 1u: { return vec2<f32>(0.08, 1.0); }  // chrome
        case 2u: { return vec2<f32>(0.3, 1.0); }   // metal
        case 3u: { return vec2<f32>(0.45, 0.8); }  // matte metallic
        case 4u: { return vec2<f32>(0.3, 0.55); }  // pearl
        case 5u: { return vec2<f32>(0.75, 0.0); }  // rubber
        case 6u: { return vec2<f32>(0.35, 0.4); }  // speckle
        case 7u: { return vec2<f32>(0.9, 0.0); }   // fabric
        default: { return vec2<f32>(0.22, 0.0); }  // ABS
    }
}

struct GOut {
    @location(0) albedo: vec4<f32>,
    @location(1) normal: vec4<f32>,
    @location(2) id: u32,
};

@fragment
fn fs_gbuffer(o: MeshOut) -> GOut {
    var n = normalize(o.normal);
    if dot(n, g.eye.xyz - o.world) < 0.0 { n = -n; }
    let p = finish_params((o.flags >> 16u) & 15u);
    // The build view's marks, as in `shade` in shader.wgsl.
    var c = o.color;
    if (o.flags & INST_MUTED) != 0u && (o.flags & INST_HOVERED) == 0u {
        c = mix(c, vec3<f32>(dot(c, vec3<f32>(0.3, 0.55, 0.15))), 0.8);
    }
    if (o.flags & INST_PROBLEM) != 0u {
        c = mix(c, vec3<f32>(1.0, 0.06, 0.04), 0.85);
    } else if (o.flags & INST_HOVERED) != 0u {
        c = mix(c, vec3<f32>(1.0), 0.15);
    }
    var r: GOut;
    r.albedo = vec4<f32>(c, p.y);
    r.normal = vec4<f32>(n, p.x);
    r.id = o.pick + 1u;
    return r;
}

// The floor: a large quad under the model, as in the Blender script.
@vertex
fn vs_floor(@builtin(vertex_index) i: u32) -> @builtin(position) vec4<f32> {
    let c = array<vec2<f32>, 6>(
        vec2<f32>(-1.0, -1.0), vec2<f32>(1.0, -1.0), vec2<f32>(1.0, 1.0),
        vec2<f32>(-1.0, -1.0), vec2<f32>(1.0, 1.0), vec2<f32>(-1.0, 1.0)
    );
    let s = 400000.0;
    return g.view_proj * vec4<f32>(c[i].x * s + g.eye.x, g.misc.x, c[i].y * s + g.eye.z, 1.0);
}

@fragment
fn fs_floor() -> GOut {
    var r: GOut;
    r.albedo = vec4<f32>(g.res2.yzw, 0.0);
    r.normal = vec4<f32>(0.0, -1.0, 0.0, 0.45);
    r.id = 0u;
    return r;
}

@vertex
fn vs_full(@builtin(vertex_index) i: u32) -> @builtin(position) vec4<f32> {
    let uv = vec2<f32>(f32((i << 1u) & 2u), f32(i & 2u));
    return vec4<f32>(uv * 2.0 - 1.0, 0.0, 1.0);
}

// ---------------------------------------------------------------- lighting helpers

// An LDraw direction as a place in Blender's world map: LDraw (x, y, z) is Blender (x, z, -y).
fn env_uv(d: vec3<f32>) -> vec2<f32> {
    let b = vec3<f32>(d.x, d.z, -d.y);
    let u = -atan2(b.y, b.x) / (2.0 * PI) + 0.5;
    let v = atan2(b.z, length(b.xy)) / PI + 0.5;
    return vec2<f32>(u, 1.0 - v);
}

// What the floor sends back up: lit by the world and the key.
fn floor_rad() -> vec3<f32> {
    let up = textureSampleLevel(irr, samp, env_uv(vec3<f32>(0.0, -1.0, 0.0)), 0.0).rgb * g.look.w;
    return g.res2.yzw / PI * (up + vec3<f32>(g.key_pos.w * max(g.key_axis.y, 0.0)));
}

fn env_rad(d: vec3<f32>, rough: f32) -> vec3<f32> {
    let lod = sqrt(rough) * 6.0;
    let c = textureSampleLevel(env, samp, env_uv(d), lod).rgb * g.look.w;
    // Below the horizon the model sees the floor, not the map.
    let t = smoothstep(-0.02, 0.05 + rough * 0.4, d.y);
    return mix(c, floor_rad(), t);
}

fn ign(p: vec2<f32>) -> f32 {
    return fract(52.9829189 * fract(dot(p, vec2<f32>(0.06711056, 0.00583715))));
}

fn world_at(px: vec2<f32>, d: f32) -> vec3<f32> {
    let uv = px / g.res.xy;
    let c = g.inv_view_proj * vec4<f32>(uv.x * 2.0 - 1.0, 1.0 - uv.y * 2.0, d, 1.0);
    return c.xyz / c.w;
}

// What the camera sees behind the model at this pixel: the chosen colour, or the light's map.
fn backdrop_at(px: vec2<f32>) -> vec3<f32> {
    if g.backdrop.w > 0.5 {
        let d = normalize(world_at(px, 0.5) - g.eye.xyz);
        return textureSampleLevel(env, samp, env_uv(d), 0.0).rgb * g.look.w;
    }
    return g.backdrop.rgb;
}

fn load_depth(p: vec2<i32>) -> f32 {
    return textureLoad(g_depth, p, 0);
}

fn inside(p: vec2<i32>) -> bool {
    return p.x >= 0 && p.y >= 0 && p.x < i32(g.res.x) && p.y < i32(g.res.y);
}

// What Cycles' bevel node does, from the screen: the normal averaged over the surface within the
// radius, on the same part only.
fn bevel(px: vec2<i32>, pos: vec3<f32>, n: vec3<f32>, id: u32, dist: f32, rot: f32) -> vec3<f32> {
    let r = g.look.x;
    let r_px = max(r * g.res.z / dist, 1.25);
    var sum = n;
    for (var k = 0; k < 12; k++) {
        let f = (f32(k) + 0.5) / 12.0;
        let a = f32(k) * 2.39996 + rot;
        let o = vec2<f32>(cos(a), sin(a)) * sqrt(f) * r_px;
        let q = px + vec2<i32>(round(o));
        if !inside(q) || textureLoad(g_id, q, 0).r != id { continue; }
        let d = load_depth(q);
        let w = world_at(vec2<f32>(q) + 0.5, d);
        // Reach at least a pixel's width: an edge finer than a pixel still catches the light.
        let reach = max(r, dist / g.res.z * 1.25) * 1.6;
        if length(w - pos) > reach { continue; }
        sum += textureLoad(g_normal, q, 0).xyz;
    }
    return normalize(sum);
}

fn ao(px: vec2<i32>, pos: vec3<f32>, n: vec3<f32>, dist: f32, rot: f32) -> f32 {
    let r = g.look.y;
    // A frame about the normal.
    let t = normalize(cross(select(vec3<f32>(1.0, 0.0, 0.0), vec3<f32>(0.0, 0.0, 1.0), abs(n.x) > 0.8), n));
    let b = cross(n, t);
    var occ = 0.0;
    let count = 16;
    for (var k = 0; k < count; k++) {
        let f = (f32(k) + 0.5) / f32(count);
        let a = f32(k) * 2.39996 + rot;
        let h = vec3<f32>(cos(a) * sqrt(1.0 - f), sin(a) * sqrt(1.0 - f), sqrt(f));
        // More samples close by, where contact shadows are.
        let s = pos + (t * h.x + b * h.y + n * h.z) * r * (0.15 + 0.85 * f * f) + n * 0.15;
        let c = g.view_proj * vec4<f32>(s, 1.0);
        let uv = (c.xy / c.w) * vec2<f32>(0.5, -0.5) + 0.5;
        let q = vec2<i32>(uv * g.res.xy);
        if !inside(q) { continue; }
        let d = load_depth(q);
        if d <= 0.0 { continue; }
        let w = world_at(vec2<f32>(q) + 0.5, d);
        let dw = length(w - g.eye.xyz);
        let ds = length(s - g.eye.xyz);
        // In front of the sample, near this point, and above its plane: rounding to a pixel can put
        // the same flat surface in front of the sample, and that is not a blocker.
        let to = w - pos;
        if dw < ds - 0.05 && length(to) < r * 1.5 && dot(to, n) > 0.2 { occ += 1.0; }
    }
    return 1.0 - occ / f32(count);
}

// How much of the light behind this map reaches a point. The maps are fixed to the model, so a
// shadow stays where it is whatever the camera does.
fn lit(map: i32, p: vec3<f32>, n: vec3<f32>, l: vec3<f32>, blur: f32, rot: f32) -> f32 {
    let c = g.maps[map] * vec4<f32>(p + n * 0.6 + l * 0.4, 1.0);
    let uv = c.xy * vec2<f32>(0.5, -0.5) + 0.5;
    if uv.x < 0.0 || uv.y < 0.0 || uv.x > 1.0 || uv.y > 1.0 { return 1.0; }
    var sum = 0.0;
    for (var k = 0; k < 4; k++) {
        let a = rot + f32(k) * PI * 0.5;
        let o = vec2<f32>(cos(a), sin(a)) * blur / g.misc.w;
        sum += textureSampleCompareLevel(shadow_maps, cmp, uv + o, map, c.z);
    }
    return sum * 0.25;
}

// The colour translucent parts leave in the light of this map at a point (white with none).
fn tint_at(map: i32, p: vec3<f32>, n: vec3<f32>, l: vec3<f32>) -> vec3<f32> {
    let c = g.maps[map] * vec4<f32>(p + n * 0.6 + l * 0.4, 1.0);
    let uv = c.xy * vec2<f32>(0.5, -0.5) + 0.5;
    if uv.x < 0.0 || uv.y < 0.0 || uv.x > 1.0 || uv.y > 1.0 { return vec3<f32>(1.0); }
    return textureSampleLevel(tint_maps, samp, uv, map, 0.0).rgb;
}

// How wide to blur the key's maps here, in texels: as wide as the gap between two of them is at
// this distance from what blocks the light, so their shadows run together into one soft edge
// instead of showing as copies.
fn key_blur(p: vec3<f32>, n: vec3<f32>, l: vec3<f32>, rot: f32) -> f32 {
    let size = g.misc.w;
    var blocked = 0.0;
    var count = 0.0;
    for (var k = 0; k < 12; k++) {
        // Two maps from opposite sides of the light: what one misses, the other sees.
        let map = k & 1;
        let c = g.maps[map] * vec4<f32>(p + n * 0.6 + l * 0.4, 1.0);
        let uv = c.xy * vec2<f32>(0.5, -0.5) + 0.5;
        let f = (f32(k) + 0.5) / 12.0;
        let a = f32(k) * 2.39996 + rot;
        let t = vec2<i32>(uv * size + vec2<f32>(cos(a), sin(a)) * sqrt(f) * 64.0);
        if t.x < 0 || t.y < 0 || t.x >= i32(size) || t.y >= i32(size) { continue; }
        let z = textureLoad(shadow_maps, t, map, 0);
        if z < c.z - 0.0002 {
            blocked += c.z - z;
            count += 1.0;
        }
    }
    if count == 0.0 { return 1.5; }
    return clamp(blocked / count * g.misc.z, 1.5, 96.0);
}

// How much of the floor this point looks down on is lit: the floor only sends back the key where
// the key reaches it, so a point deep in the model, over the model's own shadow, gets little.
fn floor_vis(pos: vec3<f32>, n: vec3<f32>, rot: f32) -> f32 {
    let h = max(g.misc.x - pos.y, 0.0);
    var sum = 0.0;
    for (var k = 0; k < 6; k++) {
        let a = f32(k) * 1.0472 + rot;
        let d = normalize(vec3<f32>(cos(a) * 0.7 + n.x * 0.5, 1.0, sin(a) * 0.7 + n.z * 0.5));
        let c = g.maps[k] * vec4<f32>(pos + d * h / d.y, 1.0);
        let uv = c.xy * vec2<f32>(0.5, -0.5) + 0.5;
        if uv.x < 0.0 || uv.y < 0.0 || uv.x > 1.0 || uv.y > 1.0 { sum += 1.0; continue; }
        sum += textureSampleCompareLevel(shadow_maps, cmp, uv, k, c.z);
    }
    return sum / 6.0;
}

// Whether a reflection leaves the model: walks the ray through the depth buffer, and a hit on a part
// means the world is not what it sees. The floor is left alone, `env_rad` already reflects it.
fn reflect_vis(pos: vec3<f32>, n: vec3<f32>, r: vec3<f32>, rough: f32, rot: f32) -> f32 {
    let u = rot / (2.0 * PI);
    // A fresh length and a turn inside the gloss lobe each pass: fixed steps would show as bands.
    let side = normalize(cross(r, select(vec3<f32>(0.0, 1.0, 0.0), vec3<f32>(1.0, 0.0, 0.0), abs(r.y) > 0.8)));
    let turn = sqrt(fract(u * 13.0)) * (rough * rough + 0.03);
    let dir = normalize(r + (side * cos(rot) + cross(r, side) * sin(rot)) * turn);
    var t = 3.0 * pow(1.45, fract(u * 7.0));
    let start = pos + n * 0.5;
    for (var k = 0; k < 12; k++) {
        let s = start + dir * t;
        let c = g.view_proj * vec4<f32>(s, 1.0);
        if c.w <= 0.0 { break; }
        let q = vec2<i32>(((c.xy / c.w) * vec2<f32>(0.5, -0.5) + 0.5) * g.res.xy);
        if !inside(q) { break; }
        let d = load_depth(q);
        if d > 0.0 && textureLoad(g_id, q, 0).r != 0u {
            let w = world_at(vec2<f32>(q) + 0.5, d);
            let gap = length(s - g.eye.xyz) - length(w - g.eye.xyz);
            // Above this surface's plane, as in `ao`: rounding to a pixel can hit the surface itself.
            if gap > 0.3 && gap < t * 0.6 + 6.0 && dot(w - pos, n) > 0.5 {
                return smoothstep(0.5, 0.9, rough);
            }
        }
        t *= 1.45;
    }
    return 1.0;
}

// Light that bounces inside a crevice keeps the surface's colour (Jimenez et al.).
fn multi_bounce(a: f32, albedo: vec3<f32>) -> vec3<f32> {
    let k0 = 2.0404 * albedo - 0.3324;
    let k1 = -4.7951 * albedo + 0.6417;
    let k2 = 2.7552 * albedo + 0.6903;
    return max(vec3<f32>(a), ((a * k0 + k1) * a + k2) * a);
}

fn ggx(n: vec3<f32>, v: vec3<f32>, l: vec3<f32>, rough: f32, f0: vec3<f32>) -> vec3<f32> {
    let h = normalize(v + l);
    let nh = max(dot(n, h), 0.0);
    let nv = max(dot(n, v), 1e-3);
    let nl = max(dot(n, l), 0.0);
    let a = max(rough * rough, 0.01);
    let a2 = a * a;
    let d = a2 / (PI * pow(nh * nh * (a2 - 1.0) + 1.0, 2.0));
    let k = (rough + 1.0) * (rough + 1.0) / 8.0;
    let vis = 1.0 / (4.0 * (nv * (1.0 - k) + k) * (nl * (1.0 - k) + k));
    let f = f0 + (1.0 - f0) * pow(1.0 - max(dot(v, h), 0.0), 5.0);
    return f * d * vis;
}

// Karis's fit of the split-sum lookup.
fn env_brdf(f0: vec3<f32>, rough: f32, nv: f32) -> vec3<f32> {
    let c0 = vec4<f32>(-1.0, -0.0275, -0.572, 0.022);
    let c1 = vec4<f32>(1.0, 0.0425, 1.04, -0.04);
    let r = c0 * rough + c1;
    let a = min(r.x * r.x, exp2(-9.28 * nv)) * r.x + r.y;
    let ab = vec2<f32>(-1.04, 1.04) * a + r.zw;
    return f0 * ab.x + ab.y;
}

@fragment
fn fs_light(@builtin(position) frag: vec4<f32>) -> @location(0) vec4<f32> {
    let px = vec2<i32>(frag.xy);
    let d = load_depth(px);
    if d <= 0.0 {
        // The camera sees a plain backdrop (studio grey unless chosen), not the light's lamps,
        // unless the map was asked for.
        return vec4<f32>(backdrop_at(frag.xy), 1.0);
    }
    let alb = textureLoad(g_albedo, px, 0);
    let nr = textureLoad(g_normal, px, 0);
    let id = textureLoad(g_id, px, 0).r;
    let rough = nr.w;
    let metal = alb.a;
    let pos = world_at(frag.xy, d);
    let dist = length(pos - g.eye.xyz);
    let v = (g.eye.xyz - pos) / dist;
    let rot = ign(frag.xy + vec2<f32>(5.588 * g.res.w)) * 2.0 * PI;
    let flat_n = nr.xyz;
    var n = flat_n;
    if id != 0u { n = bevel(px, pos, flat_n, id, dist, rot); }
    let occl = ao(px, pos, flat_n, dist, rot);
    let nv = max(dot(n, v), 1e-3);

    let kd = alb.rgb * (1.0 - metal);
    let f0 = mix(vec3<f32>(0.04), alb.rgb, metal);

    // The key light, its shadow softer in one pass (accumulated passes move the light instead).
    let to_key = g.key_pos.xyz - pos;
    let l = normalize(to_key);
    // An area light: it falls off with distance, and shines forwards.
    let falloff = g.key_axis.w * g.key_axis.w / dot(to_key, to_key) * max(dot(-l, g.key_axis.xyz), 0.0);
    var shadow = vec3<f32>(0.0);
    let blur = key_blur(pos, flat_n, l, rot);
    for (var k = 0; k < KEY_MAPS; k++) { shadow += lit(k, pos, flat_n, l, blur, rot) * tint_at(k, pos, flat_n, l); }
    shadow /= f32(KEY_MAPS);
    if id == 0u && g.stage.x > 0.5 {
        // A shadow catcher: the floor shows the backdrop, darkened by the share of the light the
        // model keeps off it (and its contact shade).
        let lum = vec3<f32>(0.2126, 0.7152, 0.0722);
        let key = max(dot(flat_n, l), 0.0) * g.key_pos.w * falloff;
        var free = key;
        var got = key * dot(shadow, lum);
        for (var k = 0; k < SKY_MAPS; k++) {
            let s = g.sky_dir[k].xyz;
            let cos_s = dot(flat_n, s);
            if cos_s > 0.0 {
                let w = dot(g.sky_weight[k].rgb, lum) * cos_s / (f32(SKY_MAPS) * PI);
                free += w;
                got += w * lit(KEY_MAPS + k, pos, flat_n, s, g.res2.x, rot) * dot(tint_at(KEY_MAPS + k, pos, flat_n, s), lum);
            }
        }
        let caught = select(1.0, clamp(got / free, 0.0, 1.0), free > 1e-6) * occl;
        return vec4<f32>(backdrop_at(frag.xy) * caught, 1.0);
    }
    let nl = max(dot(n, l), 0.0);
    // A wide light spreads its highlight: the lobe widened by the light's half-angle.
    let wide = sqrt(min(rough * rough + 0.27, 1.0));
    let tint = multi_bounce(occl, alb.rgb);
    var c = (kd / PI + ggx(n, v, l, wide, f0)) * nl * g.key_pos.w * falloff * shadow;

    // Light from the world map: a shadow of each direction the maps hold, which stand for the
    // whole sky.
    var sky = vec3<f32>(0.0);
    for (var k = 0; k < SKY_MAPS; k++) {
        let s = g.sky_dir[k].xyz;
        let cos_s = dot(n, s);
        if cos_s > 0.0 {
            sky += g.sky_weight[k].rgb * cos_s * lit(KEY_MAPS + k, pos, flat_n, s, g.res2.x, rot) * tint_at(KEY_MAPS + k, pos, flat_n, s);
        }
    }
    let bounce = floor_rad() * (1.0 + n.y) * 0.5 * g.misc.y * floor_vis(pos, flat_n, rot);
    c += kd * (sky / (f32(SKY_MAPS) * PI) + bounce) * tint;

    let r = reflect(-v, n);
    let so = clamp(pow(nv + occl, exp2(-16.0 * rough - 1.0)) - 1.0 + occl, 0.0, 1.0);
    c += env_rad(r, rough) * env_brdf(f0, rough, nv) * so * reflect_vis(pos, flat_n, r, rough, rot);
    return vec4<f32>(c, 1.0);
}

// Parts moving under a still camera. The old picture smooths grain and edges, as far as it agrees
// with this frame: limited to the colours round each pixel now, what a part left behind falls
// outside them and goes at once, so nothing trails.
@fragment
fn fs_blend(@builtin(position) frag: vec4<f32>) -> @location(0) vec4<f32> {
    let p = vec2<i32>(frag.xy);
    let last = vec2<i32>(textureDimensions(blend_new)) - 1;
    let now = textureLoad(blend_new, p, 0).rgb;
    var lo = now;
    var hi = now;
    for (var y = -1; y <= 1; y++) {
        for (var x = -1; x <= 1; x++) {
            let c = textureLoad(blend_new, clamp(p + vec2<i32>(x, y), vec2<i32>(0), last), 0).rgb;
            lo = min(lo, c);
            hi = max(hi, c);
        }
    }
    let old = clamp(textureLoad(blend_old, p, 0).rgb, lo, hi);
    return vec4<f32>(mix(old, now, 0.15), 1.0);
}

// ---------------------------------------------------------------- translucent, forward

// How much of the light a face of a translucent part reflects instead of letting through.
fn trans_fresnel(nv: f32) -> f32 {
    return 0.04 + 0.96 * pow(1.0 - nv, 5.0);
}

// What one wall lets through straight on; a little is lost even in clear plastic.
fn trans_wall(color: vec3<f32>) -> vec3<f32> {
    return mix(color, vec3<f32>(1.0), 0.18) * 0.95;
}

// First the tint: what is behind the face, filtered through it. Both sides of each face are
// drawn, so the light behind a part crosses its far and near walls and takes its colour from
// both; at a grazing angle a face reflects more and lets less through.
@fragment
fn fs_trans_tint(o: MeshOut) -> @location(0) vec4<f32> {
    let v = normalize(g.eye.xyz - o.world);
    let nv = abs(dot(normalize(o.normal), v));
    // Seen at a slant the light crosses more of the wall and more is lost, which outlines the
    // part and deepens its colour towards its edges.
    let through = pow(trans_wall(o.color), vec3<f32>(min(1.0 / max(nv, 1e-3), 4.0))) * (1.0 - trans_fresnel(nv));
    return vec4<f32>(through, 1.0);
}

// Then what the face reflects, and on the outside the light the part gathers and scatters
// back in its own colour, which makes the colour glow rather than only darken.
@fragment
fn fs_trans_spec(o: MeshOut) -> @location(0) vec4<f32> {
    var n = normalize(o.normal);
    let v = normalize(g.eye.xyz - o.world);
    if dot(n, v) < 0.0 { n = -n; }
    let r = reflect(-v, n);
    let nv = max(dot(n, v), 1e-3);
    let f0 = vec3<f32>(0.04);
    let l = normalize(g.key_pos.xyz - o.world);
    let key = ggx(n, v, l, 0.54, f0) * max(dot(n, l), 0.0) * g.key_pos.w;
    var c = env_rad(r, 0.05) * env_brdf(f0, 0.05, nv) + key;
    // What a far wall sends back crosses the near one, and takes its colour.
    let inner = select(trans_wall(o.color) * 0.8, vec3<f32>(1.0), dot(o.normal, v) > 0.0);
    c *= inner;
    let irr_n = textureSampleLevel(irr, samp, env_uv(n), 0.0).rgb * g.look.w;
    let gather = irr_n + vec3<f32>(g.key_pos.w * max(dot(n, l), 0.0) * 0.5);
    c += o.color * gather * 0.02 * inner;
    return vec4<f32>(c, 1.0);
}

// ---------------------------------------------------------------- refraction
//
// As Eevee does it: the opaque scene is lit first and copied, and the light seen through
// translucent parts is then read from that copy where the bent rays really come from. A wall
// bends the ray on the way in and back on the way out, so the ray leaves as it came, moved
// sideways by the wall's thickness times how far it leaned inside. Each face of a part adds its
// share, order-independent: the entry face its slope times minus its distance, the exit face the
// same slope times its distance, which leaves thickness times slope for each wall it crosses.

// Polycarbonate, as Cycles is given for trans colours.
const TRANS_IOR: f32 = 1.585;

@group(3) @binding(3) var behind: texture_2d<f32>;
@group(3) @binding(4) var bent: texture_2d<f32>;

// How far the camera sees past this pixel: the opaque surface there, or past the model. Distances
// are kept from here, so the faces' shares stay small numbers that cancel well in half floats.
fn behind_dist(px: vec2<i32>) -> f32 {
    let d = load_depth(px);
    if d > 0.0 {
        return length(world_at(vec2<f32>(px) + 0.5, d) - g.eye.xyz);
    }
    let center = g.key_pos.xyz + g.key_axis.xyz * g.key_axis.w;
    return length(center - g.eye.xyz) + g.key_axis.w;
}

@fragment
fn fs_trans_bend(o: MeshOut) -> @location(0) vec4<f32> {
    let px = vec2<i32>(o.clip.xy);
    // Behind an opaque surface nothing is seen through the face.
    if o.clip.z < load_depth(px) { discard; }
    let to = o.world - g.eye.xyz;
    let t = length(to);
    let dir = to / t;
    var n = normalize(o.normal);
    let enter = dot(n, dir) < 0.0;
    if !enter { n = -n; }
    // Inside the wall the ray leans towards the normal. A wall the straight ray would cross in a
    // length s the bent one crosses in s cos(in) / cos(inside), and per unit of that it goes
    // sideways by the part of its direction across the straight one.
    let inside = refract(dir, n, 1.0 / TRANS_IOR);
    let across = inside - dir * dot(inside, dir);
    let per = across * (-dot(n, dir) / max(-dot(n, inside), 0.05));
    let along = t - behind_dist(px);
    return vec4<f32>(per * select(along, -along, enter), along);
}

@fragment
fn fs_refract(@builtin(position) frag: vec4<f32>) -> @location(0) vec4<f32> {
    let px = vec2<i32>(frag.xy);
    let b = textureLoad(bent, px, 0);
    if b.a > 30000.0 { discard; }
    let reach = behind_dist(px);
    let dir = normalize(world_at(frag.xy, 0.5) - g.eye.xyz);
    // A part left open, or cut by an opaque one, can leave a face without its pair.
    var shift = b.xyz;
    let len = length(shift);
    if len > 20.0 { shift *= 20.0 / len; }
    let c = g.view_proj * vec4<f32>(g.eye.xyz + dir * reach + shift, 1.0);
    let uv = c.xy / c.w * vec2<f32>(0.5, -0.5) + 0.5;
    var at = frag.xy / g.res.xy;
    if c.w > 0.0 && all(uv > vec2<f32>(0.0)) && all(uv < vec2<f32>(1.0)) {
        // What stands in front of the glass is not seen through it.
        let q = vec2<i32>(uv * g.res.xy);
        if behind_dist(q) > reach + b.a { at = uv; }
    }
    return vec4<f32>(textureSampleLevel(behind, samp, at, 0.0).rgb, 1.0);
}

// ---------------------------------------------------------------- resolve

@group(0) @binding(0) var<uniform> r: Resolve;
@group(0) @binding(1) var src: texture_2d<f32>;
@group(0) @binding(2) var src_samp: sampler;

struct Resolve {
    // view width, view height, exposure multiplier, 1 to encode sRGB here
    p: vec4<f32>,
    // xy: the view's corner in its target.
    q: vec4<f32>,
};

@fragment
fn fs_copy(@builtin(position) frag: vec4<f32>) -> @location(0) vec4<f32> {
    return textureLoad(src, vec2<i32>(frag.xy), 0);
}

fn pbr_neutral(input: vec3<f32>) -> vec3<f32> {
    let start = 0.8 - 0.04;
    let desat = 0.15;
    var c = input;
    let x = min(c.r, min(c.g, c.b));
    let offset = select(0.04, x - 6.25 * x * x, x < 0.08);
    c -= offset;
    let peak = max(c.r, max(c.g, c.b));
    if peak < start { return c; }
    let d = 1.0 - start;
    let new_peak = 1.0 - d * d / (peak + d - start);
    c *= new_peak / peak;
    let t = 1.0 - 1.0 / (desat * (peak - new_peak) + 1.0);
    return mix(c, vec3<f32>(new_peak), t);
}

@fragment
fn fs_tone(@builtin(position) frag: vec4<f32>) -> @location(0) vec4<f32> {
    let uv = (frag.xy - r.q.xy) / r.p.xy;
    let c = textureSampleLevel(src, src_samp, uv, 0.0).rgb * r.p.z;
    let out = clamp(pbr_neutral(c), vec3<f32>(0.0), vec3<f32>(1.0));
    return vec4<f32>(select(out, linear_to_srgb(out), r.p.w > 0.5), 1.0);
}
