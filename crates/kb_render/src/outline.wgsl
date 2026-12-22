// Outline of a set of instances (plan build-helpers.md, B1): a line along the silhouette of the
// parts flagged INST_OUTLINE, drawn after the scene from the pick ids it left. Only what is seen
// is outlined, as in Blender's viewport.

@group(0) @binding(0) var pick_tex: texture_2d<u32>;
// One bit per pick id (instance index + 1).
@group(0) @binding(1) var<storage, read> bits: array<u32>;

struct Params {
    colour: vec4<f32>,
    // The viewport in target pixels: x0, y0, x1, y1.
    rect: vec4<f32>,
};
@group(0) @binding(2) var<uniform> p: Params;

@vertex
fn vs_full(@builtin(vertex_index) i: u32) -> @builtin(position) vec4<f32> {
    let x = f32((i << 1u) & 2u);
    let y = f32(i & 2u);
    return vec4<f32>(x * 2.0 - 1.0, 1.0 - y * 2.0, 0.0, 1.0);
}

fn marked(c: vec2<i32>) -> bool {
    if c.x < i32(p.rect.x) || c.y < i32(p.rect.y) || c.x >= i32(p.rect.z) || c.y >= i32(p.rect.w) {
        return false;
    }
    let id = textureLoad(pick_tex, c, 0).r;
    let w = id >> 5u;
    if id == 0u || w >= arrayLength(&bits) {
        return false;
    }
    return ((bits[w] >> (id & 31u)) & 1u) != 0u;
}

@fragment
fn fs_outline(@builtin(position) pos: vec4<f32>) -> @location(0) vec4<f32> {
    let c = vec2<i32>(pos.xy);
    // How many of the 13 pixels of a small disc are marked. About half is the silhouette, and
    // the count changes gradually along its stairs: a line about 2 px wide on both sides of it,
    // soft at the rim, as smooth as the multisampled scene under it.
    var n = 0;
    for (var dy = -2; dy <= 2; dy++) {
        for (var dx = -2; dx <= 2; dx++) {
            if dx * dx + dy * dy <= 4 && marked(c + vec2<i32>(dx, dy)) {
                n += 1;
            }
        }
    }
    let a = min((1.0 - abs(f32(n) / 6.5 - 1.0)) * 1.7, 1.0);
    if a <= 0.0 {
        discard;
    }
    return vec4<f32>(p.colour.rgb, a);
}
