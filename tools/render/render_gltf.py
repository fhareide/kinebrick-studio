"""Photoreal render of a Kinebrick Studio `.glb` export with Blender Cycles (spike).

Cycles is the open-source path tracer that BrickLink Studio's "Eyesight" renderer is a fork of
(Eyesight's licence file: "based on Cycles v1.9.0"). The app exports the posed model
(`kinebrick-studio model.ldr --export-gltf model.glb`); this script swaps in LEGO materials by the
LDraw finish encoded in each material name (`ld<code>|<finish>`), lights it and renders.

An output ending in .mp4/.mkv/.webm renders a video: the mechanism animation in the file (export
with `--anim S`), and/or a camera orbit (`--turntable`). With `--sequence`, the same frames go to
numbered PNGs named after the output (`out.png` gives `out_0000.png`, `out_0001.png`, ...; with
alpha under `--transparent`). Otherwise one still image (`--frame N`).

    blender -b --factory-startup -P tools/render/render_gltf.py -- model.glb out.png|out.mp4
        [--samples 128] [--size 1600x1200] [--yaw 35] [--pitch 25] [--hdri studio] [--cpu]
        [--fps 30] [--seconds S] [--turntable] [--frame N] [--transparent] [--blend out.blend]
        [--eye X,Y,Z --target X,Y,Z [--fov DEG]] [--camera-path frames.json] [--view-dir X,Y,Z] [--gap MM] [--round LDU]
        [--wear 0..1] [--prints 0..1] [--sequence]

The camera is the app's view (`--eye`/`--target` in Blender space, metres; `--fov` vertical), or
fitted to the model looking along `--view-dir` (target to eye), or `--yaw`/`--pitch`.
`--camera-path` moves it over a video: a JSON list with each frame's eye and target, as the
app's camera track has them.

Real bricks never quite touch: `--gap` shrinks every part by that much (mm, default 0.2) about its
middle, so a thin dark line shows where two meet. `--round` rounds the edges in the shading
(LDU, default 0.5; 0 for sharp LDraw edges).

Real parts are not flawless: `--wear` (0 to 1, default 0: none) varies each part's gloss in
patches and gives its surface a faint grain; `--prints` (0 to 1, default 0: none) leaves a few
fingerprints, smudges of ridged whorls that dull the gloss where they are. Both are procedural,
mapped triplanar (flat on each face, never stretched) and differ from part to part.

The lights light the model but are not seen by the camera: the backdrop is a plain studio grey
(or transparent). Colours go through Khronos PBR Neutral, which keeps saturated colours as they
are (AgX greys them), or Standard on a Blender without it.
"""

import argparse
import json
import math
import os
import sys
import time

import bpy
from mathutils import Euler, Vector


def vec(text):
    return Vector(float(v) for v in text.split(","))


def parse_args():
    argv = sys.argv[sys.argv.index("--") + 1 :] if "--" in sys.argv else []
    p = argparse.ArgumentParser()
    p.add_argument("model")
    p.add_argument("out")
    p.add_argument("--samples", type=int, default=128)
    p.add_argument("--size", default="1600x1200")
    p.add_argument("--yaw", type=float, default=35.0, help="camera azimuth, degrees")
    p.add_argument("--pitch", type=float, default=25.0, help="camera elevation, degrees")
    p.add_argument("--hdri", default="studio", help="a Blender studio light (studio, city, forest, ...)")
    p.add_argument("--fps", type=int, default=30, help="must match the export's --fps")
    p.add_argument("--seconds", type=float, help="video length (default: the animation, or 8 s)")
    p.add_argument("--turntable", action="store_true", help="orbit the camera once over the video")
    p.add_argument("--camera-path", help="JSON: each frame's [eye X,Y,Z, target X,Y,Z] (Blender space, metres), keyed in turn")
    p.add_argument("--sequence", action="store_true", help="the frames as numbered PNGs named after the output")
    p.add_argument("--frame", type=int, help="frame to render for a still (default: the first)")
    p.add_argument("--eye", type=vec, help="camera position X,Y,Z (Blender space, metres)")
    p.add_argument("--target", type=vec, help="point the camera looks at")
    p.add_argument("--fov", type=float, default=40.0, help="vertical field of view with --eye, degrees")
    p.add_argument("--view-dir", type=vec, help="fit the model, looking from this direction")
    p.add_argument("--transparent", action="store_true", help="no backdrop; the floor only catches shadows")
    p.add_argument("--gap", type=float, default=0.2, help="gap between parts, mm (0: none)")
    p.add_argument("--round", type=float, default=0.5, help="edge rounding radius, LDU (0: sharp)")
    p.add_argument("--exposure", type=float, default=-0.8, help="stops (PBR Neutral keeps highlights bright)")
    p.add_argument("--wear", type=float, default=0.0, help="surface imperfections, 0 (none) to 1")
    p.add_argument("--prints", type=float, default=0.0, help="fingerprints, 0 (none) to 1 (strong)")
    p.add_argument("--cpu", action="store_true")
    p.add_argument("--blend", help="also save the scene as a .blend for inspection")
    return p.parse_args(argv)


def use_gpu(scene):
    prefs = bpy.context.preferences.addons["cycles"].preferences
    for kind in ("OPTIX", "CUDA", "HIP", "ONEAPI", "METAL"):
        try:
            prefs.compute_device_type = kind
        except TypeError:
            continue
        prefs.get_devices()
        gpus = [d for d in prefs.devices if d.type == kind]
        if gpus:
            for d in prefs.devices:
                d.use = d.type == kind
            scene.cycles.device = "GPU"
            return f"{kind}: " + ", ".join(d.name for d in gpus)
    return "CPU"


# Principled BSDF settings per LDraw finish. Solid ABS is a slightly glossy dielectric; trans parts
# are clear polycarbonate.
FINISHES = {
    "plain": {"Roughness": 0.22},
    "trans": {"Roughness": 0.03, "Transmission Weight": 1.0, "IOR": 1.585},
    "chrome": {"Metallic": 1.0, "Roughness": 0.08},
    "metal": {"Metallic": 1.0, "Roughness": 0.3},
    "matte_metallic": {"Metallic": 0.8, "Roughness": 0.45},
    "pearl": {"Metallic": 0.55, "Roughness": 0.3},
    "rubber": {"Roughness": 0.75, "Specular IOR Level": 0.25},
    "glitter": {"Roughness": 0.05, "Transmission Weight": 1.0, "IOR": 1.585},
    "speckle": {"Metallic": 0.4, "Roughness": 0.35},
    "fabric": {"Roughness": 0.9, "Sheen Weight": 0.5},
}


# The glTF export is in metres: one LDU is 0.4 mm.
METRES_PER_LDU = 0.0004


def imperfect(nt, bsdf, normal, wear, prints, unit):
    """Wear and fingerprints. Wear: gloss varying in patches and a faint grain (0 to 1). Prints
    (0 to 1, their strength): a few smudges of ridged whorls that dull the gloss where they are.
    Each pattern is drawn flat on the three axis planes and blended by how squarely the surface
    faces each (triplanar), so a print lies flat on a face, unstretched, whichever way it turns.
    In the part's own coordinates (metres; `unit` is metres per mesh unit, as the importer keeps
    the meshes in LDU under an object scale), shifted by the part's random value so no two parts
    look alike. Returns the normal to use."""
    n, ln = nt.nodes, nt.links
    tc = n.new("ShaderNodeTexCoord")
    info = n.new("ShaderNodeObjectInfo")

    def math(op, a, b):
        m = n.new("ShaderNodeMath")
        m.operation = op
        for i, v in enumerate((a, b)):
            if isinstance(v, (int, float)):
                m.inputs[i].default_value = v
            else:
                ln.new(v, m.inputs[i])
        return m.outputs["Value"]

    def ramp(fac, lo, hi):
        r = n.new("ShaderNodeMapRange")
        r.inputs["From Min"].default_value, r.inputs["From Max"].default_value = lo, hi
        r.clamp = True
        ln.new(fac, r.inputs["Value"])
        return r.outputs["Result"]

    # The part's coordinates in metres, shifted by its random value.
    metres = n.new("ShaderNodeVectorMath")
    metres.operation = "SCALE"
    metres.inputs["Scale"].default_value = unit
    ln.new(tc.outputs["Object"], metres.inputs[0])
    shift = n.new("ShaderNodeVectorMath")
    shift.operation = "MULTIPLY"
    shift.inputs[1].default_value = (101.0, 57.0, 89.0)
    ln.new(info.outputs["Random"], shift.inputs[0])
    co = n.new("ShaderNodeVectorMath")
    co.operation = "ADD"
    ln.new(metres.outputs["Vector"], co.inputs[0])
    ln.new(shift.outputs["Vector"], co.inputs[1])
    c = n.new("ShaderNodeSeparateXYZ")
    ln.new(co.outputs["Vector"], c.inputs[0])

    # The three planes (facing X, Y, Z) and their weights: |normal|^4, summing to one.
    planes = []
    for a, b in (("Y", "Z"), ("X", "Z"), ("X", "Y")):
        v = n.new("ShaderNodeCombineXYZ")
        ln.new(c.outputs[a], v.inputs["X"])
        ln.new(c.outputs[b], v.inputs["Y"])
        planes.append(v.outputs["Vector"])
    nrm = n.new("ShaderNodeSeparateXYZ")
    ln.new(tc.outputs["Normal"], nrm.inputs[0])
    raw = [math("POWER", math("ABSOLUTE", nrm.outputs[k], 0.0), 4.0) for k in "XYZ"]
    total = math("ADD", math("ADD", raw[0], raw[1]), raw[2])
    weights = [math("DIVIDE", w, total) for w in raw]

    def triplanar(layer):
        """`layer(vector)` gives float outputs for one plane; each is blended over the three."""
        per_plane = [layer(v) for v in planes]
        out = []
        for k in range(len(per_plane[0])):
            terms = [math("MULTIPLY", per_plane[i][k], weights[i]) for i in range(3)]
            out.append(math("ADD", math("ADD", terms[0], terms[1]), terms[2]))
        return out

    def noise(vec, scale, detail):
        t = n.new("ShaderNodeTexNoise")
        t.noise_dimensions = "2D"
        t.inputs["Scale"].default_value = scale
        t.inputs["Detail"].default_value = detail
        ln.new(vec, t.inputs["Vector"])
        return t.outputs["Fac"]

    def wear_layer(vec):
        # Gloss in patches a few mm across, and a grain finer than a hair.
        return ramp(noise(vec, 250.0, 3.0), 0.3, 0.7), noise(vec, 3000.0, 6.0)

    def print_layer(vec):
        # Fingertip-sized cells, about one in three touched; within one, a ragged smudge with
        # whorls round the cell's point.
        cells = n.new("ShaderNodeTexVoronoi")
        cells.voronoi_dimensions = "2D"
        cells.inputs["Scale"].default_value = 60.0
        ln.new(vec, cells.inputs["Vector"])
        chosen = ramp(cells.outputs["Color"], 0.56, 0.58)
        touched = math("MULTIPLY", chosen, ramp(noise(vec, 140.0, 3.0), 0.47, 0.56))
        rel = n.new("ShaderNodeVectorMath")
        rel.operation = "SUBTRACT"
        ln.new(vec, rel.inputs[0])
        ln.new(cells.outputs["Position"], rel.inputs[1])
        rings = n.new("ShaderNodeTexWave")
        rings.wave_type = "RINGS"
        rings.inputs["Scale"].default_value = 1800.0
        rings.inputs["Distortion"].default_value = 3.0
        rings.inputs["Detail"].default_value = 2.0
        ln.new(rel.outputs["Vector"], rings.inputs["Vector"])
        return touched, ramp(rings.outputs["Fac"], 0.4, 0.65)

    base = bsdf.inputs["Roughness"].default_value
    rough, height = base, None
    if wear > 0:
        patches, grain = triplanar(wear_layer)
        # From a little glossier to clearly duller.
        rough = math("ADD", base * (1 - 0.35 * wear), math("MULTIPLY", patches, base * 0.95 * wear + 0.04 * wear))
        height = math("MULTIPLY", grain, 0.12 * wear)
    if prints > 0:
        touched, ridges = triplanar(print_layer)
        smudge = math("MULTIPLY", touched, math("ADD", math("MULTIPLY", ridges, 0.7), 0.3))
        rough = math("ADD", rough, math("MULTIPLY", smudge, 0.6 * prints))
        lift = math("MULTIPLY", math("MULTIPLY", touched, ridges), 0.3 * prints)
        height = lift if height is None else math("ADD", height, lift)
    if isinstance(rough, float):
        bsdf.inputs["Roughness"].default_value = rough
    else:
        ln.new(math("MINIMUM", rough, 0.95), bsdf.inputs["Roughness"])
    if height is None:
        return normal
    bump = n.new("ShaderNodeBump")
    bump.inputs["Strength"].default_value = 1.0
    bump.inputs["Distance"].default_value = 0.00002
    ln.new(height, bump.inputs["Height"])
    if normal is not None:
        ln.new(normal, bump.inputs["Normal"])
    return bump.outputs["Normal"]


def lego_material(name, colour, alpha, round_ldu, wear=0.0, prints=0.0, unit=1.0):
    finish = name.split("|", 1)[1] if "|" in name else "plain"
    if alpha < 0.99 and finish == "plain":
        finish = "trans"
    m = bpy.data.materials.new(f"lego {name}")
    m.use_nodes = True
    nt = m.node_tree
    bsdf = nt.nodes["Principled BSDF"]
    bsdf.inputs["Base Color"].default_value = (*colour, 1.0)
    for k, v in FINISHES.get(finish, FINISHES["plain"]).items():
        if k in bsdf.inputs:
            bsdf.inputs[k].default_value = v
    # LDraw geometry has sharp edges; a bevel normal gives moulded parts their edge highlights.
    normal = None
    if round_ldu > 0:
        bevel = nt.nodes.new("ShaderNodeBevel")
        bevel.inputs["Radius"].default_value = round_ldu * METRES_PER_LDU
        bevel.samples = 4
        normal = bevel.outputs["Normal"]
    if (wear > 0 or prints > 0) and finish not in ("fabric", "chrome"):
        normal = imperfect(nt, bsdf, normal, wear, prints, unit)
    if normal is not None:
        nt.links.new(normal, bsdf.inputs["Normal"])
    return m


def gaps(gap_mm):
    """Shrinks every part's mesh by `gap_mm` along each of its axes, about the middle of its box:
    where two parts meet, a gap of that width opens (as between real bricks). Parts share meshes
    (one per part file), each is shrunk once. Returns how many."""
    # In mesh units: the meshes are in LDU under an object scale.
    gap = gap_mm / 1000.0 / mesh_unit()
    if gap <= 0:
        return 0
    done = 0
    for me in {o.data for o in bpy.data.objects if o.type == "MESH"}:
        if not me.vertices:
            continue
        lo = Vector(map(min, *(v.co for v in me.vertices)))
        hi = Vector(map(max, *(v.co for v in me.vertices)))
        size, mid = hi - lo, (lo + hi) / 2
        # Thin parts (a tile's sides, a minifig accessory) are not squeezed to nothing.
        scale = Vector(1.0 - gap / s if s > 4 * gap else 1.0 for s in size)
        for v in me.vertices:
            v.co = mid + (v.co - mid) * scale
        done += 1
    return done


def mesh_unit():
    """Metres per mesh unit: the importer keeps each part's mesh in LDU under an object scale."""
    ob = next((o for o in bpy.data.objects if o.type == "MESH"), None)
    return ob.matrix_world.to_scale().x if ob else 1.0


def replace_materials(round_ldu, wear=0.0, prints=0.0):
    unit = mesh_unit()
    cache = {}
    for mat in list(bpy.data.materials):
        if not (mat.name.startswith("ld") or mat.name.startswith("rgb")) or not mat.use_nodes:
            continue
        src = next((n for n in mat.node_tree.nodes if n.type == "BSDF_PRINCIPLED"), None)
        if src is None:
            continue
        colour = tuple(src.inputs["Base Color"].default_value)[:3]
        alpha = src.inputs["Alpha"].default_value
        cache[mat.name] = lego_material(mat.name, colour, alpha, round_ldu, wear, prints, unit)
    for ob in bpy.data.objects:
        for slot in ob.material_slots:
            if slot.material and slot.material.name in cache:
                slot.material = cache[slot.material.name]
    for ob in {o.data for o in bpy.data.objects if o.type == "MESH"}:
        for i, m in enumerate(ob.materials):
            if m and m.name in cache:
                ob.materials[i] = cache[m.name]
    return len(cache)


def bounds():
    lo, hi = Vector((1e9,) * 3), Vector((-1e9,) * 3)
    for ob in bpy.data.objects:
        if ob.type != "MESH":
            continue
        for c in ob.bound_box:
            w = ob.matrix_world @ Vector(c)
            lo, hi = Vector(map(min, lo, w)), Vector(map(max, hi, w))
    return lo, hi


def animation_end():
    """Last frame of the imported mechanism animation (0 if none)."""
    ends = [o.animation_data.action.frame_range[1] for o in bpy.data.objects if o.animation_data and o.animation_data.action]
    return int(math.ceil(max(ends))) if ends else 0


def swept_bounds(scene):
    """Bounds over the whole frame range, so moving parts stay in shot."""
    lo, hi = Vector((1e9,) * 3), Vector((-1e9,) * 3)
    span = scene.frame_end - scene.frame_start
    for f in sorted({scene.frame_start + span * i // 8 for i in range(9)}):
        scene.frame_set(f)
        l, h = bounds()
        lo, hi = Vector(map(min, lo, l)), Vector(map(max, hi, h))
    scene.frame_set(scene.frame_start)
    return lo, hi


def set_video(scene):
    im = scene.render.image_settings
    if hasattr(im, "media_type"):  # Blender 5
        im.media_type = "VIDEO"
    im.file_format = "FFMPEG"
    ff = scene.render.ffmpeg
    ff.format, ff.codec = "MPEG4", "H264"
    ff.constant_rate_factor, ff.ffmpeg_preset = "HIGH", "GOOD"


def stage(a, scene):
    lo, hi = swept_bounds(scene)
    centre, size = (lo + hi) / 2, (hi - lo).length
    if a.turntable and a.eye is None:
        # Fit the camera to the model's footprint in every direction.
        r = max((Vector((x, y, 0)) - Vector((centre.x, centre.y, 0))).length for x in (lo.x, hi.x) for y in (lo.y, hi.y))
        lo = Vector((centre.x - r, centre.y - r, lo.z))
        hi = Vector((centre.x + r, centre.y + r, hi.z))

    # Floor: a large, slightly glossy white plane just under the model.
    bpy.ops.mesh.primitive_plane_add(size=size * 20, location=(centre.x, centre.y, lo.z - 0.0001))
    floor = bpy.context.object
    fm = bpy.data.materials.new("floor")
    fm.use_nodes = True
    b = fm.node_tree.nodes["Principled BSDF"]
    b.inputs["Base Color"].default_value = (0.8, 0.8, 0.8, 1.0)
    b.inputs["Roughness"].default_value = 0.45
    floor.data.materials.append(fm)
    if a.transparent:
        floor.is_shadow_catcher = True
        scene.render.film_transparent = True

    # Image-based light plus a soft key light for shadows.
    world = bpy.data.worlds.new("world")
    scene.world = world
    world.use_nodes = True
    env = world.node_tree.nodes.new("ShaderNodeTexEnvironment")
    hdri = os.path.join(bpy.utils.system_resource("DATAFILES"), "studiolights", "world", f"{a.hdri}.exr")
    env.image = bpy.data.images.load(hdri)
    wn, wl = world.node_tree.nodes, world.node_tree.links
    bg = wn["Background"]
    bg.inputs["Strength"].default_value = 0.5
    wl.new(env.outputs["Color"], bg.inputs["Color"])
    # The camera sees a plain studio grey, not the light's lamps and softboxes.
    backdrop = wn.new("ShaderNodeBackground")
    backdrop.inputs["Color"].default_value = (0.42, 0.42, 0.42, 1.0)
    path = wn.new("ShaderNodeLightPath")
    mix = wn.new("ShaderNodeMixShader")
    wl.new(path.outputs["Is Camera Ray"], mix.inputs["Fac"])
    wl.new(bg.outputs["Background"], mix.inputs[1])
    wl.new(backdrop.outputs["Background"], mix.inputs[2])
    wl.new(mix.outputs["Shader"], wn["World Output"].inputs["Surface"])

    key = bpy.data.lights.new("key", "AREA")
    key.energy = 250 * size * size
    key.size = size
    key_ob = bpy.data.objects.new("key", key)
    scene.collection.objects.link(key_ob)
    key_ob.location = centre + Vector((-size, -size * 0.6, size * 1.4))
    key_ob.rotation_euler = (centre - key_ob.location).to_track_quat("-Z", "Y").to_euler()
    key_ob.visible_camera = False  # it lights the model; the picture shows no lamp

    cam_data = bpy.data.cameras.new("camera")
    cam_data.lens = 70
    cam = bpy.data.objects.new("camera", cam_data)
    scene.collection.objects.link(cam)
    scene.camera = cam
    pivot_at = centre
    if a.eye is not None:
        # The app's own view, as it is on screen.
        target = a.target if a.target is not None else centre
        cam.location = a.eye
        cam.rotation_euler = (target - a.eye).to_track_quat("-Z", "Y").to_euler()
        cam_data.sensor_fit = "VERTICAL"
        cam_data.angle_y = math.radians(a.fov)
        pivot_at = target
        dist = (a.eye - target).length
        cam_data.clip_start, cam_data.clip_end = dist * 0.002, dist + size * 100
    else:
        if a.view_dir is not None:
            cam.rotation_euler = (-a.view_dir).to_track_quat("-Z", "Y").to_euler()
        else:
            yaw, pitch = math.radians(a.yaw), math.radians(a.pitch)
            cam.rotation_euler = Euler((math.pi / 2 - pitch, 0.0, math.pi / 2 + yaw), "XYZ")
        corners = [Vector((x, y, z)) for x in (lo.x, hi.x) for y in (lo.y, hi.y) for z in (lo.z, hi.z)]
        bpy.context.view_layer.update()
        loc, _ = cam.camera_fit_coords(bpy.context.evaluated_depsgraph_get(), [c for v in corners for c in v])
        cam.location = centre + (loc - centre) * 1.08  # a little border
        cam_data.clip_start, cam_data.clip_end = size * 0.01, size * 100

    if a.camera_path and not a.turntable:
        # The app's camera track: the camera keyed at every frame, looking at its target.
        with open(a.camera_path) as f:
            frames = json.load(f)
        cam.rotation_mode = "QUATERNION"
        far = 0.0
        for i, v in enumerate(frames):
            eye, target = Vector(v[0:3]), Vector(v[3:6])
            cam.location = eye
            cam.rotation_quaternion = (target - eye).to_track_quat("-Z", "Y")
            cam.keyframe_insert("location", frame=scene.frame_start + i)
            cam.keyframe_insert("rotation_quaternion", frame=scene.frame_start + i)
            far = max(far, (eye - target).length)
        cam_data.clip_start, cam_data.clip_end = far * 0.002, far + size * 100

    if a.turntable:
        pivot = bpy.data.objects.new("pivot", None)
        scene.collection.objects.link(pivot)
        pivot.location = pivot_at
        bpy.context.view_layer.update()
        cam.parent = pivot
        cam.matrix_parent_inverse = pivot.matrix_world.inverted()
        # One full turn; the frame after the last would equal the first, so the video loops.
        bpy.context.preferences.edit.keyframe_new_interpolation_type = "LINEAR"
        pivot.rotation_euler.z = 0.0
        pivot.keyframe_insert("rotation_euler", index=2, frame=scene.frame_start)
        pivot.rotation_euler.z = 2 * math.pi
        pivot.keyframe_insert("rotation_euler", index=2, frame=scene.frame_end + 1)


def progress(scene, video):
    """Prints `[progress] <frame done> <frames> <sample> <samples>` lines for the app."""
    total = scene.frame_end - scene.frame_start + 1 if video else 1
    state = {"done": 0}

    def stats(text):
        if "Sample " in text:
            cur = text.split("Sample ", 1)[1].split()[0]
            if "/" in cur:
                n, of = cur.split("/", 1)
                print(f"[progress] {state['done']} {total} {n} {of.rstrip(',|')}", flush=True)

    def written(_scene, *_):
        state["done"] += 1
        print(f"[progress] {state['done']} {total} 0 0", flush=True)

    bpy.app.handlers.render_stats.append(stats)
    bpy.app.handlers.render_write.append(written)


def main():
    a = parse_args()
    bpy.ops.wm.read_factory_settings(use_empty=True)
    scene = bpy.context.scene
    scene.render.fps = a.fps  # the glTF importer turns key times into frames at this rate
    video = os.path.splitext(a.out)[1].lower() in (".mp4", ".mkv", ".webm")
    animated = video or a.sequence
    t = time.time()
    bpy.ops.import_scene.gltf(filepath=os.path.abspath(a.model))
    parts = sum(1 for o in bpy.data.objects if o.type == "MESH")
    n = replace_materials(a.round, max(0.0, min(1.0, a.wear)), max(0.0, min(1.0, a.prints)))
    shrunk = gaps(a.gap)
    print(f"[render] imported {parts} parts, {n} colours in {time.time() - t:.1f} s; {shrunk} meshes {a.gap} mm apart")

    end = animation_end()
    scene.frame_start = 0
    scene.frame_end = round(a.seconds * a.fps) - 1 if a.seconds else (end or 8 * a.fps - 1)
    print(f"[render] mechanism animation: {end + 1 if end else 0} frames")
    w, h = (int(v) for v in a.size.lower().split("x"))
    scene.render.resolution_x, scene.render.resolution_y = w, h
    scene.render.resolution_percentage = 100
    stage(a, scene)

    scene.render.engine = "CYCLES"
    device = "CPU" if a.cpu else use_gpu(scene)
    scene.cycles.samples = a.samples
    scene.cycles.use_denoising = True
    scene.cycles.max_bounces = 16
    scene.cycles.transmission_bounces = 16
    # Khronos PBR Neutral keeps saturated colours (AgX and Filmic grey them); Standard before 4.2.
    try:
        scene.view_settings.view_transform = "Khronos PBR Neutral"
    except TypeError:
        scene.view_settings.view_transform = "Standard"
    scene.view_settings.look = "None"
    scene.view_settings.exposure = a.exposure
    scene.render.use_persistent_data = True  # keep the BVH and textures between frames
    if video:
        set_video(scene)
    else:
        scene.render.image_settings.file_format = "PNG"
        scene.render.image_settings.color_mode = "RGBA" if a.transparent else "RGB"
        if not a.sequence:
            scene.frame_set(a.frame if a.frame is not None else scene.frame_start)
    # A sequence's frames: out_0000.png, out_0001.png, ... (Blender fills in the #s and adds .png).
    stem = os.path.splitext(os.path.abspath(a.out))[0]
    scene.render.filepath = stem + "_####" if a.sequence else os.path.abspath(a.out)
    if a.blend:
        bpy.ops.wm.save_as_mainfile(filepath=os.path.abspath(a.blend))

    progress(scene, animated)
    print("[phase] render", flush=True)
    t = time.time()
    if animated:
        bpy.ops.render.render(animation=True)
        n = scene.frame_end - scene.frame_start + 1
        what = f"{n} frames ({n / a.fps:.1f} s at {a.fps} fps)"
    else:
        bpy.ops.render.render(write_still=True)
        what = "still"
    print(f"[render] {what}, {w}x{h}, {a.samples} samples on {device}: {time.time() - t:.1f} s -> {a.out}", flush=True)


main()
