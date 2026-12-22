// kinebrick-render: renders Kinebrick Studio's .glb export with Cycles, as
// tools/render/render_gltf.py does with Blender (the same arguments, materials, lights, camera
// and `[progress]` lines), without Blender.
//
//   kinebrick-render model.glb out.png [--samples 128] [--size 1600x1200] [--yaw 35] [--pitch 25]
//       [--hdri studio] [--hdri-dir DIR] [--cpu] [--fps 30] [--seconds S] [--turntable]
//       [--frame N] [--sequence] [--transparent] [--eye X,Y,Z --target X,Y,Z [--fov DEG]]
//       [--camera-path frames.json] [--view-dir X,Y,Z] [--gap MM] [--round LDU] [--exposure EV]
//       [--cache DIR] [--list-devices]
//
// A still writes `out.png`; `--sequence` writes the frames as out_0000.png, out_0001.png, ...
// (the app makes the video from them). `--wear` and `--prints` are accepted and ignored: those
// are only in the Blender route so far.

#include "glb.h"
#include "tonemap.h"

#include "device/device.h"
#include "scene/background.h"
#include "scene/camera.h"
#include "scene/film.h"
#include "scene/integrator.h"
#include "scene/light.h"
#include "scene/mesh.h"
#include "scene/object.h"
#include "scene/pass.h"
#include "scene/scene.h"
#include "scene/shader.h"
#include "scene/shader_graph.h"
#include "scene/shader_nodes.h"
#include "session/buffers.h"
#include "session/output_driver.h"
#include "session/session.h"
#include "util/log.h"
#include "util/path.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <map>
#include <optional>
#include <sstream>
#include <string>
#include <vector>

using namespace ccl;

namespace {

constexpr float METRES_PER_LDU = 0.0004f;
constexpr float PI = 3.14159265358979f;

struct V3 {
  float x = 0, y = 0, z = 0;
  V3 operator+(V3 o) const { return {x + o.x, y + o.y, z + o.z}; }
  V3 operator-(V3 o) const { return {x - o.x, y - o.y, z - o.z}; }
  V3 operator*(float s) const { return {x * s, y * s, z * s}; }
  float dot(V3 o) const { return x * o.x + y * o.y + z * o.z; }
  V3 cross(V3 o) const { return {y * o.z - z * o.y, z * o.x - x * o.z, x * o.y - y * o.x}; }
  float len() const { return std::sqrt(dot(*this)); }
  V3 norm() const
  {
    const float l = len();
    return l > 0 ? *this * (1 / l) : V3{0, 0, 1};
  }
};

struct Args {
  std::string model, out, hdri = "studio", hdri_dir, camera_path, cache;
  int samples = 128, width = 1600, height = 1200, fps = 30;
  float yaw = 35, pitch = 25, fov = 40, gap = 0.2f, round = 0.5f, exposure = -0.8f;
  std::optional<float> seconds;
  std::optional<int> frame;
  std::optional<V3> eye, target, view_dir;
  bool turntable = false, sequence = false, transparent = false, cpu = false, list = false;
};

V3 parse_vec(const char *s)
{
  V3 v;
  std::sscanf(s, "%f,%f,%f", &v.x, &v.y, &v.z);
  return v;
}

bool parse(int argc, char **argv, Args &a)
{
  std::vector<std::string> pos;
  for (int i = 1; i < argc; i++) {
    // `--opt value` or `--opt=value` (the app uses the latter for values starting with '-').
    std::string k = argv[i], inline_val;
    bool has_inline = false;
    if (const auto eq = k.find('='); k.rfind("--", 0) == 0 && eq != std::string::npos) {
      inline_val = k.substr(eq + 1);
      k = k.substr(0, eq);
      has_inline = true;
    }
    auto val = [&]() -> const char * { return has_inline ? inline_val.c_str() : i + 1 < argc ? argv[++i] : ""; };
    if (k == "--samples") a.samples = std::atoi(val());
    else if (k == "--size") std::sscanf(val(), "%dx%d", &a.width, &a.height);
    else if (k == "--yaw") a.yaw = float(std::atof(val()));
    else if (k == "--pitch") a.pitch = float(std::atof(val()));
    else if (k == "--hdri") a.hdri = val();
    else if (k == "--hdri-dir") a.hdri_dir = val();
    else if (k == "--fps") a.fps = std::max(1, std::atoi(val()));
    else if (k == "--seconds") a.seconds = float(std::atof(val()));
    else if (k == "--turntable") a.turntable = true;
    else if (k == "--camera-path") a.camera_path = val();
    else if (k == "--sequence") a.sequence = true;
    else if (k == "--frame") a.frame = std::atoi(val());
    else if (k == "--eye") a.eye = parse_vec(val());
    else if (k == "--target") a.target = parse_vec(val());
    else if (k == "--fov") a.fov = float(std::atof(val()));
    else if (k == "--view-dir") a.view_dir = parse_vec(val());
    else if (k == "--transparent") a.transparent = true;
    else if (k == "--gap") a.gap = float(std::atof(val()));
    else if (k == "--round") a.round = float(std::atof(val()));
    else if (k == "--exposure") a.exposure = float(std::atof(val()));
    else if (k == "--wear" || k == "--prints" || k == "--blend") val();
    else if (k == "--cpu") a.cpu = true;
    else if (k == "--cache") a.cache = val();
    else if (k == "--list-devices") a.list = true;
    else if (k.rfind("--", 0) == 0) {
      std::fprintf(stderr, "kinebrick-render: unknown option %s\n", k.c_str());
      return false;
    }
    else pos.push_back(k);
  }
  if (a.list) {
    return true;
  }
  if (pos.size() != 2 || a.width <= 0 || a.height <= 0 || a.samples <= 0) {
    std::fprintf(stderr, "usage: kinebrick-render model.glb out.png [options]\n");
    return false;
  }
  a.model = pos[0];
  a.out = pos[1];
  return true;
}

float3 f3(V3 v) { return make_float3(v.x, v.y, v.z); }

// Principled BSDF settings per LDraw finish (as the Blender script's FINISHES).
struct Finish {
  float roughness = 0.22f, metallic = 0, transmission = 0, ior = 1.5f, specular = 0.5f, sheen = 0;
};

Finish finish_of(const std::string &name, float alpha)
{
  std::string f = "plain";
  if (auto bar = name.find('|'); bar != std::string::npos) f = name.substr(bar + 1);
  if (alpha < 0.99f && f == "plain") f = "trans";
  Finish r;
  if (f == "trans" || f == "glitter") { r.roughness = f == "trans" ? 0.03f : 0.05f; r.transmission = 1; r.ior = 1.585f; }
  else if (f == "chrome") { r.metallic = 1; r.roughness = 0.08f; }
  else if (f == "metal") { r.metallic = 1; r.roughness = 0.3f; }
  else if (f == "matte_metallic") { r.metallic = 0.8f; r.roughness = 0.45f; }
  else if (f == "pearl") { r.metallic = 0.55f; r.roughness = 0.3f; }
  else if (f == "rubber") { r.roughness = 0.75f; r.specular = 0.25f; }
  else if (f == "speckle") { r.metallic = 0.4f; r.roughness = 0.35f; }
  else if (f == "fabric") { r.roughness = 0.9f; r.sheen = 0.5f; }
  return r;
}

Shader *lego_shader(Scene *scene, const kb::Material &m, float round_ldu)
{
  Shader *shader = scene->create_node<Shader>();
  shader->name = ustring(m.name);
  auto graph = make_unique<ShaderGraph>();
  PrincipledBsdfNode *b = graph->create_node<PrincipledBsdfNode>();
  const Finish f = finish_of(m.name, m.rgba[3]);
  b->set_base_color(make_float3(m.rgba[0], m.rgba[1], m.rgba[2]));
  b->set_roughness(f.roughness);
  b->set_metallic(f.metallic);
  b->set_transmission_weight(f.transmission);
  b->set_ior(f.ior);
  b->set_specular_ior_level(f.specular);
  b->set_sheen_weight(f.sheen);
  // LDraw geometry has sharp edges; a bevel normal gives moulded parts their edge highlights.
  if (round_ldu > 0) {
    BevelNode *bevel = graph->create_node<BevelNode>();
    bevel->set_radius(round_ldu * METRES_PER_LDU);
    bevel->set_samples(4);
    graph->connect(bevel->output("Normal"), b->input("Normal"));
  }
  graph->connect(b->output("BSDF"), graph->output()->input("Surface"));
  shader->set_graph(std::move(graph));
  shader->tag_update(scene);
  return shader;
}

Shader *plain_shader(Scene *scene, const char *name, float3 colour, float roughness)
{
  Shader *shader = scene->create_node<Shader>();
  shader->name = ustring(name);
  auto graph = make_unique<ShaderGraph>();
  PrincipledBsdfNode *b = graph->create_node<PrincipledBsdfNode>();
  b->set_base_color(colour);
  b->set_roughness(roughness);
  graph->connect(b->output("BSDF"), graph->output()->input("Surface"));
  shader->set_graph(std::move(graph));
  shader->tag_update(scene);
  return shader;
}

Transform to_transform(const kb::Mat4 &m)
{
  Transform t;
  t.x = make_float4(m[0], m[4], m[8], m[12]);
  t.y = make_float4(m[1], m[5], m[9], m[13]);
  t.z = make_float4(m[2], m[6], m[10], m[14]);
  return t;
}

// Columns right, up, and `back` (from the target towards the eye) at `pos`; Cycles' camera looks
// along its +Z, so the camera takes -back.
Transform look_at(V3 pos, V3 target, bool camera)
{
  const V3 back = (pos - target).norm();
  V3 right = V3{0, 0, 1}.cross(back);
  if (right.len() < 1e-6f) right = {1, 0, 0};
  right = right.norm();
  const V3 up = back.cross(right);
  const V3 z = camera ? back * -1 : back;
  Transform t;
  t.x = make_float4(right.x, up.x, z.x, pos.x);
  t.y = make_float4(right.y, up.y, z.y, pos.y);
  t.z = make_float4(right.z, up.z, z.z, pos.z);
  return t;
}

struct Box {
  V3 lo{1e9f, 1e9f, 1e9f}, hi{-1e9f, -1e9f, -1e9f};
  void add(V3 p)
  {
    lo = {std::min(lo.x, p.x), std::min(lo.y, p.y), std::min(lo.z, p.z)};
    hi = {std::max(hi.x, p.x), std::max(hi.y, p.y), std::max(hi.z, p.z)};
  }
  V3 centre() const { return (lo + hi) * 0.5f; }
  float size() const { return (hi - lo).len(); }
};

// The model's bounds: every mesh's box corners, placed.
void add_bounds(Box &box, const std::vector<Box> &mesh_box, const kb::Model &m, const std::vector<kb::Mat4> &world)
{
  for (size_t i = 0; i < m.instances.size(); i++) {
    const Box &b = mesh_box[m.instances[i].mesh];
    for (int c = 0; c < 8; c++) {
      const float p[3] = {c & 1 ? b.hi.x : b.lo.x, c & 2 ? b.hi.y : b.lo.y, c & 4 ? b.hi.z : b.lo.z};
      float w[3];
      kb::apply(world[i], p, w);
      box.add({w[0], w[1], w[2]});
    }
  }
}

// Receives the finished picture.
class Capture : public OutputDriver {
 public:
  std::vector<float> pixels;
  int width = 0, height = 0;
  void write_render_tile(const Tile &tile) override
  {
    if (!(tile.size == tile.full_size)) {
      return;
    }
    width = tile.size.x;
    height = tile.size.y;
    pixels.assign(size_t(width) * height * 4, 0.0f);
    tile.get_pass_pixels("combined", 4, pixels.data());
  }
};

std::string program_dir(const char *argv0)
{
  std::string p = argv0;
  const auto slash = p.find_last_of("/\\");
  return slash == std::string::npos ? std::string(".") : p.substr(0, slash);
}

// The camera track: each frame's [eye x,y,z, target x,y,z], from a JSON list of lists.
std::vector<std::pair<V3, V3>> read_camera_path(const std::string &path)
{
  std::ifstream f(path);
  std::stringstream ss;
  ss << f.rdbuf();
  const std::string s = ss.str();
  std::vector<float> nums;
  for (const char *p = s.c_str(); *p;) {
    if ((*p >= '0' && *p <= '9') || *p == '-' || *p == '.') {
      char *end;
      nums.push_back(std::strtof(p, &end));
      p = end;
    }
    else p++;
  }
  std::vector<std::pair<V3, V3>> out;
  for (size_t i = 0; i + 6 <= nums.size(); i += 6) {
    out.push_back({{nums[i], nums[i + 1], nums[i + 2]}, {nums[i + 3], nums[i + 4], nums[i + 5]}});
  }
  return out;
}

// Whether this build has kernels for a CUDA or HIP card (lib/kernel_sm_86.cubin.zst,
// kernel_compute_75.ptx.zst, kernel_gfx1030.fatbin.zst). Cycles itself only looks for the folder,
// and would otherwise try to compile them, which needs the toolkit.
bool have_kernels(DeviceType t)
{
  if (t == DEVICE_METAL) {
    return true;  // compiled from source/ on the first render
  }
  std::error_code ec;
  for (const auto &e : std::filesystem::directory_iterator(path_get("lib"), ec)) {
    const std::string n = e.path().filename().string();
    if (t == DEVICE_CUDA && (n.rfind("kernel_sm_", 0) == 0 || n.rfind("kernel_compute_", 0) == 0)) return true;
    if (t == DEVICE_HIP && n.rfind("kernel_gfx", 0) == 0) return true;
  }
  return false;
}

DeviceInfo pick_device(bool cpu, std::string &what)
{
  if (!cpu) {
    for (DeviceType t : {DEVICE_CUDA, DEVICE_HIP, DEVICE_METAL}) {
      if (!have_kernels(t)) {
        continue;
      }
      vector<DeviceInfo> found = Device::available_devices(DEVICE_MASK(t));
      if (!found.empty()) {
        what = Device::string_from_type(t) + ": ";
        for (size_t i = 0; i < found.size(); i++) what += (i ? ", " : "") + found[i].description;
        return found.size() == 1 ? found[0] : Device::get_multi_device(found, 0, false);
      }
    }
  }
  what = "CPU";
  return Device::available_devices(DEVICE_MASK_CPU).front();
}

}  // namespace

int main(int argc, char **argv)
{
  Args a;
  if (!parse(argc, argv, a)) {
    return 2;
  }
  log_init(nullptr);
  const std::string dir = program_dir(argv[0]);
  path_init(dir, a.cache.empty() ? dir : a.cache);
  if (a.list) {
    for (const DeviceInfo &d : Device::available_devices()) {
      const bool usable = d.type == DEVICE_CPU || have_kernels(d.type);
      std::printf("%s\t%s%s\n", Device::string_from_type(d.type).c_str(), d.description.c_str(), usable ? "" : "\t(no kernels in this build)");
    }
    return 0;
  }

  const auto t0 = std::chrono::steady_clock::now();
  kb::Model model;
  if (const std::string err = kb::load(a.model, model); !err.empty()) {
    std::fprintf(stderr, "kinebrick-render: %s\n", err.c_str());
    return 1;
  }

  SessionParams sp;
  sp.background = true;
  sp.samples = a.samples;
  sp.threads = 0;
  std::string device;
  sp.device = pick_device(a.cpu, device);
  SceneParams scp;
  scp.shadingsystem = SHADINGSYSTEM_SVM;
  auto session = make_unique<Session>(sp, scp);
  auto capture_owned = make_unique<Capture>();
  Capture *capture = capture_owned.get();
  session->set_output_driver(std::move(capture_owned));
  Scene *scene = session->scene.get();

  const bool video = a.sequence;
  const int anim_frames = model.animated() ? int(std::ceil(model.animation_end * a.fps)) + 1 : 0;
  const int frames = video ? (a.seconds ? std::max(1, int(std::lround(*a.seconds * a.fps))) : (anim_frames ? anim_frames : 8 * a.fps)) : 1;
  const int still_frame = a.frame.value_or(0);

  // Meshes: one Cycles mesh per glTF mesh, shared by every part that uses it, each shrunk by
  // the gap about the middle of its box (in mesh units, LDU), as real bricks never quite touch.
  std::vector<Shader *> shaders;
  for (const kb::Material &m : model.materials) shaders.push_back(lego_shader(scene, m, a.round));
  Shader *fallback = plain_shader(scene, "default", make_float3(0.8f, 0.8f, 0.8f), 0.3f);
  std::vector<Mesh *> meshes;
  std::vector<Box> mesh_box;
  const float gap = a.gap / 1000.0f / METRES_PER_LDU;
  for (const kb::Mesh &km : model.meshes) {
    Box box;
    size_t nv = 0, nt = 0;
    for (const kb::Primitive &p : km.primitives) {
      for (size_t i = 0; i + 2 < p.positions.size(); i += 3) box.add({p.positions[i], p.positions[i + 1], p.positions[i + 2]});
      nv += p.positions.size() / 3;
      nt += p.indices.size() / 3;
    }
    V3 scale{1, 1, 1};
    const V3 size = box.hi - box.lo, mid = box.centre();
    if (gap > 0 && nv) {
      // Thin parts (a tile's sides, a minifig accessory) are not squeezed to nothing.
      scale = {size.x > 4 * gap ? 1 - gap / size.x : 1, size.y > 4 * gap ? 1 - gap / size.y : 1, size.z > 4 * gap ? 1 - gap / size.z : 1};
    }
    Mesh *mesh = scene->create_node<Mesh>();
    mesh->name = ustring(km.name);
    array<Node *> used;
    std::map<int, int> slot;
    for (const kb::Primitive &p : km.primitives) {
      if (!slot.count(p.material)) {
        slot[p.material] = int(used.size());
        used.push_back_slow(p.material >= 0 && p.material < int(shaders.size()) ? shaders[p.material] : fallback);
      }
    }
    mesh->set_used_shaders(used);
    mesh->resize_mesh(int(nv), int(nt));
    packed_float3 *P = mesh->get_position_for_write();
    int *tris = mesh->get_triangles().data();
    int *shader_of = mesh->get_shader().data();
    Attribute *attr_n = mesh->attributes.add(ATTR_STD_VERTEX_NORMAL);
    packed_normal *N = attr_n->data_for_write<packed_normal>();
    size_t v = 0, t = 0;
    for (const kb::Primitive &p : km.primitives) {
      const size_t base = v;
      const bool has_n = p.normals.size() == p.positions.size();
      for (size_t i = 0; i + 2 < p.positions.size(); i += 3, v++) {
        const V3 q{p.positions[i], p.positions[i + 1], p.positions[i + 2]};
        const V3 s{mid.x + (q.x - mid.x) * scale.x, mid.y + (q.y - mid.y) * scale.y, mid.z + (q.z - mid.z) * scale.z};
        P[v] = make_float3(s.x, s.y, s.z);
        N[v] = has_n ? packed_normal(make_float3(p.normals[i], p.normals[i + 1], p.normals[i + 2])) : packed_normal(make_float3(0, 0, 1));
      }
      for (size_t i = 0; i + 2 < p.indices.size(); i += 3, t++) {
        for (int k = 0; k < 3; k++) tris[t * 3 + k] = int(base + p.indices[i + k]);
        shader_of[t] = slot[p.material];
      }
    }
    std::fill_n(mesh->get_smooth().data(), nt, true);
    mesh->tag_triangles_modified();
    mesh->tag_shader_modified();
    mesh->tag_smooth_modified();
    meshes.push_back(mesh);
    mesh_box.push_back(box);
  }

  // The parts, placed at the still frame; a video moves them frame by frame.
  std::vector<kb::Mat4> world = model.world(still_frame / double(a.fps));
  std::vector<Object *> objects;
  for (size_t i = 0; i < model.instances.size(); i++) {
    Object *o = scene->create_node<Object>();
    o->set_geometry(meshes[model.instances[i].mesh]);
    o->set_tfm(to_transform(world[i]));
    objects.push_back(o);
  }
  std::printf("[render] imported %zu parts, %zu colours in %.1f s; %zu meshes %g mm apart\n", objects.size(), shaders.size(),
              std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count(), meshes.size(), a.gap);
  std::printf("[render] mechanism animation: %d frames\n", anim_frames);

  // Bounds over the frames, so moving parts stay in shot.
  Box box;
  if (video && model.animated()) {
    for (int k = 0; k <= 8; k++) add_bounds(box, mesh_box, model, model.world((frames - 1) * k / 8 / double(a.fps)));
  }
  else add_bounds(box, mesh_box, model, world);
  V3 centre = box.centre();
  const float size = std::max(box.size(), 1e-3f);
  if (a.turntable && !a.eye) {
    // Fit the camera to the model's footprint in every direction.
    float r = 0;
    for (float x : {box.lo.x, box.hi.x})
      for (float y : {box.lo.y, box.hi.y}) r = std::max(r, V3{x - centre.x, y - centre.y, 0}.len());
    box.lo = {centre.x - r, centre.y - r, box.lo.z};
    box.hi = {centre.x + r, centre.y + r, box.hi.z};
  }

  // Floor: a large, slightly glossy white plane just under the model (a shadow catcher with a
  // transparent background).
  {
    Mesh *floor = scene->create_node<Mesh>();
    array<Node *> used;
    used.push_back_slow(plain_shader(scene, "floor", make_float3(0.8f, 0.8f, 0.8f), 0.45f));
    floor->set_used_shaders(used);
    floor->resize_mesh(4, 2);
    const float h = size * 10, z = box.lo.z - 0.0001f;
    packed_float3 *P = floor->get_position_for_write();
    P[0] = make_float3(centre.x - h, centre.y - h, z);
    P[1] = make_float3(centre.x + h, centre.y - h, z);
    P[2] = make_float3(centre.x + h, centre.y + h, z);
    P[3] = make_float3(centre.x - h, centre.y + h, z);
    const int idx[6] = {0, 1, 2, 0, 2, 3};
    std::copy_n(idx, 6, floor->get_triangles().data());
    std::fill_n(floor->get_shader().data(), 2, 0);
    std::fill_n(floor->get_smooth().data(), 2, false);
    floor->tag_triangles_modified();
    Object *o = scene->create_node<Object>();
    o->set_geometry(floor);
    o->set_tfm(transform_identity());
    if (a.transparent) {
      o->set_is_shadow_catcher(true);
      scene->tag_shadow_catcher_modified();
      scene->background->set_transparent(true);
      scene->film->set_use_approximate_shadow_catcher(true);
    }
  }

  // Image-based light, plus a soft key light for shadows. The camera sees a plain studio grey,
  // not the light's lamps and softboxes; the key light lights the model but is not seen.
  {
    Shader *world_shader = scene->default_background;
    auto graph = make_unique<ShaderGraph>();
    EnvironmentTextureNode *env = graph->create_node<EnvironmentTextureNode>();
    const std::string hdri_dir = a.hdri_dir.empty() ? dir + "/hdri" : a.hdri_dir;
    env->set_filename(ustring(hdri_dir + "/" + a.hdri + ".exr"));
    BackgroundNode *light = graph->create_node<BackgroundNode>();
    light->set_strength(0.5f);
    BackgroundNode *backdrop = graph->create_node<BackgroundNode>();
    backdrop->set_color(make_float3(0.42f, 0.42f, 0.42f));
    backdrop->set_strength(1.0f);
    LightPathNode *path = graph->create_node<LightPathNode>();
    MixClosureNode *mix = graph->create_node<MixClosureNode>();
    graph->connect(env->output("Color"), light->input("Color"));
    graph->connect(path->output("Is Camera Ray"), mix->input("Fac"));
    graph->connect(light->output("Background"), mix->input("Closure1"));
    graph->connect(backdrop->output("Background"), mix->input("Closure2"));
    graph->connect(mix->output("Closure"), graph->output()->input("Surface"));
    world_shader->set_graph(std::move(graph));
    world_shader->tag_update(scene);
    // Importance sampling of the environment.
    BackgroundLight *bg = scene->create_node<BackgroundLight>();
    array<Node *> used;
    used.push_back_slow(world_shader);
    bg->set_used_shaders(used);
    bg->set_use_mis(true);
    Object *o = scene->create_node<Object>();
    o->set_geometry(bg);
    o->set_tfm(transform_identity());
    // A light's shadow-catcher flag says its light counts for the catcher (Blender's default).
    o->set_is_shadow_catcher(true);

    AreaLight *key = scene->create_node<AreaLight>();
    Shader *emit = scene->create_node<Shader>();
    {
      auto g = make_unique<ShaderGraph>();
      EmissionNode *e = g->create_node<EmissionNode>();
      e->set_color(make_float3(1, 1, 1));
      e->set_strength(1.0f);
      g->connect(e->output("Emission"), g->output()->input("Surface"));
      emit->set_graph(std::move(g));
      emit->tag_update(scene);
    }
    array<Node *> key_used;
    key_used.push_back_slow(emit);
    key->set_used_shaders(key_used);
    key->set_strength(make_float3(1, 1, 1) * (250.0f * size * size));
    key->set_sizeu(size);
    key->set_sizev(size);
    key->set_normalize(true);
    // Rays that hit the lamp by chance are weighed against sampling it (Blender's default;
    // without it the glossy floor is speckled).
    key->set_use_mis(true);
    Object *ko = scene->create_node<Object>();
    ko->set_geometry(key);
    ko->set_tfm(look_at(centre + V3{-size, -size * 0.6f, size * 1.4f}, centre, false));
    ko->set_visibility(PATH_RAY_VISIBILITY_ALL & ~PATH_RAY_VISIBILITY_CAMERA);
    ko->set_is_shadow_catcher(true);
  }

  // Camera: the app's view, or fitted to the model from a direction. A 70 mm lens on a 36 mm
  // sensor across the longer side, as the Blender camera.
  Camera *cam = scene->camera;
  cam->set_full_width(a.width);
  cam->set_full_height(a.height);
  const float aspect = float(a.width) / float(a.height);
  auto set_fov_vertical = [&](float vfov) {
    // Cycles' fov spans the shorter side.
    cam->set_fov(aspect >= 1 ? vfov : 2 * std::atan(std::tan(vfov / 2) * aspect));
  };
  V3 eye, target = centre, pivot = centre;
  if (a.eye) {
    eye = *a.eye;
    target = a.target.value_or(centre);
    pivot = target;
    set_fov_vertical(a.fov * PI / 180);
    const float dist = (eye - target).len();
    cam->set_nearclip(dist * 0.002f);
    cam->set_farclip(dist + size * 100);
  }
  else {
    const float long_half = std::atan(18.0f / 70.0f);  // half the angle across the longer side
    const float tan_long = std::tan(long_half);
    const float tan_v = aspect >= 1 ? tan_long / aspect : tan_long, tan_h = aspect >= 1 ? tan_long : tan_long * aspect;
    set_fov_vertical(2 * std::atan(tan_v));
    V3 dir;  // from the model towards the eye
    if (a.view_dir) dir = (*a.view_dir).norm();
    else {
      const float yaw = a.yaw * PI / 180, pitch = a.pitch * PI / 180;
      // Blender's Euler (90° - pitch, 0, 90° + yaw): the camera's back axis.
      dir = V3{std::cos(pitch) * std::cos(yaw), std::cos(pitch) * std::sin(yaw), std::sin(pitch)};
    }
    // The tightest camera with this direction that sees every corner (as Blender's
    // camera_fit_coords): in the camera's axes, the frame's four planes each touch a corner.
    const Transform frame = look_at(centre + dir, centre, true);
    const V3 right{frame.x.x, frame.y.x, frame.z.x}, up{frame.x.y, frame.y.y, frame.z.y}, fwd = dir * -1;
    float ax = -1e30f, bx = 1e30f, ay = -1e30f, by = 1e30f;
    std::vector<V3> corners;
    for (int c = 0; c < 8; c++) {
      const V3 p{c & 1 ? box.hi.x : box.lo.x, c & 2 ? box.hi.y : box.lo.y, c & 4 ? box.hi.z : box.lo.z};
      const V3 q{p.dot(right), p.dot(up), p.dot(fwd)};
      corners.push_back(q);
      ax = std::max(ax, q.x - tan_h * q.z);
      bx = std::min(bx, q.x + tan_h * q.z);
      ay = std::max(ay, q.y - tan_v * q.z);
      by = std::min(by, q.y + tan_v * q.z);
    }
    // Back far enough for both directions; then centred across the narrower one.
    const float ez = std::min((bx - ax) / (2 * tan_h), (by - ay) / (2 * tan_v));
    float lox = -1e30f, hix = 1e30f, loy = -1e30f, hiy = 1e30f;
    for (const V3 &q : corners) {
      lox = std::max(lox, q.x - tan_h * (q.z - ez));
      hix = std::min(hix, q.x + tan_h * (q.z - ez));
      loy = std::max(loy, q.y - tan_v * (q.z - ez));
      hiy = std::min(hiy, q.y + tan_v * (q.z - ez));
    }
    const V3 fit = right * ((lox + hix) / 2) + up * ((loy + hiy) / 2) + fwd * ez;
    eye = centre + (fit - centre) * 1.08f;  // a little border
    target = eye + fwd;
    cam->set_nearclip(size * 0.01f);
    cam->set_farclip(size * 100);
  }
  const auto path = a.camera_path.empty() || a.turntable ? std::vector<std::pair<V3, V3>>{} : read_camera_path(a.camera_path);
  if (!path.empty()) {
    float reach = 0;
    for (const auto &[e, t] : path) reach = std::max(reach, (e - t).len());
    cam->set_nearclip(reach * 0.002f);
    cam->set_farclip(reach + size * 100);
  }
  auto place_camera = [&](int f) {
    V3 e = eye, t = target;
    if (!path.empty()) {
      const auto &k = path[std::min<size_t>(f, path.size() - 1)];
      e = k.first;
      t = k.second;
    }
    if (a.turntable) {
      // One full turn; the frame after the last would equal the first, so the video loops.
      const float ang = 2 * PI * f / std::max(1, frames);
      const V3 r = e - pivot;
      e = pivot + V3{r.x * std::cos(ang) - r.y * std::sin(ang), r.x * std::sin(ang) + r.y * std::cos(ang), r.z};
      t = pivot + (t - pivot);
      const V3 rt = t - pivot;
      t = pivot + V3{rt.x * std::cos(ang) - rt.y * std::sin(ang), rt.x * std::sin(ang) + rt.y * std::cos(ang), rt.z};
    }
    cam->set_matrix(look_at(e, t, true));
    cam->compute_auto_viewplane();
    cam->need_flags_update = true;
    cam->tag_modified();
  };

  // Integrator: denoised, deep enough for clear plastic.
  Integrator *integ = scene->integrator;
  integ->set_max_bounce(16);
  integ->set_max_transmission_bounce(16);
  integ->set_transparent_max_bounce(16);
  integ->set_use_denoise(true);
  integ->set_denoiser_type(DENOISER_OPENIMAGEDENOISE);
  integ->set_aa_samples(a.samples);
  {
    Pass *pass = scene->create_node<Pass>();
    pass->set_name(ustring("combined"));
    pass->set_type(PASS_COMBINED);
  }

  // `[progress] <frames done> <frames> <sample> <samples>`, as the Blender script prints them.
  int done = 0;
  session->progress.set_update_callback([&]() {
    static int last = -1;
    const int s = session->progress.get_current_sample();
    if (s != last) {
      last = s;
      std::printf("[progress] %d %d %d %d\n", done, video ? frames : 1, s, a.samples);
      std::fflush(stdout);
    }
  });

  BufferParams bp;
  bp.width = bp.full_width = a.width;
  bp.height = bp.full_height = a.height;
  std::string stem = a.out;
  if (const auto dot = stem.find_last_of('.'), slash = stem.find_last_of("/\\");
      dot != std::string::npos && (slash == std::string::npos || slash < dot))
  {
    stem = stem.substr(0, dot);
  }

  std::printf("[phase] render\n");
  std::fflush(stdout);
  const auto t1 = std::chrono::steady_clock::now();
  for (int f = 0; f < frames; f++) {
    const int at = video ? f : still_frame;
    if (video && model.animated()) {
      world = model.world(at / double(a.fps));
      for (size_t i = 0; i < objects.size(); i++) {
        objects[i]->set_tfm(to_transform(world[i]));
        objects[i]->tag_update(scene);  // tells the object manager, so the BVH is rebuilt
      }
    }
    place_camera(at);
    session->reset(sp, bp);
    session->start();
    session->wait();
    if (session->progress.get_cancel()) {
      std::fprintf(stderr, "kinebrick-render: cancelled\n");
      return 1;
    }
    if (const std::string err = session->progress.get_error_message(); !err.empty()) {
      std::fprintf(stderr, "kinebrick-render: %s\n", err.c_str());
      return 1;
    }
    char name[32];
    std::snprintf(name, sizeof name, "_%04d.png", f);
    const std::string out = video ? stem + name : a.out;
    if (const std::string err = kb::write_png(out, capture->pixels, capture->width, capture->height, a.exposure, a.transparent);
        !err.empty())
    {
      std::fprintf(stderr, "kinebrick-render: %s\n", err.c_str());
      return 1;
    }
    done++;
    std::printf("[progress] %d %d 0 0\n", done, video ? frames : 1);
    std::fflush(stdout);
  }
  const double secs = std::chrono::duration<double>(std::chrono::steady_clock::now() - t1).count();
  std::printf("[render] %s, %dx%d, %d samples on %s: %.1f s -> %s\n", video ? (std::to_string(frames) + " frames").c_str() : "still", a.width,
              a.height, a.samples, device.c_str(), secs, a.out.c_str());
  session.reset();
  return 0;
}
