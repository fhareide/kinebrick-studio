#define CGLTF_IMPLEMENTATION
#include "cgltf.h"

#include "glb.h"

#include <algorithm>
#include <cmath>

namespace kb {

namespace {

// glTF is +Y up; Blender (and our camera arguments) +Z up: (x, y, z) -> (x, -z, y).
const Mat4 Y_UP_TO_Z_UP = {1, 0, 0, 0, 0, 0, 1, 0, 0, -1, 0, 0, 0, 0, 0, 1};

struct Channel {
  const cgltf_animation_sampler *sampler;
  cgltf_animation_path_type path;
};

struct Data {
  cgltf_data *gltf = nullptr;
  // Per node: its animation channels (translation, rotation, scale).
  std::vector<std::vector<Channel>> channels;
};

// The sampler's value at `t` (clamped), linear between keys, or held until the next one (STEP);
// rotations normalised.
void sample(const cgltf_animation_sampler *s, double t, int comps, float *out)
{
  const cgltf_accessor *in = s->input, *val = s->output;
  const size_t n = in->count;
  float t0 = 0, t1 = 0;
  size_t i = 0;
  while (i + 1 < n) {
    cgltf_accessor_read_float(in, i + 1, &t1, 1);
    if (t1 >= t) {
      break;
    }
    i++;
  }
  cgltf_accessor_read_float(in, i, &t0, 1);
  float a[4], b[4];
  cgltf_accessor_read_float(val, i, a, comps);
  if (i + 1 >= n || t <= t0) {
    std::copy(a, a + comps, out);
    return;
  }
  cgltf_accessor_read_float(in, i + 1, &t1, 1);
  cgltf_accessor_read_float(val, i + 1, b, comps);
  if (s->interpolation == cgltf_interpolation_type_step) {
    // A picture's time is worked out apart from its key's: as good as there is there.
    const float *held = t >= t1 - 1e-4 ? b : a;
    std::copy(held, held + comps, out);
    return;
  }
  const float f = t1 > t0 ? float((t - t0) / (t1 - t0)) : 0.0f;
  float len = 0;
  for (int k = 0; k < comps; k++) {
    out[k] = a[k] + (b[k] - a[k]) * f;
    len += out[k] * out[k];
  }
  if (comps == 4 && len > 0) {
    len = std::sqrt(len);
    for (int k = 0; k < 4; k++) {
      out[k] /= len;
    }
  }
}

Mat4 trs(const float t[3], const float q[4], const float s[3])
{
  const float x = q[0], y = q[1], z = q[2], w = q[3];
  return {(1 - 2 * (y * y + z * z)) * s[0], (2 * (x * y + z * w)) * s[0], (2 * (x * z - y * w)) * s[0], 0,
          (2 * (x * y - z * w)) * s[1], (1 - 2 * (x * x + z * z)) * s[1], (2 * (y * z + x * w)) * s[1], 0,
          (2 * (x * z + y * w)) * s[2], (2 * (y * z - x * w)) * s[2], (1 - 2 * (x * x + y * y)) * s[2], 0,
          t[0], t[1], t[2], 1};
}

std::vector<float> read_floats(const cgltf_accessor *a, int comps)
{
  std::vector<float> v(a->count * comps);
  for (size_t i = 0; i < a->count; i++) {
    cgltf_accessor_read_float(a, i, &v[i * comps], comps);
  }
  return v;
}

}  // namespace

Mat4 mul(const Mat4 &a, const Mat4 &b)
{
  Mat4 r{};
  for (int c = 0; c < 4; c++) {
    for (int row = 0; row < 4; row++) {
      float s = 0;
      for (int k = 0; k < 4; k++) {
        s += a[k * 4 + row] * b[c * 4 + k];
      }
      r[c * 4 + row] = s;
    }
  }
  return r;
}

void apply(const Mat4 &m, const float p[3], float out[3])
{
  for (int r = 0; r < 3; r++) {
    out[r] = m[r] * p[0] + m[4 + r] * p[1] + m[8 + r] * p[2] + m[12 + r];
  }
}

Model::~Model()
{
  if (data) {
    Data *d = static_cast<Data *>(data);
    cgltf_free(d->gltf);
    delete d;
  }
}

std::vector<Mat4> Model::world(double seconds) const
{
  const Data *d = static_cast<const Data *>(data);
  const cgltf_data *g = d->gltf;
  std::vector<Mat4> local(g->nodes_count), world(g->nodes_count);
  std::vector<char> done(g->nodes_count, 0);
  for (size_t i = 0; i < g->nodes_count; i++) {
    const cgltf_node &n = g->nodes[i];
    if (d->channels[i].empty()) {
      cgltf_node_transform_local(&n, local[i].data());
      continue;
    }
    float t[3] = {n.translation[0], n.translation[1], n.translation[2]};
    float q[4] = {n.rotation[0], n.rotation[1], n.rotation[2], n.rotation[3]};
    float s[3] = {1, 1, 1};
    if (n.has_scale) {
      std::copy(n.scale, n.scale + 3, s);
    }
    for (const Channel &c : d->channels[i]) {
      if (c.path == cgltf_animation_path_type_translation) {
        sample(c.sampler, seconds, 3, t);
      }
      else if (c.path == cgltf_animation_path_type_rotation) {
        sample(c.sampler, seconds, 4, q);
      }
      else if (c.path == cgltf_animation_path_type_scale) {
        sample(c.sampler, seconds, 3, s);
      }
    }
    local[i] = trs(t, q, s);
  }
  // Parents before children: walk up from each node.
  std::vector<int> stack;
  for (size_t i = 0; i < g->nodes_count; i++) {
    for (const cgltf_node *n = &g->nodes[i]; n && !done[n - g->nodes]; n = n->parent) {
      stack.push_back(int(n - g->nodes));
    }
    while (!stack.empty()) {
      const int k = stack.back();
      stack.pop_back();
      const cgltf_node *p = g->nodes[k].parent;
      world[k] = p ? mul(world[p - g->nodes], local[k]) : mul(Y_UP_TO_Z_UP, local[k]);
      done[k] = 1;
    }
  }
  std::vector<Mat4> out;
  out.reserve(instances.size());
  for (const Instance &inst : instances) {
    out.push_back(world[inst.node]);
  }
  return out;
}

std::string load(const std::string &path, Model &out)
{
  cgltf_options opt{};
  cgltf_data *g = nullptr;
  if (cgltf_parse_file(&opt, path.c_str(), &g) != cgltf_result_success) {
    return "not a glTF file: " + path;
  }
  if (cgltf_load_buffers(&opt, g, path.c_str()) != cgltf_result_success) {
    cgltf_free(g);
    return "could not read the glTF buffers of " + path;
  }
  Data *d = new Data{g, std::vector<std::vector<Channel>>(g->nodes_count)};
  out.data = d;

  for (size_t i = 0; i < g->materials_count; i++) {
    const cgltf_material &m = g->materials[i];
    Material mat;
    mat.name = m.name ? m.name : "";
    if (m.has_pbr_metallic_roughness) {
      std::copy(m.pbr_metallic_roughness.base_color_factor, m.pbr_metallic_roughness.base_color_factor + 4, mat.rgba);
    }
    out.materials.push_back(mat);
  }

  for (size_t i = 0; i < g->meshes_count; i++) {
    const cgltf_mesh &m = g->meshes[i];
    Mesh mesh;
    mesh.name = m.name ? m.name : "";
    for (size_t p = 0; p < m.primitives_count; p++) {
      const cgltf_primitive &prim = m.primitives[p];
      if (prim.type != cgltf_primitive_type_triangles) {
        continue;
      }
      Primitive out_p;
      for (size_t a = 0; a < prim.attributes_count; a++) {
        const cgltf_attribute &attr = prim.attributes[a];
        if (attr.type == cgltf_attribute_type_position) {
          out_p.positions = read_floats(attr.data, 3);
        }
        else if (attr.type == cgltf_attribute_type_normal) {
          out_p.normals = read_floats(attr.data, 3);
        }
      }
      if (prim.indices) {
        out_p.indices.resize(prim.indices->count);
        for (size_t k = 0; k < prim.indices->count; k++) {
          out_p.indices[k] = unsigned(cgltf_accessor_read_index(prim.indices, k));
        }
      }
      else {
        for (size_t k = 0; k < out_p.positions.size() / 3; k++) {
          out_p.indices.push_back(unsigned(k));
        }
      }
      out_p.material = prim.material ? int(prim.material - g->materials) : -1;
      mesh.primitives.push_back(std::move(out_p));
    }
    out.meshes.push_back(std::move(mesh));
  }

  for (size_t i = 0; i < g->nodes_count; i++) {
    if (g->nodes[i].mesh) {
      out.instances.push_back({int(g->nodes[i].mesh - g->meshes), int(i)});
    }
  }

  for (size_t a = 0; a < g->animations_count; a++) {
    const cgltf_animation &anim = g->animations[a];
    for (size_t c = 0; c < anim.channels_count; c++) {
      const cgltf_animation_channel &ch = anim.channels[c];
      if (!ch.target_node) {
        continue;
      }
      d->channels[ch.target_node - g->nodes].push_back({ch.sampler, ch.target_path});
      float last = 0;
      cgltf_accessor_read_float(ch.sampler->input, ch.sampler->input->count - 1, &last, 1);
      out.animation_end = std::max(out.animation_end, double(last));
    }
  }
  return "";
}

}  // namespace kb
