// The app's .glb export, read for rendering: meshes (one primitive per colour), part nodes, and the
// mechanism's keyframed body nodes. Coordinates are turned to Z up (as Blender's importer does),
// so the app's camera arguments mean the same here as for the Blender script.
#pragma once

#include <array>
#include <string>
#include <vector>

namespace kb {

using Mat4 = std::array<float, 16>;  // column-major, as glTF

struct Primitive {
  std::vector<float> positions;  // xyz per vertex, mesh units (LDU)
  std::vector<float> normals;    // xyz per vertex
  std::vector<unsigned> indices;
  int material = -1;
};

struct Mesh {
  std::string name;
  std::vector<Primitive> primitives;
};

struct Material {
  std::string name;  // "ld<code>|<finish>" or "rgb<hex>|plain"
  float rgba[4] = {0.8f, 0.8f, 0.8f, 1.0f};  // linear
};

// A part to draw: its mesh and the node whose world transform places it.
struct Instance {
  int mesh = -1;
  int node = -1;
};

struct Model {
  std::vector<Mesh> meshes;
  std::vector<Material> materials;
  std::vector<Instance> instances;
  double animation_end = 0.0;  // seconds; 0 if nothing moves
  bool animated() const { return animation_end > 0.0; }
  // Every instance's world transform (Z up, metres) at `seconds`.
  std::vector<Mat4> world(double seconds) const;

  // Internal: what world() needs.
  void *data = nullptr;
  ~Model();
};

// Reads `path`; an error message on failure.
std::string load(const std::string &path, Model &out);

Mat4 mul(const Mat4 &a, const Mat4 &b);
// Transforms a point.
void apply(const Mat4 &m, const float p[3], float out[3]);

}  // namespace kb
