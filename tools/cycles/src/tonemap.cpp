#include "tonemap.h"

#include <OpenImageIO/imageio.h>

#include <algorithm>
#include <cmath>
#include <cstdint>

namespace kb {

namespace {

// Khronos PBR Neutral tone mapping (https://github.com/KhronosGroup/ToneMapping), on linear
// Rec.709.
void pbr_neutral(float c[3])
{
  const float start = 0.8f - 0.04f, desaturation = 0.15f;
  const float x = std::min({c[0], c[1], c[2]});
  const float offset = x < 0.08f ? x - 6.25f * x * x : 0.04f;
  for (int k = 0; k < 3; k++) {
    c[k] -= offset;
  }
  const float peak = std::max({c[0], c[1], c[2]});
  if (peak < start) {
    return;
  }
  const float d = 1.0f - start;
  const float new_peak = 1.0f - d * d / (peak + d - start);
  for (int k = 0; k < 3; k++) {
    c[k] *= new_peak / peak;
  }
  const float g = 1.0f - 1.0f / (desaturation * (peak - new_peak) + 1.0f);
  for (int k = 0; k < 3; k++) {
    c[k] = c[k] * (1.0f - g) + new_peak * g;
  }
}

uint8_t srgb8(float v)
{
  v = std::clamp(v, 0.0f, 1.0f);
  v = v <= 0.0031308f ? v * 12.92f : 1.055f * std::pow(v, 1.0f / 2.4f) - 0.055f;
  return uint8_t(std::lround(v * 255.0f));
}

}  // namespace

std::string write_png(const std::string &path, const std::vector<float> &rgba, int width, int height, float exposure, bool alpha)
{
  const int channels = alpha ? 4 : 3;
  const float scale = std::exp2(exposure);
  std::vector<uint8_t> px(size_t(width) * height * channels);
  for (int y = 0; y < height; y++) {
    const float *row = &rgba[size_t(height - 1 - y) * width * 4];  // top-down for the PNG
    for (int x = 0; x < width; x++) {
      const float *p = row + x * 4;
      const float a = std::clamp(p[3], 0.0f, 1.0f);
      // Straight colour for the PNG: un-premultiply where there is coverage.
      const float un = alpha && a > 1e-4f ? 1.0f / a : 1.0f;
      float c[3] = {std::max(p[0], 0.0f) * un * scale, std::max(p[1], 0.0f) * un * scale, std::max(p[2], 0.0f) * un * scale};
      pbr_neutral(c);
      uint8_t *o = &px[(size_t(y) * width + x) * channels];
      for (int k = 0; k < 3; k++) {
        o[k] = srgb8(c[k]);
      }
      if (alpha) {
        o[3] = uint8_t(std::lround(a * 255.0f));
      }
    }
  }
  auto out = OIIO::ImageOutput::create(path);
  if (!out) {
    return "cannot write " + path;
  }
  const OIIO::ImageSpec spec(width, height, channels, OIIO::TypeDesc::UINT8);
  if (!out->open(path, spec) || !out->write_image(OIIO::TypeDesc::UINT8, px.data()) || !out->close()) {
    return "cannot write " + path + ": " + out->geterror();
  }
  return "";
}

}  // namespace kb
