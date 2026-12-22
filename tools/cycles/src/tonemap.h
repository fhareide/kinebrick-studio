// From the render's linear light to the picture: exposure, Khronos PBR Neutral (which keeps
// saturated colours, as the Blender script's view transform does), sRGB, and a PNG.
#pragma once

#include <string>
#include <vector>

namespace kb {

// `rgba`: linear, premultiplied, rows bottom-up (as Cycles gives them). Writes an 8-bit PNG, with
// alpha when `alpha`. An error message on failure.
std::string write_png(const std::string &path, const std::vector<float> &rgba, int width, int height, float exposure, bool alpha);

}  // namespace kb
