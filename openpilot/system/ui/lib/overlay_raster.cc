// Native overlay scan conversion, adapted from commaai/raylib src/rcpu.c.
// This altered version adds bounded opacity bands while retaining its pixel
// alignment, nonzero winding rule, premultiplied colors, and packed blending.
//
// Copyright (c) 2013-2026 Ramon Santamaria (@raysan5)
//
// This software is provided "as-is", without any express or implied warranty.
// In no event will the authors be held liable for any damages arising from the
// use of this software.
//
// Permission is granted to anyone to use this software for any purpose,
// including commercial applications, and to alter it and redistribute it
// freely, subject to the following restrictions:
// 1. The origin of this software must not be misrepresented; you must not claim
//    that you wrote the original software. If you use this software in a
//    product, an acknowledgment in the product documentation would be
//    appreciated but is not required.
// 2. Altered source versions must be plainly marked as such, and must not be
//    misrepresented as being the original software.
// 3. This notice may not be removed or altered from any source distribution.

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <limits>

namespace {

constexpr int MAX_POINTS = 512;
constexpr int MAX_COLORS = 1024;
constexpr int MAX_DIMENSION = 1 << 20;
constexpr float MAX_COORDINATE = 1.0e7f;

struct Point {
  float x, y;
};

struct Edge {
  float x, y, dx_dy, feather;
  int first_row, end_row, winding;
};

struct Crossing {
  float x, feather;
  int winding;
};

struct OpacityPlane {
  float x = 0.0f, y = 0.0f, offset = 1.0f;
};

// A cap's opacity increases perpendicular to its edge, toward the ribbon's
// interior. Duplicate projected rows are skipped when finding that direction.
OpacityPlane cap_plane(const Point *points, int count, int row, int step, float fade_width, float scale) {
  OpacityPlane plane;
  if (fade_width <= 0.0f) return plane;
  const Point &left = points[row];
  const Point &right = points[count - 1 - row];
  Point center{(left.x + right.x) * 0.5f, (left.y + right.y) * 0.5f};
  float nx = left.y - right.y;
  float ny = right.x - left.x;
  float length = std::hypot(nx, ny);
  if (length > 0.0f) {
    float direction = 0.0f;
    for (int i = row + step; i >= 0 && i < count / 2 && direction == 0.0f; i += step) {
      float dx = (points[i].x + points[count - 1 - i].x) * 0.5f - center.x;
      float dy = (points[i].y + points[count - 1 - i].y) * 0.5f - center.y;
      direction = nx * dx + ny * dy;
    }
    if (direction != 0.0f) {
      float factor = std::copysign(1.0f, direction) / (length * fade_width * scale);
      plane.x = nx * factor;
      plane.y = ny * factor;
      plane.offset = -(center.x * plane.x + center.y * plane.y);
    }
  }
  return plane;
}

using Pixels4 = uint32_t __attribute__((vector_size(16)));
using Floats4 = float __attribute__((vector_size(16)));

// Same rounded /255 arithmetic for a single RGBA pixel or four independent pixels.
template <typename Pixel>
inline Pixel multiply(Pixel color, Pixel a) {
  Pixel rb = (color & 0x00ff00ffU) * a + 0x00800080U;
  Pixel ga = ((color >> 8) & 0x00ff00ffU) * a + 0x00800080U;
  rb = ((rb + ((rb >> 8) & 0x00ff00ffU)) >> 8) & 0x00ff00ffU;
  ga = (ga + ((ga >> 8) & 0x00ff00ffU)) & 0xff00ff00U;
  return rb | ga;
}

inline uint32_t premultiply(uint32_t color) {
  return (multiply(color, color >> 24) & 0x00ffffffU) | (color & 0xff000000U);
}

template <typename Pixel>
inline Pixel over(Pixel destination, Pixel source) {
  return source + multiply(destination, 255 - (source >> 24));
}

// A span can start at any pixel, including an unaligned vector address.
inline void blend_four(uint32_t *destination, Pixels4 source) {
  Pixels4 pixels;
  std::memcpy(&pixels, destination, sizeof(pixels));
  pixels = over(pixels, source);
  std::memcpy(destination, &pixels, sizeof(pixels));
}

inline uint32_t opacity(float value) {
  return static_cast<uint32_t>(std::clamp(value * 255.0f + 0.5f, 0.0f, 255.0f));
}

// Clamp before converting, including when a projected vertex is far offscreen.
inline int first_pixel(float coordinate, int lo, int hi) {
  return static_cast<int>(std::ceil(std::clamp(coordinate - 0.5f, static_cast<float>(lo), static_cast<float>(hi))));
}

void solid_span(uint32_t *destination, int count, uint32_t color) {
  if ((color >> 24) == 255) {
    std::fill_n(destination, count, color);
  } else if (color != 0) {
    const Pixels4 source = Pixels4{} + color;
    while (count >= 4) {
      blend_four(destination, source);
      destination += 4;
      count -= 4;
    }
    for (int i = 0; i < count; ++i) destination[i] = over(destination[i], color);
  }
}

struct Paint {
  uint32_t colors[MAX_COLORS];
  int color_count;
  float tx, ty, t0;
  float screen_left, screen_right, screen_inverse;
  float bottom, bottom_inverse;
  OpacityPlane start, end;
};

inline uint32_t color_at(const Paint &paint, float row_t, float center_x) {
  float t = std::clamp(row_t + paint.tx * center_x, 0.0f, 1.0f);
  return paint.colors[static_cast<int>(t * (paint.color_count - 1) + 0.5f)];
}

// std::min semantics applied lane by lane to either float or Floats4.
template <typename F>
inline F lane_min(F a, F b) { return b < a ? b : a; }

// Only boundary bands take this path. The ordinary interior remains one
// constant premultiplied color and the same integer blend as raylib's polygon.
template <bool horizontal_gradient>
void faded_span(uint32_t *destination, int x0, int x1, const Paint &paint, float row_t, uint32_t row_color,
                float row_mask, float start_row, float end_row,
                float left, float right, float left_inverse, float right_inverse) {
  const auto coverage = [&](auto center) {
    using F = decltype(center);
    F entry = F{} + row_mask;
    if (paint.screen_inverse > 0.0f) {
      entry = lane_min(entry, (center - paint.screen_left) * paint.screen_inverse);
      entry = lane_min(entry, (paint.screen_right - center) * paint.screen_inverse);
    }
    if (paint.start.x != 0.0f) entry = lane_min(entry, start_row + paint.start.x * center);
    if (paint.end.x != 0.0f) entry = lane_min(entry, end_row + paint.end.x * center);
    F side = F{} + 1.0f;
    if (left_inverse > 0.0f) side = lane_min(side, (center - left) * left_inverse);
    if (right_inverse > 0.0f) side = lane_min(side, (right - center) * right_inverse);
    return (entry > 0.0f ? entry : F{}) * (side > 0.0f ? side : F{});
  };

  // Lane colors and the driving path's vertical gradient are constant on a
  // scanline. Four coverage values and blends can be evaluated together.
  if constexpr (!horizontal_gradient) {
    const Pixels4 source = Pixels4{} + row_color;
    for (; x0 + 4 <= x1; x0 += 4) {
      Floats4 centers = Floats4{0.5f, 1.5f, 2.5f, 3.5f} + static_cast<float>(x0);
      Pixels4 alpha = __builtin_convertvector(coverage(centers) * 255.0f + 0.5f, Pixels4);
      blend_four(destination + x0, multiply(source, alpha));
    }
  }
  for (int x = x0; x < x1; ++x) {
    float center = x + 0.5f;
    uint32_t a = opacity(coverage(center));
    if (a != 0) {
      uint32_t color = horizontal_gradient ? color_at(paint, row_t, center) : row_color;
      color = multiply(color, a);
      destination[x] = over(destination[x], color);
    }
  }
}

void fill_span(uint32_t *destination, int x0, int x1, int y, const Crossing &left, const Crossing &right,
               const Paint &paint) {
  float center_y = y + 0.5f;
  float row_t = paint.t0 + paint.ty * center_y;
  uint32_t row_color = color_at(paint, row_t, x0 + 0.5f);
  if (row_color == 0 && (paint.color_count == 1 || paint.tx == 0.0f)) return;
  float row_mask = 1.0f;
  if (paint.bottom_inverse > 0.0f) row_mask = std::min(row_mask, (paint.bottom - center_y) * paint.bottom_inverse);
  float start_row = paint.start.offset + paint.start.y * center_y;
  float end_row = paint.end.offset + paint.end.y * center_y;
  if (paint.start.x == 0.0f) row_mask = std::min(row_mask, start_row);
  if (paint.end.x == 0.0f) row_mask = std::min(row_mask, end_row);
  if (row_mask <= 0.0f) return;

  // Feather inward, without narrowing or moving the polygon's outer geometry.
  // Width is perpendicular to each actual side edge; at narrow spans each
  // feather is capped at half the span so the center keeps its original color.
  float half_width = std::max(0.0f, (right.x - left.x) * 0.5f);
  float left_width = std::min(left.feather, half_width);
  float right_width = std::min(right.feather, half_width);
  float left_inverse = left_width > 0.0f ? 1.0f / left_width : 0.0f;
  float right_inverse = right_width > 0.0f ? 1.0f / right_width : 0.0f;
  float core_left = left.x + left_width;
  float core_right = right.x - right_width;
  if (paint.screen_inverse > 0.0f) {
    core_left = std::max(core_left, paint.screen_left + row_mask / paint.screen_inverse);
    core_right = std::min(core_right, paint.screen_right - row_mask / paint.screen_inverse);
  }
  if (paint.start.x > 0.0f) core_left = std::max(core_left, (row_mask - start_row) / paint.start.x);
  if (paint.start.x < 0.0f) core_right = std::min(core_right, (row_mask - start_row) / paint.start.x);
  if (paint.end.x > 0.0f) core_left = std::max(core_left, (row_mask - end_row) / paint.end.x);
  if (paint.end.x < 0.0f) core_right = std::min(core_right, (row_mask - end_row) / paint.end.x);
  int core_start = first_pixel(core_left, x0, x1);
  int core_end = std::max(core_start, first_pixel(core_right, x0, x1));

  bool horizontal_gradient = paint.color_count > 1 && paint.tx != 0.0f;
  if (horizontal_gradient) {
    faded_span<true>(destination, x0, core_start, paint, row_t, row_color, row_mask, start_row, end_row,
                     left.x, right.x, left_inverse, right_inverse);
    uint32_t a = opacity(row_mask);
    for (int x = core_start; x < core_end; ++x) {
      destination[x] = over(destination[x], multiply(color_at(paint, row_t, x + 0.5f), a));
    }
    faded_span<true>(destination, core_end, x1, paint, row_t, row_color, row_mask, start_row, end_row,
                     left.x, right.x, left_inverse, right_inverse);
  } else {
    faded_span<false>(destination, x0, core_start, paint, row_t, row_color, row_mask, start_row, end_row,
                      left.x, right.x, left_inverse, right_inverse);
    solid_span(destination + core_start, core_end - core_start, multiply(row_color, opacity(row_mask)));
    faded_span<false>(destination, core_end, x1, paint, row_t, row_color, row_mask, start_row, end_row,
                      left.x, right.x, left_inverse, right_inverse);
  }
}

bool finite_coordinate(float value) {
  return std::isfinite(value) && std::abs(value) <= MAX_COORDINATE;
}

bool valid_framebuffer(const uint8_t *pixels, int width, int height, int64_t stride) {
  if (pixels == nullptr || width <= 0 || height <= 0 || width > MAX_DIMENSION || height > MAX_DIMENSION ||
      stride == std::numeric_limits<int64_t>::min()) return false;
  const int64_t row_bytes = stride >= 0 ? stride : -stride;
  return row_bytes >= static_cast<int64_t>(width) * 4 && row_bytes <= std::numeric_limits<ptrdiff_t>::max() / height;
}

// Black source-over scales RGB by the uncovered fraction. Complementing A before
// and after the same multiply produces A_src + A_dst * (1 - A_src), including
// the same rounded division by 255 as over(). Eight lanes cover two RGBA pixels.
void black_span(uint8_t *pixels, int count, uint32_t alpha) {
  using Bytes8 = uint8_t __attribute__((vector_size(8)));
  using Words8 = uint16_t __attribute__((vector_size(16)));
  constexpr Bytes8 alpha_mask = {0, 0, 0, 255, 0, 0, 0, 255};
  const uint16_t gain = 255 - alpha;
  while (count >= 2) {
    Bytes8 packed;
    std::memcpy(&packed, pixels, sizeof(packed));
    Words8 channels = __builtin_convertvector(packed ^ alpha_mask, Words8);
    Words8 product = channels * gain + static_cast<uint16_t>(128);
    packed = __builtin_convertvector((product + (product >> 8)) >> 8, Bytes8) ^ alpha_mask;
    std::memcpy(pixels, &packed, sizeof(packed));
    pixels += sizeof(packed);
    count -= 2;
  }
  if (count) {
    uint32_t pixel;
    std::memcpy(&pixel, pixels, sizeof(pixel));
    pixel = over(pixel, alpha << 24);
    std::memcpy(pixels, &pixel, sizeof(pixel));
  }
}

// The supplied buffer bounds are the clip. Gradient coordinates are physical
// pixels relative to its top left, even when the rectangle extends offscreen.
int vertical_black_fade(uint8_t *pixels, int width, int height, int64_t row_stride,
                        float x, float y, float w, float h, int top_alpha, int bottom_alpha) {
  if (!valid_framebuffer(pixels, width, height, row_stride) || top_alpha < 0 || top_alpha > 255 || bottom_alpha < 0 || bottom_alpha > 255 ||
      !finite_coordinate(x) || !finite_coordinate(y) || !finite_coordinate(w) || !finite_coordinate(h) ||
      w < 0 || h < 0) return -1;
  const int left = first_pixel(x, 0, width), right = first_pixel(x + w, 0, width);
  const int top = first_pixel(y, 0, height), bottom = first_pixel(y + h, 0, height);
  if (right <= left || bottom <= top || (bottom_alpha == 0 && top_alpha == 0)) return 0;
  for (int row = top; row < bottom; ++row) {
    // Raylib quantizes the pixel-center interpolation fraction to a byte first.
    uint32_t fraction = opacity((row + 0.5f - y) / h);
    uint32_t alpha = ((255 - fraction) * top_alpha + fraction * bottom_alpha + 127) / 255;
    if (alpha != 0) black_span(pixels + row * row_stride + 4 * left, right - left, alpha);
  }
  return 0;
}

}  // namespace

extern "C" int hood_fade(uint8_t *pixels, int width, int height, int64_t stride,
                         float x, float y, float w, float h, int alpha) {
  return vertical_black_fade(pixels, width, height, stride, x, y, w, h, 0, alpha);
}

extern "C" int header_fade(uint8_t *pixels, int width, int height, int64_t stride,
                           float x, float y, float w, float h, int alpha) {
  return vertical_black_fade(pixels, width, height, stride, x, y, w, h, alpha, 0);
}

// Check this before setting ctypes argument types: older libraries have no
// version export and accept one fewer float, so must not use the new call.
extern "C" int overlay_raster_abi_version() {
  return 2;
}

// pixels points at the TOP-LEFT pixel; row_stride is signed, in bytes. The
// caller retains the writable premultiplied RGBA8 buffer until this returns.
// xy is an even ribbon: near-left through far-left, then far-right through
// near-right. Colors are straight RGBA packed little endian. Coordinates,
// gradient, clip and all fade widths are logical pixels, before uniform scale.
// Returns -1 for invalid arguments without drawing, otherwise 0.
extern "C" int overlay_raster(uint8_t *pixels, int width, int height, int64_t row_stride,
                              const float *xy, int count, const uint32_t *ramp, int ramp_count,
                              float gradient_tx, float gradient_ty, float gradient_t0,
                              float clip_x, float clip_y, float clip_w, float clip_h, float scale,
                              float side_feather_px, float screen_entry_px, float bottom_fade_px, float cap_fade_px,
                              float end_fade_px) {
  if (!valid_framebuffer(pixels, width, height, row_stride) || xy == nullptr || ramp == nullptr ||
      count < 4 || count > MAX_POINTS || count % 2 != 0 || ramp_count < 1 || ramp_count > MAX_COLORS ||
      reinterpret_cast<uintptr_t>(pixels) % alignof(uint32_t) != 0 || row_stride % alignof(uint32_t) != 0) return -1;
  const float arguments[] = {gradient_tx, gradient_ty, gradient_t0, clip_x, clip_y, clip_w, clip_h, scale,
                            side_feather_px, screen_entry_px, bottom_fade_px, cap_fade_px, end_fade_px};
  for (float value : arguments) if (!finite_coordinate(value)) return -1;
  if (scale <= 0.0f || clip_w < 0.0f || clip_h < 0.0f || side_feather_px < 0.0f ||
      screen_entry_px < 0.0f || bottom_fade_px < 0.0f || cap_fade_px < 0.0f || end_fade_px < 0.0f) return -1;
  const float scaled_arguments[] = {clip_x * scale, clip_y * scale, clip_w * scale, clip_h * scale,
                                   side_feather_px * scale, screen_entry_px * scale, bottom_fade_px * scale,
                                   cap_fade_px * scale, end_fade_px * scale};
  for (float value : scaled_arguments) if (!finite_coordinate(value)) return -1;

  Point points[MAX_POINTS];
  for (int i = 0; i < count; ++i) {
    points[i] = {xy[2 * i] * scale, xy[2 * i + 1] * scale};
    if (!finite_coordinate(points[i].x) || !finite_coordinate(points[i].y)) return -1;
  }
  // Match the UI's scaled scissor: truncate its origin, round its size up.
  float raw_left = std::trunc(clip_x * scale);
  float raw_top = std::trunc(clip_y * scale);
  int clip_left = static_cast<int>(std::clamp(raw_left, 0.0f, static_cast<float>(width)));
  int clip_top = static_cast<int>(std::clamp(raw_top, 0.0f, static_cast<float>(height)));
  int clip_right = static_cast<int>(std::clamp(raw_left + std::ceil(clip_w * scale), 0.0f, static_cast<float>(width)));
  int clip_bottom = static_cast<int>(std::clamp(raw_top + std::ceil(clip_h * scale), 0.0f, static_cast<float>(height)));
  if (clip_left >= clip_right || clip_top >= clip_bottom) return 0;

  Paint paint{};
  for (int i = 0; i < ramp_count; ++i) paint.colors[i] = premultiply(ramp[i]);
  paint.color_count = ramp_count;
  paint.tx = gradient_tx / scale;
  paint.ty = gradient_ty / scale;
  paint.t0 = gradient_t0;
  if (!std::isfinite(paint.tx) || !std::isfinite(paint.ty)) return -1;
  paint.screen_left = clip_left;
  paint.screen_right = clip_right;
  float screen_width = std::min(screen_entry_px * scale, (clip_right - clip_left) * 0.5f);
  paint.screen_inverse = screen_width > 0.0f ? 1.0f / screen_width : 0.0f;
  paint.bottom = clip_bottom;
  float bottom_width = std::min(bottom_fade_px * scale, static_cast<float>(clip_bottom - clip_top));
  paint.bottom_inverse = bottom_width > 0.0f ? 1.0f / bottom_width : 0.0f;
  paint.start = cap_plane(points, count, 0, 1, cap_fade_px, scale);
  paint.end = cap_plane(points, count, count / 2 - 1, -1, end_fade_px, scale);
  const float coefficients[] = {paint.screen_inverse, paint.bottom_inverse, paint.start.x, paint.start.y, paint.start.offset,
                                paint.end.x, paint.end.y, paint.end.offset};
  for (float value : coefficients) if (!std::isfinite(value)) return -1;

  Edge edges[MAX_POINTS];
  int edge_count = 0;
  int first_row = clip_bottom;
  int last_row = clip_top;
  for (int i = 0; i < count; ++i) {
    Point p = points[i];
    Point q = points[(i + 1) % count];
    if (p.y == q.y) continue;
    bool down = q.y > p.y;
    Point top = down ? p : q;
    Point bottom = down ? q : p;
    float slope = (bottom.x - top.x) / (bottom.y - top.y);
    if (!std::isfinite(slope)) return -1;
    // The two caps retain their own longitudinal opacity, not side feathering.
    bool side = i != count / 2 - 1 && i != count - 1;
    float feather = side && side_feather_px > 0.0f ? side_feather_px * scale * std::hypot(1.0f, slope) : 0.0f;
    if (!std::isfinite(feather)) return -1;
    Edge edge{top.x, top.y, slope, feather, first_pixel(top.y, clip_top, clip_bottom),
              first_pixel(bottom.y, clip_top, clip_bottom), down ? 1 : -1};
    if (edge.first_row >= edge.end_row) continue;
    first_row = std::min(first_row, edge.first_row);
    last_row = std::max(last_row, edge.end_row);
    edges[edge_count++] = edge;
  }
  if (edge_count == 0) return 0;
  std::sort(edges, edges + edge_count, [](const Edge &a, const Edge &b) { return a.first_row < b.first_row; });

  int active[MAX_POINTS];
  int active_count = 0;
  int next_edge = 0;
  Crossing crossings[MAX_POINTS];
  for (int y = first_row; y < last_row; ++y) {
    int remaining = 0;
    for (int i = 0; i < active_count; ++i) if (edges[active[i]].end_row > y) active[remaining++] = active[i];
    active_count = remaining;
    while (next_edge < edge_count && edges[next_edge].first_row == y) active[active_count++] = next_edge++;
    for (int i = 0; i < active_count; ++i) {
      const Edge &edge = edges[active[i]];
      Crossing crossing{edge.x + (y + 0.5f - edge.y) * edge.dx_dy, edge.feather, edge.winding};
      int j = i;
      for (; j > 0 && crossings[j - 1].x > crossing.x; --j) crossings[j] = crossings[j - 1];
      crossings[j] = crossing;
    }
    auto *destination = reinterpret_cast<uint32_t *>(pixels + static_cast<ptrdiff_t>(y) * row_stride);
    int winding = 0;
    int start = 0;
    for (int i = 0; i < active_count; ++i) {
      if (winding == 0) start = i;
      winding += crossings[i].winding;
      if (winding == 0) {
        int x0 = first_pixel(crossings[start].x, clip_left, clip_right);
        int x1 = first_pixel(crossings[i].x, clip_left, clip_right);
        // Internal crossings in a self-overlapping ribbon are not its outline.
        // Merge nonzero spans so they get neither a seam nor a second blend.
        if (x0 < x1) fill_span(destination, x0, x1, y, crossings[start], crossings[i], paint);
      }
    }
  }
  return 0;
}
