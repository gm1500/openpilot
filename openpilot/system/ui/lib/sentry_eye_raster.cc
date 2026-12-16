// Single-pass radial Sentry eye compositing. Packed RGBA blending is adapted
// from commaai/raylib src/rcpu.c; this altered version adds bounded radial LUTs.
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
#include <limits>

namespace {
constexpr int RADIAL_SAMPLES = 4096;
constexpr int MAX_DIMENSION = 1 << 20;
constexpr float MAX_COORDINATE = 1.0e7f;

struct Color { float r = 0.0f, g = 0.0f, b = 0.0f, a = 0.0f; };
float unit(float value) { return std::clamp(value, 0.0f, 1.0f); }
Color rgba(int r, int g, int b, int a) {
  float alpha = std::clamp(a, 0, 255) / 255.0f;
  return {r * alpha, g * alpha, b * alpha, alpha};
}
Color opacity(Color color, float alpha) {
  alpha = unit(alpha);
  return {color.r * alpha, color.g * alpha, color.b * alpha, color.a * alpha};
}
Color over(Color destination, Color source) {
  float remaining = 1.0f - source.a;
  return {source.r + destination.r * remaining, source.g + destination.g * remaining,
          source.b + destination.b * remaining, source.a + destination.a * remaining};
}
Color gradient(float radius, float extent, Color inner, Color outer) {
  if (radius >= extent) return {};
  float fraction = radius / extent;
  // Raylib interpolates straight RGBA before blending. In particular, BLANK
  // has zero RGB as well as zero alpha, giving the original quadratic halo.
  float inner_factor = inner.a > 0.0f ? (1.0f - fraction) / inner.a : 0.0f;
  float outer_factor = outer.a > 0.0f ? fraction / outer.a : 0.0f;
  float alpha = inner.a + (outer.a - inner.a) * fraction;
  Color color{(inner.r * inner_factor + outer.r * outer_factor) * alpha,
              (inner.g * inner_factor + outer.g * outer_factor) * alpha,
              (inner.b * inner_factor + outer.b * outer_factor) * alpha, alpha};
  return opacity(color, extent + .5f - radius);
}
uint32_t byte(float value) { return static_cast<uint32_t>(std::clamp(value + .5f, 0.0f, 255.0f)); }
uint32_t pack(Color color) {
  return byte(color.r) | (byte(color.g) << 8) | (byte(color.b) << 16) | (byte(color.a * 255.0f) << 24);
}
inline uint32_t multiply(uint32_t color, uint32_t a) {
  uint32_t rb = (color & 0x00ff00ffU) * a + 0x00800080U;
  uint32_t ga = ((color >> 8) & 0x00ff00ffU) * a + 0x00800080U;
  rb = ((rb + ((rb >> 8) & 0x00ff00ffU)) >> 8) & 0x00ff00ffU;
  ga = (ga + ((ga >> 8) & 0x00ff00ffU)) & 0xff00ff00U;
  return rb | ga;
}
int first_pixel(float value, int limit) {
  return static_cast<int>(std::ceil(std::clamp(value - .5f, 0.0f, static_cast<float>(limit))));
}
}  // namespace

extern "C" int sentry_eye_raster_abi_version() { return 1; }

// pixels is the top-left premultiplied RGBA pixel. A signed row stride supports
// raylib's bottom-up framebuffer without copying pixels.
extern "C" int sentry_eye_raster(uint8_t *pixels, int width, int height, int64_t row_stride,
                                float clip_x, float clip_y, float clip_w, float clip_h, float global_scale,
                                float center_x, float center_y, float eye_scale, float fade, float glow,
                                float gyro_radius, float gyro_alpha) {
  if (pixels == nullptr || width <= 0 || height <= 0 || width > MAX_DIMENSION || height > MAX_DIMENSION ||
      row_stride == std::numeric_limits<int64_t>::min() || row_stride % 4 != 0 ||
      reinterpret_cast<uintptr_t>(pixels) % 4 != 0) return -1;
  int64_t absolute_stride = row_stride < 0 ? -row_stride : row_stride;
  if (absolute_stride < static_cast<int64_t>(width) * 4 ||
      absolute_stride > std::numeric_limits<ptrdiff_t>::max() / height) return -1;
  const float arguments[] = {clip_x, clip_y, clip_w, clip_h, global_scale, center_x, center_y,
                            eye_scale, fade, glow, gyro_radius, gyro_alpha};
  for (float value : arguments) if (!std::isfinite(value) || std::abs(value) > MAX_COORDINATE) return -1;
  if (clip_w < 0.0f || clip_h < 0.0f || global_scale <= 0.0f || eye_scale <= 0.0f ||
      fade < 0.0f || fade > 1.0f || glow < 0.0f || glow > 1.0f || gyro_radius < 0.0f ||
      gyro_alpha < 0.0f || gyro_alpha > 255.0f) return -1;

  float scale = eye_scale * global_scale;
  float gyro_extent = gyro_radius * global_scale;
  float extent = std::max(95.0f * scale, gyro_alpha > 0.0f ? gyro_extent : 0.0f);
  center_x *= global_scale;
  center_y *= global_scale;
  float clip_right = (clip_x + clip_w) * global_scale;
  float clip_bottom = (clip_y + clip_h) * global_scale;
  clip_x *= global_scale;
  clip_y *= global_scale;
  const float scaled[] = {scale, gyro_extent, extent, center_x, center_y, clip_x, clip_y, clip_right, clip_bottom};
  for (float value : scaled) if (!std::isfinite(value) || std::abs(value) > MAX_COORDINATE) return -1;
  // Guard subnormal products before radial divisions and integer lookup indices.
  if (scale < 1.0e-4f || extent < 1.0e-4f) return -1;
  int x0 = first_pixel(std::max(clip_x, center_x - extent), width);
  int x1 = first_pixel(std::min(clip_right, center_x + extent), width);
  int y0 = first_pixel(std::max(clip_y, center_y - extent), height);
  int y1 = first_pixel(std::min(clip_bottom, center_y + extent), height);
  if (x1 <= x0 || y1 <= y0) return 0;

  const Color gyro_color = rgba(255, 0, 0, static_cast<int>(gyro_alpha));
  const Color base_color = rgba(130, 0, 0, static_cast<int>(110.0f * fade));
  const Color bloom_color = rgba(255, 0, 0, static_cast<int>(145.0f * glow));
  const Color body_color = rgba(18, 5, 5, static_cast<int>(255.0f * fade));
  const Color rim_color = rgba(static_cast<int>(110.0f + 145.0f * glow), static_cast<int>(40.0f * (1.0f - glow)),
                               static_cast<int>(40.0f * (1.0f - glow)), static_cast<int>(180.0f * fade + 75.0f * glow));
  const Color iris_inner = rgba(255, 65, 25, static_cast<int>(255.0f * fade));
  const Color iris_outer = rgba(75, 0, 0, static_cast<int>(255.0f * fade));
  const Color core_inner = rgba(255, 190, 130, static_cast<int>(255.0f * fade));
  const Color core_outer = rgba(220, 0, 0, static_cast<int>(120.0f * fade));

  // This 16 KiB profile changes with activity; no per-frame image/mesh or
  // framebuffer copy. Composite all radial layers before touching screen pixels.
  uint32_t ramp[RADIAL_SAMPLES];
  float distance_step = extent / (RADIAL_SAMPLES - 1);
  for (int i = 0; i < RADIAL_SAMPLES; ++i) {
    float r = i * distance_step;
    Color color{};
    if (gyro_alpha > 0.0f && gyro_extent > 0.0f) color = gradient(r, gyro_extent, gyro_color, {});
    color = over(color, gradient(r, 95.0f * scale, base_color, {}));
    float bloom = unit((92.0f * scale - r) / (48.0f * scale));
    color = over(color, opacity(bloom_color, bloom * bloom * unit(r - 44.0f * scale + .5f)));
    color = over(color, opacity(body_color, 44.0f * scale + .5f - r));
    color = over(color, opacity(rim_color, unit(r - 42.0f * scale + .5f) * unit(44.0f * scale + .5f - r)));
    color = over(color, gradient(r, 35.0f * scale, iris_inner, iris_outer));
    color = over(color, gradient(r, 16.0f * scale, core_inner, core_outer));
    ramp[i] = pack(color);
  }

  float inverse_step = 1.0f / distance_step;
  float extent_squared = extent * extent;
  for (int y = y0; y < y1; ++y) {
    auto *destination = reinterpret_cast<uint32_t *>(pixels + static_cast<ptrdiff_t>(y) * row_stride);
    float dy = y + .5f - center_y;
    float dy_squared = dy * dy;
    for (int x = x0; x < x1; ++x) {
      float dx = x + .5f - center_x;
      float squared = dx * dx + dy_squared;
      if (squared >= extent_squared) continue;
      int index = std::min(static_cast<int>(std::sqrt(squared) * inverse_step + .5f), RADIAL_SAMPLES - 1);
      uint32_t source = ramp[index];
      if (source != 0) destination[x] = source + multiply(destination[x], 255 - (source >> 24));
    }
  }
  return 0;
}
