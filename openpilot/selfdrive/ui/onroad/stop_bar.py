"""Batmobile horizontal stop bar with a distance label below the path marker."""
import numpy as np

from openpilot.selfdrive.ui.onroad.stop_bar_geometry import _flat_fan, _inset_quad, stop_bar_geometry


def bar_colors(marker, speed):
  if marker.approaching:
    return (23, 134, 68), None
  # Match the original real-lead colour response for a stationary obstacle.
  yellow = (218, 202, 37)
  if marker.distance >= 40.:
    return yellow, None
  alpha = np.clip(1. - marker.distance / 40. + max(0., speed) / 10., 0., 1.)
  fill = np.rint(yellow + alpha * (np.array([201, 34, 49]) - yellow))
  return yellow, tuple(map(int, fill))


def draw_stop_bar(marker, speed, camera_height, project, rect, font, path, projected_path):
  import raylib_nb as rl

  points, docked = stop_bar_geometry(marker, camera_height, project, rect, path=path, projected_path=projected_path)
  if marker.approaching and docked:
    return  # a green approach belongs down the road, never in the near-stop dock
  scale = min(rect.width / 1080., rect.height / 540.)
  outline, fill = bar_colors(marker, speed)
  fan = _flat_fan(points)
  rl.draw_triangle_fan(fan, len(fan), rl.Color(*outline, 255))
  if fill is not None:
    fan = _flat_fan(_inset_quad(points, 2 * scale))
    rl.draw_triangle_fan(fan, len(fan), rl.Color(*fill, 255))

  _draw_label(marker.text, points[:, 0].mean(), points[:, 1].max() + 8 * scale, rect, font, scale)


def draw_slowdown(rect, font):
  # Keep advisory text off the horizon, with no projected bar or estimated range.
  scale = min(rect.width / 1080., rect.height / 540.)
  _draw_label('SLOWDOWN AHEAD', rect.x + rect.width / 2, rect.y + .78 * rect.height, rect, font, scale, (255, 220, 145))


def _draw_label(text, center, top, rect, font, scale, color=(255, 255, 255)):
  import raylib_nb as rl
  from openpilot.system.ui.lib.text_measure import measure_text_cached

  font_size = 22 * scale
  bounds = measure_text_cached(font, text, font_size)
  font_size *= min(1., (rect.width - 40 * scale) / max(bounds.x, 1.))
  bounds = measure_text_cached(font, text, font_size)
  width, height = bounds.x + 20 * scale, bounds.y + 12 * scale
  x = np.clip(center - width / 2, rect.x + 8 * scale, rect.x + rect.width - width - 8 * scale)
  y = min(top, rect.y + rect.height - height - 8 * scale)
  rl.draw_rectangle_rounded(rl.Rectangle(x, y, width, height), .2, 8, rl.Color(0, 0, 0, 190))
  rl.draw_text_ex(font, text, rl.Vector2(x + 10 * scale, y + 6 * scale), font_size, 0, rl.Color(*color, 255))
