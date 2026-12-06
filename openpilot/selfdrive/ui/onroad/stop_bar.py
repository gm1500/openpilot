"""Path-wide ground bars with Batmobile's approach and stop/hold colours."""
import math
from dataclasses import dataclass

import numpy as np

from openpilot.selfdrive.ui.onroad.lead_geometry import lead_fill_alpha
from openpilot.selfdrive.ui.onroad.lead_bar_geometry import nearest_path_bounds_at_y, path_bounds_at_y
from openpilot.selfdrive.ui.onroad.model_stop import distance_label
from openpilot.selfdrive.ui.onroad.stop_bar_animation import valid_path

STOP_BAR_LENGTH = 10.  # projected pixels at the base C3X drawing scale
PATH_EDGES = (-.9, .9)  # same world-space half-width as the rendered planned path
NEXT_CORNER = np.array([1, 2, 3, 0])
ADJACENT_EDGES = np.array([[3, 0], [0, 1], [1, 2], [2, 3]])


def stop_bar_geometry(marker, camera_height, project, rect, *, path=None, projected_path=None):
  """Keep the marker's depth, then match the drawn path at each displayed row."""
  scale = min(rect.width / 1080., rect.height / 540.)
  x, y = rect.x + rect.width / 2, rect.y + rect.height - 72 * scale
  h = STOP_BAR_LENGTH * scale
  points = np.array([(x, y), (x, y), (x, y + h), (x, y + h)])
  path = valid_path(path)
  docked = True
  if (marker.position is not None and all(math.isfinite(v) for v in (*marker.position, marker.yaw, camera_height)) and
      marker.position[0] >= .5 and .5 <= camera_height <= 3.):
    point = np.asarray(marker.position, dtype=float)
    near = point - min(6., .25 * point[0]) * np.array([math.cos(marker.yaw), math.sin(marker.yaw), 0.])
    if path is not None:
      near[0] = point[0] - min(6., .25 * point[0])
      for axis in (1, 2):
        near[axis] = point[axis] + np.interp(near[0], path[:, 0], path[:, axis]) - np.interp(point[0], path[:, 0], path[:, axis])
    corners = (point + (0., PATH_EDGES[0], camera_height), point + (0., PATH_EDGES[1], camera_height),
               near + (0., PATH_EDGES[1], camera_height), near + (0., PATH_EDGES[0], camera_height))
    projected = [project(*corner) for corner in corners]
    if all(p is not None and all(math.isfinite(v) for v in p) for p in projected):
      bar = np.asarray(projected, dtype=float)
      far, close = bar[[0, 1]], bar[[3, 2]]
      length = np.linalg.norm(close.mean(axis=0) - far.mean(axis=0))
      if length > 1e-6:
        bar[[3, 2]] = far + (close - far) * np.clip(length, 3 * scale, STOP_BAR_LENGTH * scale) / length
        if np.ptp(bar[:, 0]) <= rect.width - 32 * scale:
          points, docked = bar, False

  if docked:
    # Prefer the visible planned path, including when its last projected row is
    # above the dock. Without it, project the same 0.9 m path half-width instead
    # of retaining a fixed screen width or falling back to perceived lanes.
    bounds = nearest_path_bounds_at_y(projected_path, y)
    if bounds is None and math.isfinite(camera_height) and .5 <= camera_height <= 3.:
      usable = path[path[:, 0] >= .5] if path is not None else ()
      reference = usable[0] if len(usable) else np.array([1., 0., 0.])
      projected = [project(*(reference + (0., edge, camera_height))) for edge in PATH_EDGES]
      if all(p is not None and all(math.isfinite(v) for v in p) for p in projected):
        width = min(abs(projected[1][0] - projected[0][0]), rect.width - 32 * scale)
        bounds = (x - width / 2, x + width / 2)
    if bounds is not None:
      points[[0, 3], 0], points[[1, 2], 0] = bounds

  # Keep the transverse edges level on the display, including on a banked road.
  # Their midpoints retain the projected depth and lateral motion of the stop.
  points[:2, 1] = points[:2, 1].mean()
  points[2:, 1] = points[2:, 1].mean()

  # Retain the close/held-stop dock when the target leaves the camera view.
  low = np.array([rect.x + 16 * scale, rect.y + 16 * scale])
  high = np.array([rect.x + rect.width - 16 * scale, rect.y + rect.height - 60 * scale])
  shift = np.maximum(low - points.min(axis=0), 0.) + np.minimum(high - points.max(axis=0), 0.)
  points += shift
  docked |= bool(np.any(shift))
  # At the displayed rows, each edge spans the full width of the visible path.
  bounds_at_y = nearest_path_bounds_at_y if docked else path_bounds_at_y
  for left, right in ((0, 1), (3, 2)):
    bounds = bounds_at_y(projected_path, points[left, 1])
    if bounds is not None:
      points[[left, right], 0] = np.clip(bounds, low[0], high[0])
  return points, docked


def _flat_fan(points):
  points = np.asarray(points)
  following = points[NEXT_CORNER]
  if np.sum(points[:, 0] * following[:, 1] - following[:, 0] * points[:, 1]) > 0:
    points = points[::-1]
  vertices = list(map(tuple, points.tolist()))
  return [tuple(points.mean(axis=0)), *vertices, vertices[0]]


def _inset_quad(points, amount):
  """Inset along the actual edges so a rolled/skewed fill stays in its outline."""
  directions = points[NEXT_CORNER] - points
  lengths = np.linalg.norm(directions, axis=1)
  center = points.mean(axis=0)
  if np.any(lengths < 1e-6):
    return center + .25 * (points - center)
  normals = np.column_stack((-directions[:, 1], directions[:, 0])) / lengths[:, None]
  if np.sum(normals * (center - points)) < 0:
    normals *= -1
  limits = np.sum(normals * points, axis=1)
  amount = min(amount, .75 * np.min(np.sum(normals * center, axis=1) - limits))
  # Intersect adjacent inset edges at all four corners in a single solve.
  matrices = normals[ADJACENT_EDGES]
  if np.any(np.abs(np.linalg.det(matrices)) < 1e-6):
    return center + .25 * (points - center)
  rhs = limits[ADJACENT_EDGES] + amount
  return np.linalg.solve(matrices, rhs[..., None])[..., 0]


@dataclass(frozen=True)
class StopBarLabel:
  text: str
  center_x: float
  bottom_y: float
  opacity: int

  def draw(self, rect, font):
    import raylib_nb as rl
    from openpilot.system.ui.lib.text_measure import measure_text_cached

    scale = min(rect.width / 1080., rect.height / 540.)
    font_size = 22 * scale
    bounds = measure_text_cached(font, self.text, font_size)
    font_size *= min(1., (rect.width - 40 * scale) / max(bounds.x, 1.))
    bounds = measure_text_cached(font, self.text, font_size)
    width, height = bounds.x + 20 * scale, bounds.y + 12 * scale
    x = np.clip(self.center_x - width / 2, rect.x + 8 * scale, rect.x + rect.width - width - 8 * scale)
    y = min(self.bottom_y + 8 * scale, rect.y + rect.height - height - 8 * scale)
    rl.draw_rectangle_rounded(rl.Rectangle(x, y, width, height), .2, 8, rl.Color(0, 0, 0, round(190 * self.opacity / 255)))
    rl.draw_text_ex(font, self.text, rl.Vector2(x + 10 * scale, y + 6 * scale), font_size, 0, rl.Color(255, 255, 255, self.opacity))


def draw_stop_bar(marker, speed, camera_height, project, rect, metric, *, path=None, projected_path=None, opacity=None) -> StopBarLabel | None:
  import raylib_nb as rl

  points, docked = stop_bar_geometry(marker, camera_height, project, rect, path=path, projected_path=projected_path)
  if marker.trajectory_only and docked:
    return  # an approach cue belongs down the road, never in the near-stop dock
  scale = min(rect.width / 1080., rect.height / 540.)
  opacity = int(round(255 * np.clip(marker.opacity if opacity is None else opacity, 0., 1.)))
  if opacity <= 0:
    return
  # Trajectory-only targets stay green. Stop/hold targets retain the regular
  # lead's yellow outline and dynamic distance/closing-speed fill.
  alpha = lead_fill_alpha(marker.distance, -max(0., speed)) if marker.distance is not None and not marker.trajectory_only else 0
  base = np.array([23., 134., 68.]) if marker.trajectory_only else np.array([218., 202., 37.])
  red = np.array([201., 34., 49.])
  rgb = np.rint(base + alpha / 255. * (red - base)).astype(int)
  outline = _flat_fan(points)
  rl.draw_triangle_fan(outline, len(outline), rl.Color(*map(int, base), opacity))
  if alpha:
    inner = _inset_quad(points, 2 * scale)
    outline = _flat_fan(inner)
    rl.draw_triangle_fan(outline, len(outline), rl.Color(*map(int, rgb), opacity))

  suffix = '  BRAKE HOLD' if marker.held else '  OFF SCREEN' if docked and not marker.standstill else ''
  label = f'{marker.label}  {distance_label(marker, metric)}{suffix}'
  return StopBarLabel(label, float(points[:, 0].mean()), float(points[:, 1].max()), opacity)
