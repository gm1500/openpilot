"""Screen-space geometry for the path-wide virtual stop bar."""
import math

import numpy as np


def path_bounds_at_y(projected_path, y):
  """Intersect the drawn path polygon with the bar's actual screen-space row.

  Include the closing edges and horizontal end caps: the result remains tied to
  the visible path on curves, with camera roll, and at either projected end.
  A missing cross-section returns None instead of inventing a lane width.
  """
  if projected_path is None or not math.isfinite(y):
    return None
  try:
    points = np.asarray(projected_path, dtype=float)
  except (TypeError, ValueError):
    return None
  if points.ndim != 2 or points.shape[1] != 2 or len(points) < 3 or not np.all(np.isfinite(points)):
    return None

  following = np.roll(points, -1, axis=0)
  dy = following[:, 1] - points[:, 1]
  horizontal = np.abs(dy) <= 1e-9
  crossing = (~horizontal & (y >= np.minimum(points[:, 1], following[:, 1])) &
              (y <= np.maximum(points[:, 1], following[:, 1])))
  xs = points[crossing, 0] + (y - points[crossing, 1]) / dy[crossing] * (following[crossing, 0] - points[crossing, 0])
  caps = horizontal & (np.abs(points[:, 1] - y) <= 1e-9)
  xs = np.concatenate((xs, points[caps, 0], following[caps, 0]))
  if len(xs) < 2:
    return None
  left, right = float(xs.min()), float(xs.max())
  return (left, right) if right - left > 1e-6 else None


def nearest_path_bounds_at_y(projected_path, y):
  """Use the nearest visible cross-section only for an off-screen stop dock."""
  bounds = path_bounds_at_y(projected_path, y)
  if bounds is not None or projected_path is None or not math.isfinite(y):
    return bounds
  try:
    points = np.asarray(projected_path, dtype=float)
  except (TypeError, ValueError):
    return None
  if points.ndim != 2 or points.shape[1] != 2 or len(points) < 3 or not np.all(np.isfinite(points)):
    return None
  rows = np.unique(points[:, 1])
  rows = np.r_[rows, .5 * (rows[:-1] + rows[1:])]
  for row in rows[np.argsort(np.abs(rows - y))]:
    bounds = path_bounds_at_y(points, row)
    if bounds is not None:
      return bounds
  return None


def valid_path(path):
  if path is None:
    return None
  path = np.asarray(path, dtype=float)
  if path.ndim != 2 or path.shape[1] != 3 or len(path) < 2 or not np.all(np.isfinite(path)):
    return None
  if np.any(np.diff(path[:, 0]) < -1e-6):
    return None
  return path[np.r_[True, np.diff(path[:, 0]) > 1e-6]]


STOP_BAR_LENGTH = 10.  # projected pixels at the base C3X drawing scale
PATH_EDGES = (-.9, .9)  # same world-space half-width as the rendered planned path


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
  following = np.roll(points, -1, axis=0)
  if np.sum(points[:, 0] * following[:, 1] - following[:, 0] * points[:, 1]) > 0:
    points = points[::-1]
  return [tuple(points.mean(axis=0)), *map(tuple, points), tuple(points[0])]


def _inset_quad(points, amount):
  """Inset along the actual edges so a rolled/skewed fill stays in its outline."""
  directions = np.roll(points, -1, axis=0) - points
  lengths = np.linalg.norm(directions, axis=1)
  center = points.mean(axis=0)
  if np.any(lengths < 1e-6):
    return center + .25 * (points - center)
  normals = np.column_stack((-directions[:, 1], directions[:, 0])) / lengths[:, None]
  if np.sum(normals * (center - points)) < 0:
    normals *= -1
  limits = np.sum(normals * points, axis=1)
  amount = min(amount, .75 * np.min(np.sum(normals * center, axis=1) - limits))
  inner = []
  for i in range(4):
    matrix = normals[[i - 1, i]]
    if abs(np.linalg.det(matrix)) < 1e-6:
      return center + .25 * (points - center)
    inner.append(np.linalg.solve(matrix, limits[[i - 1, i]] + amount))
  return np.asarray(inner)
