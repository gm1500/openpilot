"""Screen-space widths shared by real and virtual lead bars."""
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
