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

  # Usually only two of this small polygon's edges cross the row.
  vertices = points.tolist()
  y = float(y)
  x0, y0 = vertices[-1]
  left, right = math.inf, -math.inf
  for x1, y1 in vertices:
    dy = y1 - y0
    if abs(dy) <= 1e-9:
      if abs(y0 - y) <= 1e-9:
        left, right = min(left, x0, x1), max(right, x0, x1)
    elif y0 <= y <= y1 or y1 <= y <= y0:
      x = x0 + (y - y0) / dy * (x1 - x0)
      left, right = min(left, x), max(right, x)
    x0, y0 = x1, y1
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
