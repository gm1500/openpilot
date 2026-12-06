"""Screen-space geometry for the lead indicator."""
import numpy as np

from openpilot.selfdrive.ui.onroad.lead_bar_geometry import path_bounds_at_y


def lead_fill_alpha(d_rel, v_rel):
  """The regular lead's distance/closing-speed red fill, over opaque yellow."""
  if d_rel >= 40.:
    return 0
  return int(np.clip(255 * (1. - d_rel / 40. + max(0., -v_rel / 10.)), 0, 255))


def lead_bar_polygon(point, rect, projected_path, fallback_width):
  """Keep the real lead's lateral position with the path's width at its row."""
  x, y = point
  rx, ry, width, height = rect
  if not np.all(np.isfinite((*point, *rect))) or min(width, height) <= 0:
    return None
  scale = min(width / 1080., height / 540.)
  half_height = 5. * scale
  if y + half_height < ry:
    return None
  y = float(np.clip(y, ry + half_height, ry + height - half_height))
  bounds = path_bounds_at_y(projected_path, y)
  if bounds is None and (not np.isfinite(fallback_width) or fallback_width <= 0):
    return None
  bar_width = bounds[1] - bounds[0] if bounds is not None else fallback_width
  # Clip to the camera viewport without moving the marker toward the path center.
  left, right = max(rx, x - bar_width / 2), min(rx + width, x + bar_width / 2)
  if right <= left:
    return None
  return np.array(((left, y - half_height), (left, y + half_height),
                   (right, y + half_height), (right, y - half_height)), dtype=np.float32)
