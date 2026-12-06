"""Ground projection and screen placement for lead indicators."""
import math
import numpy as np

from openpilot.selfdrive.ui.onroad.lead_bar_geometry import path_bounds_at_y


def lead_fill_alpha(d_rel, v_rel):
  """The regular lead's distance/closing-speed red fill, over opaque yellow."""
  if d_rel >= 40.:
    return 0
  return int(min(max(255 * (1. - d_rel / 40. + max(0., -v_rel / 10.)), 0.), 255.))


def project_lead_bar(path, d_rel, y_rel, height, transform, edges=(-.9, .9), scale=1.):
  """Project a ground patch from the lead back toward the camera, following the road."""
  empty = np.empty((0, 2), dtype=np.float32)
  if not len(path) or not (0. < d_rel < math.inf and math.isfinite(y_rel) and math.isfinite(height)):
    return empty

  x = np.array([d_rel, d_rel - min(6., .25 * d_rel)])
  path_y = np.interp(x, path[:, 0], path[:, 1])
  y = path_y - path_y[0] - y_rel
  z = np.interp(x, path[:, 0], path[:, 2]) + height
  far_x, near_x = x
  far_y, near_y = y
  far_z, near_z = z
  left, right = edges
  corners = np.array(((far_x, far_y + left, far_z), (near_x, near_y + left, near_z),
                      (near_x, near_y + right, near_z), (far_x, far_y + right, far_z)))
  pts = transform @ corners.T
  if not np.all(np.isfinite(pts)) or np.any(pts[2] <= 1e-6):
    return empty
  bar = (pts[:2] / pts[2]).T

  far_left, near_left, near_right, far_right = bar
  dx, dy = ((near_left + near_right) - (far_left + far_right)) * .5
  length = math.hypot(dx, dy)
  if length <= 1e-6:
    return empty
  ratio = min(max(length, 3. * scale), 10. * scale) / length
  bar[1] = far_left + (near_left - far_left) * ratio
  bar[2] = far_right + (near_right - far_right) * ratio
  return bar.astype(np.float32)


def place_lead_bar(bar, rect, projected_path, clip_margin):
  """Lower the 3X marker onto clear road and size it to the path at its displayed row."""
  if not bar.size:
    return None
  rx, ry, width, height = rect
  if min(width, height) <= 0:
    return None
  # Use the same expanded camera region as the other projected road overlays.
  # A bumper far outside the camera should not pin a marker to the bottom edge.
  anchor_x, anchor_y = (bar[0] + bar[3]) * .5
  if not (rx - clip_margin <= anchor_x <= rx + width + clip_margin and ry - clip_margin <= anchor_y <= ry + height + clip_margin):
    return None
  scale = min(width / 1080., height / 540.)
  bar = bar.copy()
  bar[:, 1] += 11. * scale
  bottom = bar[:, 1].max()
  if bottom < ry:
    return None
  if bottom > ry + height:
    bar[:, 1] -= bottom - (ry + height)

  bounds = path_bounds_at_y(projected_path, float(bar[:, 1].mean()))
  if bounds is not None:
    # Scale the two cross-road edges about their own centers. Their taper, roll
    # and the lateral position of a lead on a curve survive a path-width change.
    far_left, near_left, near_right, far_right = bar[:, 0]
    projected_width = (abs(far_right - far_left) + abs(near_right - near_left)) * .5
    if projected_width > 1e-6:
      ratio = (bounds[1] - bounds[0]) / projected_width
      far_center = (far_left + far_right) * .5
      near_center = (near_left + near_right) * .5
      bar[:, 0] = (far_center + (far_left - far_center) * ratio, near_center + (near_left - near_center) * ratio,
                   near_center + (near_right - near_center) * ratio, far_center + (far_right - far_center) * ratio)

  # The camera scissor clips the original polygon cleanly at either side.
  if bar[:, 0].max() <= rx or bar[:, 0].min() >= rx + width:
    return None
  return bar
