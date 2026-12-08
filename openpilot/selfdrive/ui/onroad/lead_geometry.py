"""Ground projection and screen placement for lead indicators."""
import math
import numpy as np

from openpilot.selfdrive.ui.onroad.lead_bar_geometry import path_bounds_at_y


def lead_fill_alpha(d_rel, v_rel):
  """The regular lead's distance/closing-speed red fill, over opaque yellow."""
  if d_rel >= 40.:
    return 0
  return int(np.clip(255 * (1. - d_rel / 40. + max(0., -v_rel / 10.)), 0, 255))


def project_lead_bar(path, d_rel, y_rel, height, transform, edges=(-.9, .9), scale=1.):
  """Project a ground patch from the lead back toward the camera, following the road."""
  empty = np.empty((0, 2), dtype=np.float32)
  if not len(path) or not (0. < d_rel < math.inf and math.isfinite(y_rel) and math.isfinite(height)):
    return empty

  x = np.array([d_rel, d_rel - min(6., .25 * d_rel)])
  path_y = np.interp(x, path[:, 0], path[:, 1])
  y = path_y - path_y[0] - y_rel
  z = np.interp(x, path[:, 0], path[:, 2]) + height
  corners = np.vstack((np.column_stack((x, y + edges[0], z)), np.column_stack((x, y + edges[1], z))[::-1]))
  pts = transform @ corners.T
  if not np.all(np.isfinite(pts)) or np.any(pts[2] <= 1e-6):
    return empty
  bar = (pts[:2] / pts[2]).T

  far, near = bar[[0, 3]], bar[[1, 2]]
  length = np.linalg.norm(near.mean(axis=0) - far.mean(axis=0))
  if length <= 1e-6:
    return empty
  bar[[1, 2]] = far + (near - far) * (np.clip(length, 3. * scale, 10. * scale) / length)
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
  if bar[:, 1].max() < ry:
    return None
  bar[:, 1] -= max(0., bar[:, 1].max() - (ry + height))

  bounds = path_bounds_at_y(projected_path, float(bar[:, 1].mean()))
  if bounds is not None:
    # Scale the two cross-road edges about their own centers. Their taper, roll
    # and the lateral position of a lead on a curve survive a path-width change.
    edge_x = bar[[[0, 3], [1, 2]], 0]
    projected_width = np.abs(edge_x[:, 1] - edge_x[:, 0]).mean()
    if projected_width > 1e-6:
      centers = edge_x.mean(axis=1, keepdims=True)
      bar[[[0, 3], [1, 2]], 0] = centers + (edge_x - centers) * ((bounds[1] - bounds[0]) / projected_width)

  # The camera scissor clips the original polygon cleanly at either side.
  if bar[:, 0].max() <= rx or bar[:, 0].min() >= rx + width:
    return None
  return bar
