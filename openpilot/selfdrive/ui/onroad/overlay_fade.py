"""Screen-space ribbon feathering. Geometry is built only when an overlay changes."""
import numpy as np


SCREEN_FADE = 64.0
START_FADE = 48.0


def _smoothstep(value):
  value = np.clip(value, 0., 1.)
  return value * value * (3. - 2. * value)


def nominal_lane_width(transform, rect, ground_height, half_width, offset=(0., 0.)):
  """Project a nominal ground-plane stroke at the viewport bottom, independent of paint confidence."""
  _, y, _, height = rect
  screen_y = y + height - offset[1]
  matrix = np.asarray(transform, dtype=float)
  denominator = screen_y * matrix[2, 0] - matrix[1, 0]
  fallback = 18. * height / 1080.
  if abs(denominator) < 1e-6:
    return fallback
  distance = ground_height * (matrix[1, 2] - screen_y * matrix[2, 2]) / denominator
  if not np.isfinite(distance) or distance <= 0.:
    return fallback
  points = matrix @ np.array([[distance, distance], [-half_width, half_width], [ground_height, ground_height]])
  if np.any(points[2] <= 1e-6):
    return fallback
  width = float(np.linalg.norm(points[:2, 1] / points[2, 1] - points[:2, 0] / points[2, 0]))
  return float(np.clip(width, 6. * height / 1080., .08 * height)) if np.isfinite(width) else fallback


def _split_triangles(triangles, axis, stops):
  """Vectorized clipping at mask/gradient breakpoints, retaining winding and alpha."""
  if not len(triangles):
    return triangles
  stops = np.asarray(stops)
  stops = stops[(stops > triangles[:, :, axis].min() + 1e-5) & (stops < triangles[:, :, axis].max() - 1e-5)]
  for stop in stops:
    values = triangles[:, :, axis]
    crossing = (values.min(axis=1) < stop - 1e-5) & (values.max(axis=1) > stop + 1e-5)
    if not crossing.any():
      continue
    selected = triangles[crossing]
    above = selected[:, :, axis] >= stop
    isolated = np.argmax(np.where(above.sum(axis=1)[:, None] == 1, above, ~above), axis=1)
    ordered = selected[np.arange(len(selected))[:, None], (isolated[:, None] + np.arange(3)) % 3]
    a, b, c = ordered[:, 0], ordered[:, 1], ordered[:, 2]
    p = a + ((stop - a[:, axis]) / (b[:, axis] - a[:, axis]))[:, None] * (b - a)
    q = a + ((stop - a[:, axis]) / (c[:, axis] - a[:, axis]))[:, None] * (c - a)
    triangles = np.concatenate((triangles[~crossing], np.stack((a, p, q), axis=1),
                                np.stack((p, b, c), axis=1), np.stack((p, c, q), axis=1)))
  return triangles


def _clip_core(points, rect, edge):
  x, y, width, height = rect
  for axis, bound, lower in ((0, x + edge, True), (0, x + width - edge, False),
                             (1, y, True), (1, y + height - edge, False)):
    if not len(points):
      break
    previous = np.roll(points, 1, axis=0)
    inside = points[:, axis] >= bound if lower else points[:, axis] <= bound
    crossing = inside != np.roll(inside, 1)
    delta = points[:, axis] - previous[:, axis]
    fraction = np.divide(bound - previous[:, axis], delta, out=np.zeros(len(points)), where=crossing)
    intersections = previous + fraction[:, None] * (points - previous)
    points = np.stack((intersections, points), axis=1)[np.stack((crossing, inside), axis=1)]
  return np.ascontiguousarray(points, dtype=np.float32)


def _ribbon_geometry(points, rect, feather_px, screen_fade_px, start_fade_px, gradient_y, separate_core):
  """Return disjoint triangle vertices and opacity within the original ribbon footprint.

  points follows ModelRenderer's left-near-to-far + right-far-to-near order.
  Side feathering is inward; viewport/start fades are spatial, never delayed over time.
  Only the fade bands and colour stops add tessellation to the original model rows.
  """
  points = np.asarray(points, dtype=float)
  empty = ([], np.empty((0, 2), dtype=np.float32), np.empty(0, dtype=np.float32))
  if points.ndim != 2 or points.shape[1] != 2 or len(points) < 4 or len(points) % 2 or not np.all(np.isfinite(points)):
    return empty
  x, y, width, height = rect
  if not np.all(np.isfinite(rect)) or width <= 0. or height <= 0.:
    return empty
  left, right = points[:len(points) // 2], points[len(points) // 2:][::-1]
  lengths = .5 * (np.linalg.norm(np.diff(left, axis=0), axis=1) + np.linalg.norm(np.diff(right, axis=0), axis=1))
  distances = np.concatenate(([0.], np.cumsum(lengths)))
  start = max(float(start_fade_px), 1e-6)
  cap = np.stack((left[0], right[0]))
  visible_cap = not (np.all(cap[:, 0] <= x) or np.all(cap[:, 0] >= x + width) or np.all(cap[:, 1] >= y + height))
  cap_stops = np.arange(1, 5) * start / 4. if visible_cap else np.empty(0)
  fractions = np.divide(cap_stops[None, :] - distances[:-1, None], lengths[:, None],
                        out=np.full((len(lengths), len(cap_stops)), -1.), where=lengths[:, None] > 1e-6)
  valid = (fractions > 0.) & (fractions < 1.)
  segment, column = np.nonzero(valid)
  parameters = np.concatenate((np.arange(len(left)), segment + fractions[segment, column]))
  parameters.sort()
  indices = np.minimum(parameters.astype(int), len(left) - 2)
  fraction = (parameters - indices)[:, None]
  left = left[indices] + fraction * (left[indices + 1] - left[indices])
  right = right[indices] + fraction * (right[indices + 1] - right[indices])
  distance = distances[indices] + fraction[:, 0] * lengths[indices]
  span = right - left
  widths = np.linalg.norm(span, axis=1)
  if feather_px > 0.:
    inset = np.divide(np.minimum(feather_px, widths * .45), widths, out=np.zeros_like(widths), where=widths > 1e-6)
    columns = np.stack((np.zeros(len(left)), inset, 1. - inset, np.ones(len(left))), axis=1)
    side_alpha = np.array([0., 1., 1., 0.])
  else:
    columns = np.broadcast_to([0., 1.], (len(left), 2))
    side_alpha = np.ones(2)
  coords = left[:, None, :] + columns[:, :, None] * span[:, None, :]
  alpha = (_smoothstep(distance[:, None] / start) if visible_cap else np.ones((len(distance), 1))) * side_alpha
  core = []
  if separate_core:
    full_rows = (distance >= start - 1e-5) if visible_cap else np.ones(len(distance), dtype=bool)
    inner = coords[full_rows, 1:3] if feather_px > 0. else coords[full_rows]
    if len(inner) >= 2:
      polygon = np.concatenate((inner[:, 0], inner[::-1, 1]))
      polygon = _clip_core(polygon, rect, screen_fade_px)
      if len(polygon) >= 3:
        core = [polygon]
  vertices = np.concatenate((coords, alpha[:, :, None]), axis=2)
  a, b, c, d = vertices[:-1, :-1], vertices[:-1, 1:], vertices[1:, :-1], vertices[1:, 1:]
  triangles = np.concatenate((np.stack((a, b, c), axis=2).reshape(-1, 3, 3),
                              np.stack((b, d, c), axis=2).reshape(-1, 3, 3)))
  coords = triangles[:, :, :2]
  intersects = ((coords[:, :, 0].max(axis=1) > x) & (coords[:, :, 0].min(axis=1) < x + width) &
                (coords[:, :, 1].max(axis=1) > y) & (coords[:, :, 1].min(axis=1) < y + height))
  triangles = triangles[intersects]
  if not len(triangles):
    return empty
  edge = max(float(screen_fade_px), 1e-6)
  levels = np.array([0., edge])
  # Split exactly at viewport/fade boundaries. Even a ribbon with both initial
  # vertices offscreen retains its interior and reaches zero at the screen edge.
  triangles = _split_triangles(triangles, 0, np.unique(np.concatenate((x + levels, x + width - levels))))
  triangles = _split_triangles(triangles, 1, np.unique(np.concatenate((y + height - levels, gradient_y))))
  coords = triangles[:, :, :2]
  screen_distance = np.minimum.reduce((coords[:, :, 0] - x, x + width - coords[:, :, 0], y + height - coords[:, :, 1]))
  triangles[:, :, 2] *= np.clip(screen_distance / edge, 0., 1.)
  a, b = coords[:, 1] - coords[:, 0], coords[:, 2] - coords[:, 0]
  area = a[:, 0] * b[:, 1] - a[:, 1] * b[:, 0]
  visible = (np.abs(area) > 1e-5) & (triangles[:, :, 2].max(axis=1) > 0.)
  if separate_core:
    visible &= ~np.all(triangles[:, :, 2] == 1., axis=1)
  output = triangles[visible].reshape(-1, 3).astype(np.float32)
  return core, np.ascontiguousarray(output[:, :2]), np.ascontiguousarray(output[:, 2])


def split_gradient_mesh(points, opacity, gradient_y):
  """Only feather strips need colour-stop tessellation; the native core uses its exact ramp."""
  if not len(points) or not len(gradient_y):
    return points, opacity
  triangles = np.column_stack((points, opacity)).reshape(-1, 3, 3)
  output = _split_triangles(triangles, 1, np.unique(gradient_y)).reshape(-1, 3).astype(np.float32)
  return np.ascontiguousarray(output[:, :2]), np.ascontiguousarray(output[:, 2])


def ribbon_mesh(points, rect, feather_px=0., screen_fade_px=SCREEN_FADE, start_fade_px=START_FADE, gradient_y=()):
  """Complete ribbon mesh, useful for raster/geometry verification."""
  _, vertices, opacity = _ribbon_geometry(points, rect, feather_px, screen_fade_px, start_fade_px, gradient_y, False)
  return vertices, opacity


def ribbon_parts(points, rect, feather_px=0., screen_fade_px=SCREEN_FADE, start_fade_px=START_FADE, gradient_y=()):
  """Native solid/gradient core plus only the transparent fade-band triangles."""
  core, vertices, opacity = _ribbon_geometry(points, rect, feather_px, screen_fade_px, start_fade_px, (), True)
  vertices, opacity = split_gradient_mesh(vertices, opacity, gradient_y)
  return core, vertices, opacity
