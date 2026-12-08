"""Logical-pixel dimensions for camera overlay fades."""
import numpy as np

ENTRY_FADE_FRACTION = 64. / 1080.
BOTTOM_FADE_FRACTION = .25
PATH_END_FADE_FRACTION = .12


def nominal_lane_width(transform, rect, ground_height, half_width, offset=(0., 0.)):
  """Project a full-confidence lane stroke at the viewport bottom."""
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
