"""Camera overlay fades and lane-centering feedback."""
import numpy as np

ENTRY_FADE_FRACTION = 64. / 1080.
BOTTOM_FADE_FRACTION = .25
PATH_END_FADE_FRACTION = .12

PAINT_BLUE = (97, 183, 230)
PAINT_GREEN = (128, 216, 166)
STOCK_ORANGE = (255, 115, 0)
NO_POLICY_COLORS = (None,) * 4, (None,) * 2


def lane_policy_colors(ui, now):
  """Return separate highlights for the model's four lane lines and two road edges."""
  sm = ui.sm

  def fresh(service):
    return (sm.valid[service] and sm.recv_frame[service] >= ui.started_frame and
            0 <= now - sm.recv_time[service] < .3 and 0 <= now - sm.logMonoTime[service] * 1e-9 < .3)

  if not ui.started or not ui.lane_policy_enabled or not fresh('modelV2'):
    return NO_POLICY_COLORS
  state = sm['modelV2'].lanePolicy
  if not state.valid or not state.enabled:
    return NO_POLICY_COLORS

  controlling = (state.active and fresh('carControl') and fresh('carState') and
                 sm['carControl'].latActive and not sm['carState'].steeringPressed)
  color = PAINT_GREEN if controlling else PAINT_BLUE
  sources = state.leftSource, state.rightSource
  lines = (None, *(color if source == 'painted' else None for source in sources), None)
  edges = tuple(STOCK_ORANGE if controlling and source == 'roadEdge' else None for source in sources)
  return lines, edges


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
