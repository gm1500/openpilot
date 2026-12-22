"""Lower-authority road-edge fallback for the painted-lane policy.

All offsets are relative to the current model path, positive to the right.
No edge observation enters the painted-width learner or bias integrator.
"""
from collections import deque
from dataclasses import dataclass
import math

import numpy as np

from openpilot.selfdrive.modeld.constants import ModelConstants
from openpilot.selfdrive.modeld.lane_geometry import SHAPE_AGREE
from openpilot.selfdrive.modeld.lane_policy import (
  DT, ENGAGE_STEP, MAX_LANE_CHANGE_PROB, MIN_CENTERING_SPEED, RELEASE_STEP, TURN_THRESHOLD, LanePolicy, inner_probs,
)

X = np.asarray(ModelConstants.X_IDXS)
# Include near-field samples and the actual model knots. Extend the check at speed.
SAMPLES = np.unique(np.r_[X[X <= 55.], np.arange(5., 56.)])
MAX_EDGE_STD = .35
MAX_PAINT_INSET = .75  # m, larger separations can include a shoulder or a split
HYBRID_FRAMES = round(1. / DT)
EDGE_FRAMES = round(2. / DT)


@dataclass(frozen=True)
class Corridor:
  sources: tuple[str, str]
  width: float
  limited_width: float
  error: float
  strong: bool

  @property
  def edges_only(self) -> bool:
    return self.sources == ('roadEdge', 'roadEdge')


def _plausible(left: np.ndarray, right: np.ndarray, minimum: float, maximum: float, spread: float) -> bool:
  width = right - left
  return bool(np.all(left < 0.) and np.all(right > 0.) and np.min(width) >= minimum and np.max(width) <= maximum and
              max(np.ptp(width), np.ptp(left), np.ptp(right)) <= spread)


def candidate(output: dict[str, np.ndarray], speed: float, hybrid: bool, edge_only: bool, *, active: bool = False) -> Corridor | None:
  """Qualify the full corridor and constrain it with this frame's closest paint."""
  desire = output['desire_state'][0, 1:5]  # turns and lane changes
  if desire.shape != (4,) or not np.all(desire >= 0.) or not np.sum(desire) <= MAX_LANE_CHANGE_PROB:
    return None
  probs = inner_probs(output)
  if not all(0. <= p <= 1. for p in probs):
    return None
  anchor = int(probs[1] > probs[0])
  other = 1 - anchor
  edges_only = max(probs) < .10
  if edges_only:
    if not edge_only:
      return None
  elif not hybrid or probs[anchor] < .70 or probs[other] >= .70:
    return None  # leave a pair of confident lines to Normal, including disputed pairs

  lines, edges, plan = output['lane_lines'], output['road_edges'], output['plan']
  if (lines.shape != (1, 4, len(X), 2) or edges.shape != (1, 2, len(X), 2) or
      plan.shape != (1, len(X), ModelConstants.PLAN_WIDTH) or output['plan_stds'].shape != plan.shape or
      output['lane_lines_stds'].shape != lines.shape or output['road_edges_stds'].shape != edges.shape):
    return None
  ls, es = output['lane_lines_stds'][0, 1:3, 0, 0], output['road_edges_stds'][0, :, 0, 0]
  if not (np.isfinite(ls).all() and np.isfinite(es).all() and np.all(ls >= 0.) and np.all(es >= 0.)):
    return None
  # A borderline anchor can keep the acquisition window open without
  # earning a strong frame or carrying an active steering correction.
  if edges_only:
    if max(es) > .20:
      return None
  elif ls[anchor] > (.30 if active else .35) or es[other] > MAX_EDGE_STD:
    return None

  px, py = plan[0, :, 0], plan[0, :, 1]
  std = output['plan_stds'][0, :, 1]
  end = max(25., math.ceil(1.5 * speed))
  if (end > SAMPLES[-1] or not np.isfinite(plan[0, :, :2]).all() or not np.all(np.diff(px) > 0.) or
      abs(px[0]) > .05 or px[-1] < end or not np.isfinite(std).all() or np.any(std < 0.)):
    return None
  # Include every breakpoint, including the origin even if the model starts
  # a few millimetres ahead. A paint crossing can occur between plan knots.
  x = np.union1d(SAMPLES[SAMPLES <= end], px[(px > 0.) & (px <= end)])
  if np.max(np.interp(x, px, std)) > .5:
    return None
  path = np.interp(x, px, py)
  paint = np.array([np.interp(x, X, line) - path for line in lines[0, :, :, 0]])
  road = np.array([np.interp(x, X, edge) - path for edge in edges[0, :, :, 0]])
  if not np.isfinite(paint).all() or not np.isfinite(road).all():
    return None
  # Check all four slots. A crossing or out-of-order outer line cannot be
  # ignored just because its probability has not yet reached Normal's floor.
  if (np.any(paint[0] > paint[1]) or np.any(paint[3] < paint[2]) or
      np.any(paint[1] >= 0.) or np.any(paint[2] <= 0.)):
    return None
  left, right = road
  if edges_only:
    if not _plausible(left, right, 3., 3.9, .25) or np.any(paint[1] > left) or np.any(paint[2] < right):
      return None
    sources, strong = ('roadEdge', 'roadEdge'), True
  else:
    # The anchor must be inside its own road edge. The other side must
    # independently describe a lane-sized gap, even if paint limits it below.
    if anchor == 0:
      if np.any(left > paint[1]):
        return None
      left, sources = paint[1], ('painted', 'roadEdge')
    else:
      if np.any(right < paint[2]):
        return None
      right, sources = paint[2], ('roadEdge', 'painted')
    if not _plausible(left, right, 3., 4.2, SHAPE_AGREE):
      return None
    strong = probs[anchor] >= .80 and ls[anchor] <= .25

  # Never extend the target past an emerging inner marking. Treat the
  # nearer prediction as a veto or limit, never as independent permission.
  inner_left, inner_right = np.maximum(left, paint[1]), np.minimum(right, paint[2])
  width, limited = right - left, inner_right - inner_left
  if np.max(width - limited) > MAX_PAINT_INSET or not _plausible(inner_left, inner_right, 2.6, 4.2, SHAPE_AGREE):
    return None
  # Require both midpoints to agree on a direction at every station. Use
  # the smallest displacement, including the near-field estimate.
  full, constrained = .5 * (left + right), .5 * (inner_left + inner_right)
  low, high = min(full.min(), constrained.min()), max(full.max(), constrained.max())
  if low <= 0. <= high or max(abs(low), abs(high)) > .90:
    return None
  return Corridor(sources, float(np.median(width)), float(np.median(limited)), float(low if low > 0. else high), bool(strong))


class CenteringPolicy:
  def __init__(self, logger=None):
    self.normal = LanePolicy(logger)
    self.history: deque[Corridor] = deque(maxlen=EDGE_FRAMES)
    self.last_time: float | None = None
    self._release()

  def _release(self) -> None:
    self.history.clear()
    self.started_at = 0.
    self.active_edge: Corridor | None = None
    self.correction = 0.

  def _track(self, current: Corridor, speed: float, curvature: float, now: float) -> float:
    frames = EDGE_FRAMES if current.edges_only else HYBRID_FRAMES
    if self.history:
      prev = self.history[-1]
      if (prev.sources != current.sources or prev.error * current.error <= 0. or
          abs(prev.error - current.error) > .15 or abs(prev.limited_width - current.limited_width) > .25):
        self._release()
    if not self.history:
      self.started_at = now
    self.history.append(current)
    if len(self.history) > frames:
      self.history.popleft()
    # Require elapsed camera time too, with a small timestamp tolerance.
    if len(self.history) < frames or now - self.started_at < (frames - 1) * DT - .005:
      return 0.
    # Occasional edge jitter should not erase an otherwise stable run.
    # The present frame always passes the absolute bounds above and must
    # also match the middle of the recent width distribution.
    widths = sorted(c.width for c in self.history)
    limited = sorted(c.limited_width for c in self.history)
    strong_count = sum(c.strong for c in self.history)
    trim = 0 if current.edges_only else frames // 10
    if (widths[-1 - trim] - widths[trim] > SHAPE_AGREE or limited[-1 - trim] - limited[trim] > .30 or
        abs(current.width - widths[frames // 2]) > .25 or abs(current.limited_width - limited[frames // 2]) > .25 or
        (self.active_edge is not None and strong_count < frames // 2)):
      # During acquisition slide the window forward. An active correction
      # that loses support must requalify from scratch.
      if self.active_edge is not None:
        self._release()
      return 0.
    if self.active_edge is None and (strong_count < .75 * frames or not all(self.history[-i].strong for i in range(1, 5))):
      return 0.

    # No learned bias, low-speed boost or carryover of an old target. The
    # entry ramp never delays a reduction imposed by nearer paint.
    authority = .5 if current.edges_only else 1.
    limit = min(RELEASE_STEP, .12 / speed**2) * authority
    if abs(curvature) >= TURN_THRESHOLD and curvature * current.error < 0.:
      limit = min(limit, .5 * abs(curvature))  # preserve a meaningful E2E turn
    target = 2. * .16 * authority * max(0., abs(current.error) - .04) / max(25., 1.5 * speed)**2
    magnitude = min(target, limit, abs(self.correction) + ENGAGE_STEP * .5)
    self.correction = math.copysign(magnitude, current.error)
    self.active_edge = current if magnitude > 0. else None
    return self.correction

  def update(self, model_output: dict[str, np.ndarray], e2e_curvature: float, v_ego: float, *,
             lane_policy_enabled: bool, lateral_active: bool, steering_pressed: bool, blinkers_active: bool,
             lane_change_active: bool, frame_time: float, hybrid_enabled: bool, edge_only_enabled: bool) -> float:
    result = self.normal.update(model_output, e2e_curvature, v_ego, blinkers_active=blinkers_active,
                                lane_policy_enabled=lane_policy_enabled, lateral_active=lateral_active,
                                steering_pressed=steering_pressed, frame_time=frame_time, lane_change_active=lane_change_active)
    fresh = math.isfinite(frame_time) and (self.last_time is None or .5 * DT <= frame_time - self.last_time <= 1.5 * DT)
    self.last_time = frame_time
    if (self.normal.active or not lane_policy_enabled or not lateral_active or steering_pressed or blinkers_active or
        lane_change_active or not (hybrid_enabled or edge_only_enabled) or not fresh or not math.isfinite(v_ego) or
        not MIN_CENTERING_SPEED <= v_ego <= 55. / 1.5 or not math.isfinite(e2e_curvature) or abs(e2e_curvature) * v_ego**2 > 1.5):
      self._release()
      return result
    try:
      current = candidate(model_output, v_ego, hybrid_enabled, edge_only_enabled, active=self.active_edge is not None)
      if current is not None:
        return result + self._track(current, v_ego, result, frame_time)
    except (KeyError, IndexError, TypeError, AttributeError, ValueError, FloatingPointError, OverflowError):
      pass  # missing or malformed edge inputs cannot suppress the Normal result
    self._release()
    return result

  def fill_state(self, state, enabled: bool, lateral_active: bool, steering_pressed: bool) -> None:
    self.normal.fill_state(state, enabled, lateral_active, steering_pressed)
    state.edgeWidth = state.limitedWidth = state.edgeOffset = state.edgeCorrection = 0.
    if self.active_edge is not None and enabled and lateral_active and not steering_pressed:
      state.active = True
      state.leftSource, state.rightSource = self.active_edge.sources
      state.edgeWidth = self.active_edge.width
      state.limitedWidth = self.active_edge.limited_width
      state.edgeOffset = self.active_edge.error
      state.edgeCorrection = self.correction
