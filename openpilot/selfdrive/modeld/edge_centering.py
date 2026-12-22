"""Lower-authority road-edge fallback for the painted-lane policy.

All offsets are relative to the current model path, positive to the right.
No edge observation enters the painted-width learner or bias integrator.
"""
from collections import deque
from dataclasses import dataclass
import math
from statistics import median

import numpy as np

from openpilot.selfdrive.modeld.constants import ModelConstants
from openpilot.selfdrive.modeld.lane_geometry import SHAPE_AGREE
from openpilot.selfdrive.modeld.lane_policy import (
  DT, ENGAGE_STEP, MAX_LANE_CHANGE_PROB, MIN_CENTERING_SPEED, RELEASE_STEP, SPATIAL_MIN_HORIZON, TURN_THRESHOLD, LanePolicy, inner_probs,
)

X = np.asarray(ModelConstants.X_IDXS)
# Include near-field samples and the actual model knots. Extend the check at speed.
SAMPLES = np.unique(np.r_[X[X <= 55.], np.arange(5., 56.)])
MAX_EDGE_STD = .35
SPATIAL_EDGE_STD = .50  # additional evidence required from the extended fit
SPATIAL_FRAMES = 5
SPATIAL_GAP = .25  # s, width only, never hold a correction
SPATIAL_GRID = np.unique(np.r_[SAMPLES, np.arange(0., 56.)])
MAX_PAINT_INSET = .75  # m, larger separations can include a shoulder or a split
HYBRID_FRAMES = round(1. / DT)
EDGE_FRAMES = round(2. / DT)


@dataclass(frozen=True)
class OffsetEvidence:
  # Positive toward the edge on either side. A missing width earns no refresh.
  width: float | None
  ahead: float
  recovery: float
  strong: bool
  precise: bool


@dataclass(frozen=True)
class Corridor:
  sources: tuple[str, str]
  width: float
  limited_width: float
  error: float
  strong: bool
  standard: bool = True
  offset: OffsetEvidence | None = None

  @property
  def edges_only(self) -> bool:
    return self.sources == ('roadEdge', 'roadEdge')


def _plausible(left: np.ndarray, right: np.ndarray, minimum: float, maximum: float, spread: float) -> bool:
  width = right - left
  return bool(np.all(left < 0.) and np.all(right > 0.) and np.min(width) >= minimum and np.max(width) <= maximum and
              max(np.ptp(width), np.ptp(left), np.ptp(right)) <= spread)


def _spatial_width(x: np.ndarray, paint: np.ndarray, road: np.ndarray, anchor: int) -> tuple[bool, float | None]:
  """Return geometric agreement and, for a stable fit, one distance-weighted width observation."""
  if np.any(paint[:-1] > paint[1:]):
    return False, None
  direction = 1 if anchor == 0 else -1
  near = -direction * paint[1 + anchor]
  edge = direction * road[1 - anchor]
  far = np.minimum(edge, direction * paint[2 - anchor])
  if np.any(near > -direction * road[anchor]) or np.max(edge - far) > MAX_PAINT_INSET:
    return False, None
  if not (_plausible(-near, edge, 2.8, 4.2, SHAPE_AGREE) and _plausible(-near, far, 2.6, 4.2, SHAPE_AGREE)):
    return False, None
  # A short fit or a diminishing error may retain a recent estimate. A
  # crossing, split, conflicting direction or excessive offset must erase it.
  if np.min(far - near) <= 0. or np.max(edge - near) > 1.8:
    return False, None
  if x[-1] < SPATIAL_MIN_HORIZON or np.min(far - near) < .16:
    return True, None
  grid = x == np.floor(x)
  if np.median((near + edge)[grid]) < 2.9:
    return True, None
  widths = (near + far)[grid]
  zones = [np.median(zone) for zone in np.array_split(widths, 3)]
  return True, float(np.median(widths)) if max(zones) - min(zones) <= .20 else None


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
  # A borderline anchor cannot establish a new spatial width or start a correction.
  if edges_only:
    if max(es) > .20:
      return None
  elif ls[anchor] > .35 or es[other] > SPATIAL_EDGE_STD:
    return None

  px, py = plan[0, :, 0], plan[0, :, 1]
  std = output['plan_stds'][0, :, 1]
  end = max(25., math.ceil(1.5 * speed))
  if (end > SAMPLES[-1] or not np.isfinite(plan[0, :, :2]).all() or not np.all(np.diff(px) > 0.) or
      abs(px[0]) > .05 or px[-1] < end or not np.isfinite(std).all() or np.any(std < 0.) or std[0] > .5):
    return None
  # Include every breakpoint, including the origin even if the model starts
  # a few millimetres ahead. A paint crossing can occur between plan knots.
  extent = end
  if not edges_only:
    uncertain = np.flatnonzero(std > .5)
    last = px[uncertain[0] - 1] if uncertain.size else px[-1]
    extent = max(end, min(55., last))
  grid = SAMPLES if edges_only else SPATIAL_GRID
  x = np.union1d(grid[grid <= extent], px[(px > 0.) & (px <= extent)])
  if np.max(np.interp(x, px, std)) > .5:
    return None
  path = np.interp(x, px, py)
  all_paint = np.array([np.interp(x, X, line) - path for line in lines[0, :, :, 0]])
  all_road = np.array([np.interp(x, X, edge) - path for edge in edges[0, :, :, 0]])
  count = np.searchsorted(x, end, side="right")
  paint, road = all_paint[:, :count], all_road[:, :count]
  if not np.isfinite(all_paint).all() or not np.isfinite(all_road).all():
    return None
  # Check all four slots. A crossing or out-of-order outer line cannot be
  # ignored just because its probability has not yet reached Normal's floor.
  if (np.any(paint[0] > paint[1]) or np.any(paint[3] < paint[2]) or
      np.any(paint[1] >= 0.) or np.any(paint[2] <= 0.)):
    return None
  left, right = road
  standard = True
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
    if not _plausible(left, right, 2.8, 4.2, SHAPE_AGREE):
      return None
    standard = bool(es[other] <= MAX_EDGE_STD and np.min(right - left) >= 3. and ls[anchor] <= (.30 if active else .35))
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
  error = float(low if low > 0. else high)
  raw_width = float(np.median(width))
  evidence = None
  # Only expedite persistent crowding of the reliable painted side. A wider
  # shoulder, a sign conflict or a turn never earns this shortcut.
  direction = 1 if anchor == 0 else -1
  if not edges_only and direction * error >= .08 and raw_width >= 2.9:
    ahead = (x[:count] >= 8.) & (x[:count] <= 20.) & (x[:count] % 1. == 0.)
    distance = float(-direction * np.mean(paint[1 + anchor, ahead]))
    offset = float(direction * np.mean(constrained[ahead]))
    at_car = float(direction * constrained[0])
    if distance <= 1.35 and offset >= .15 and at_car >= .10:
      precise = bool(ls[anchor] <= .30)
      support = bool(precise and probs[anchor] >= .75)
      agrees, measurement = _spatial_width(x, all_paint, all_road, anchor)
      if agrees:
        evidence = OffsetEvidence(measurement if support else None, offset, at_car - offset, support and distance < 1.30 and at_car >= .15, precise)
  if not standard and evidence is None:
    return None
  return Corridor(sources, raw_width, float(np.median(limited)), error, bool(strong), standard, evidence)


class CenteringPolicy:
  def __init__(self, logger=None):
    self.normal = LanePolicy(logger)
    self.history: deque[Corridor] = deque(maxlen=EDGE_FRAMES)
    self.recent: deque[tuple[float, float, OffsetEvidence]] = deque(maxlen=SPATIAL_FRAMES)
    self.last_time: float | None = None
    self._release()

  def _release(self) -> None:
    self.history.clear()
    self.started_at = 0.
    self.active_edge: Corridor | None = None
    self.correction = 0.
    self.confirmed = False
    self.recent.clear()
    self.spatial_width: float | None = None
    self.width_time = 0.
    self.previous: Corridor | None = None

  def _offset_ready(self, current: Corridor, now: float) -> bool:
    evidence = current.offset
    if (evidence is None or now - self.width_time > SPATIAL_GAP or
        (self.spatial_width is not None and abs(current.limited_width - self.spatial_width) > .20)):
      self.spatial_width = None
      self.recent.clear()
    if evidence is None:
      return False
    if evidence.width is not None:
      self.spatial_width = evidence.width if self.spatial_width is None else .8 * self.spatial_width + .2 * evidence.width
      self.width_time = now
    if self.spatial_width is None:
      return False
    self.recent.append((now, current.limited_width, evidence))
    # Count marginal observations in their actual slot. A single borderline
    # paint estimate may only continue a well-supported, matching live fit.
    if len(self.recent) < SPATIAL_FRAMES or now - self.recent[0][0] < (SPATIAL_FRAMES - 1) * DT - .005:
      return False
    if not evidence.precise and (self.active_edge is None or abs(current.limited_width - self.spatial_width) > .10 or
                                 abs(current.error - self.active_edge.error) > .08 or sum(sample.strong for _, _, sample in self.recent) < 4):
      return False
    widths = [width for _, width, _ in self.recent]
    offsets = [sample.ahead for _, _, sample in self.recent]
    retaining = self.active_edge is not None
    return (sum(sample.strong for _, _, sample in self.recent) >= (3 if retaining else 4) and
            sum(sample.width is not None for _, _, sample in self.recent) >= (1 if retaining else 2) and
            median(offsets) >= (.18 if retaining else .20) and median(sample.recovery for _, _, sample in self.recent) <= .10 and
            max(widths) - min(widths) <= .20 and max(offsets) - min(offsets) <= .15 and
            abs(current.limited_width - self.spatial_width) <= .15)

  def _confirmed(self, current: Corridor, now: float) -> bool:
    if not current.standard:
      self.history.clear()
      return False
    frames = EDGE_FRAMES if current.edges_only else HYBRID_FRAMES
    if not self.history:
      self.started_at = now
    self.history.append(current)
    if len(self.history) > frames:
      self.history.popleft()
    # Require elapsed camera time too, with a small timestamp tolerance.
    if len(self.history) < frames or now - self.started_at < (frames - 1) * DT - .005:
      return False
    # Occasional edge jitter should not erase an otherwise stable run.
    # The present frame always passes the absolute bounds above and must
    # also match the middle of the recent width distribution.
    widths = sorted(c.width for c in self.history)
    limited = sorted(c.limited_width for c in self.history)
    strong_count = sum(c.strong for c in self.history)
    trim = 0 if current.edges_only else frames // 10
    if (widths[-1 - trim] - widths[trim] > SHAPE_AGREE or limited[-1 - trim] - limited[trim] > .30 or
        abs(current.width - widths[frames // 2]) > .25 or abs(current.limited_width - limited[frames // 2]) > .25 or
        (self.confirmed and strong_count < frames // 2)):
      # During acquisition slide the window forward. An active correction
      # that loses support must requalify from scratch.
      if self.confirmed:
        self.history.clear()
      return False
    if not self.confirmed and (strong_count < .75 * frames or not all(self.history[-i].strong for i in range(1, 5))):
      return False

    return True

  def _track(self, current: Corridor, speed: float, curvature: float, now: float) -> float:
    prev = self.previous
    if prev is not None and (prev.sources != current.sources or prev.error * current.error <= 0. or
                             abs(prev.error - current.error) > .15 or abs(prev.limited_width - current.limited_width) > .25):
      self._release()
    self.previous = current
    self.confirmed = self._confirmed(current, now)
    provisional = self._offset_ready(current, now) if not current.edges_only else False
    if not self.confirmed and not provisional:
      self.active_edge = None
      self.correction = 0.
      return 0.

    # No learned bias, low-speed boost or carryover of an old target. The
    # entry ramp never delays a reduction imposed by nearer paint.
    authority = .5 if current.edges_only or not self.confirmed else 1.
    error = abs(current.error)
    if not self.confirmed and self.spatial_width is not None:
      # A remembered width may only restrict this frame's displacement.
      error = max(0., error - .5 * max(0., current.limited_width - self.spatial_width))
    limit = min(RELEASE_STEP, .12 / speed**2) * authority
    if abs(curvature) >= TURN_THRESHOLD and curvature * current.error < 0.:
      limit = min(limit, .5 * abs(curvature))  # preserve a meaningful E2E turn
    target = 2. * .16 * authority * max(0., error - .04) / max(25., 1.5 * speed)**2
    step = ENGAGE_STEP * (.25 if not self.confirmed else .5)
    if not self.confirmed and current.offset is not None and not current.offset.precise:
      limit = min(limit, .5 * abs(self.correction))
    magnitude = min(target, limit, abs(self.correction) + step)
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
