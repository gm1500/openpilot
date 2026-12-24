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
  CONSENSUS_NARROW_LOW, DT, ENGAGE_STEP, MAX_LANE_CHANGE_PROB, MIN_CENTERING_SPEED, MIN_LANE_WIDTH, MOTION_MAX_STEP, RELEASE_STEP,
  PAINT_GAP_TIME, SINGLE_LINE_RETAIN_PROB, SINGLE_LINE_STD, SPATIAL_MAX_WIDTH, SPATIAL_MIN_HORIZON, TURN_THRESHOLD,
  WIDTH_LEARN_CHANGE, WIDTH_LEARN_STD, WIDTH_LEARN_TIME, LanePolicy, inner_probs,
)

X = np.asarray(ModelConstants.X_IDXS)
# Include near-field samples and the actual model knots. Extend the check at speed.
SAMPLES = np.unique(np.r_[X[X <= 55.], np.arange(5., 56.)])
MAX_EDGE_STD = .35
SPATIAL_EDGE_STD = .50  # additional evidence required from the extended fit
SPATIAL_FRAMES = 5
SPATIAL_GAP = .25  # s, width only, never hold a correction
SPATIAL_GRID = np.unique(np.r_[SAMPLES, np.arange(0., 56.)])
BRIDGE_TIME = .50     # s since the last real spatial width measurement
BRIDGE_DISTANCE = 12.  # m, whichever expires first
WEIGHTED_TIME = 8.  # s since the last Normal pair
WEIGHTED_DISTANCE = 150.  # m
WEIGHTED_PAUSE = 1.  # s without steering, including requalification
WEIGHTED_VOTES = 3
MAX_PAINT_INSET = .75  # m, larger separations can include a shoulder or a split
HYBRID_FRAMES = round(1. / DT)
EDGE_FRAMES = round(2. / DT)
WIDTH_DIP_TIME = .20  # s, only for provisional Hybrid with a fresh spatial fit
WIDTH_DIP_FRAMES = round(WIDTH_DIP_TIME / DT)
RECOVERY_FRAMES = round(.20 / DT)
HYBRID_WINDOW = HYBRID_FRAMES + 2 * WIDTH_DIP_FRAMES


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
  stable_hybrid: bool = False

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


@dataclass(frozen=True)
class BoundaryFit:
  anchor: int
  edges_only: bool
  probs: tuple[float, float]
  ls: np.ndarray
  es: np.ndarray
  x: np.ndarray
  count: int  # primary horizon within the extended fit
  paint: np.ndarray
  road: np.ndarray


@dataclass(frozen=True)
class WidthBridge:
  anchor: int
  width: float
  measured_at: float
  travel: float
  limit: float
  offset: float
  # The first missed frame must show loss of support from the opposite edge.
  frames: int = 0


def _fit(output: dict[str, np.ndarray], speed: float, hybrid: bool, edge_only: bool, *,
         allow_bridge: bool, allow_pair: bool = False) -> BoundaryFit | None:
  """Align live boundaries and E2E once, including the model knots between grid points."""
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
  elif not hybrid or probs[anchor] < .70 or (probs[other] >= .70 and not allow_pair):
    return None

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
  elif ls[anchor] > .35 or (es[other] > SPATIAL_EDGE_STD and not allow_bridge):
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
  paint = all_paint[:, :count]
  if not np.isfinite(all_paint).all() or not np.isfinite(all_road).all():
    return None
  # Check all four slots. A crossing or out-of-order outer line cannot be
  # ignored just because its probability has not yet reached Normal's floor.
  if (np.any(paint[0] > paint[1]) or np.any(paint[3] < paint[2]) or
      np.any(paint[1] >= 0.) or np.any(paint[2] <= 0.)):
    return None
  return BoundaryFit(anchor, edges_only, probs, ls, es, x, int(count), all_paint, all_road)


def _corridor(fit: BoundaryFit, active: bool) -> Corridor | None:
  anchor, edges_only, probs, ls, es = fit.anchor, fit.edges_only, fit.probs, fit.ls, fit.es
  other = 1 - anchor
  if not edges_only and (probs[other] >= .70 or es[other] > SPATIAL_EDGE_STD):
    return None  # a paint pair or uncertain edge cannot qualify direct edge steering
  x, count, all_paint, all_road = fit.x, fit.count, fit.paint, fit.road
  paint, road = all_paint[:, :count], all_road[:, :count]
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
  # Only a fresh, precise one-line fit can contribute to width-dip recovery.
  # Check every knot, including the nearer marking even if its confidence is low.
  stable = (evidence is not None and evidence.strong and evidence.width is not None and
            probs[anchor] >= SINGLE_LINE_RETAIN_PROB and ls[anchor] <= WIDTH_LEARN_STD and es[other] <= MAX_EDGE_STD and
            np.min(width) >= 2.90 and np.min(limited) >= 2.80)
  return Corridor(sources, raw_width, float(np.median(limited)), error, bool(strong), standard, evidence, bool(stable))


def candidate(output: dict[str, np.ndarray], speed: float, hybrid: bool, edge_only: bool, *, active: bool = False) -> Corridor | None:
  """Qualify a live corridor without granting any credit for a remembered width."""
  fit = _fit(output, speed, hybrid, edge_only, allow_bridge=False)
  return _corridor(fit, active) if fit is not None else None


def _bridge_error(fit: BoundaryFit, seed: WidthBridge) -> float | None:
  """Estimate the midpoint from one live line. The opposite predictions can only limit or veto it."""
  a = seed.anchor
  if fit.edges_only or fit.anchor != a or fit.probs[a] < .80 or fit.ls[a] > .25:
    return None
  direction = 1 if a == 0 else -1
  near = -direction * fit.paint[1 + a]
  edge = direction * fit.road[1 - a]
  far = direction * fit.paint[2 - a]
  # Require an interior marking even if its probability is too low to steer.
  # Never use the outer road edge to grant extra room beyond that marking.
  if (np.any(fit.paint[:-1] > fit.paint[1:]) or np.any(near > -direction * fit.road[a]) or
      np.any(far >= edge) or not _plausible(-near, far, 2.6, 4.2, SHAPE_AGREE)):
    return None
  raw = near + edge
  if (np.min(raw) < 2.8 or np.max(raw) > 4.2 or np.max(edge - near) > 1.8 or
      np.ptp(edge) > SHAPE_AGREE or np.ptp(raw[:fit.count]) > SHAPE_AGREE):
    return None
  if (seed.frames == 0 and fit.es[1 - a] <= SPATIAL_EDGE_STD and
      np.max(edge - far) <= MAX_PAINT_INSET and np.ptp(raw) <= SHAPE_AGREE):
    return None  # confidence, separation or shape of the outer edge must explain the loss
  width = near + far
  if np.max(np.abs(width - seed.width)) > .25 or abs(np.median(width[:fit.count]) - seed.width) > .15:
    return None
  ahead = (fit.x >= 8.) & (fit.x <= 20.) & (fit.x % 1. == 0.)
  limited = .5 * (far - near)
  if (np.min(limited[:fit.count]) < .08 or limited[0] < .10 or np.mean(limited[ahead]) < .15 or
      np.mean(near[ahead]) > 1.35):
    return None
  # Compare like horizons for continuity. The extended fit may reduce the
  # correction further, even when the near geometry has barely changed.
  if abs(float(np.min(limited[:fit.count])) - seed.offset) > .15:
    return None
  error = float(min(np.min(limited), seed.width * .5 - np.max(near)))
  return direction * error if error > .04 else None


def _bounded_correction(error: float, speed: float, curvature: float, authority: float) -> float:
  limit = min(RELEASE_STEP, .12 / speed**2) * authority
  if abs(curvature) >= TURN_THRESHOLD and curvature * error < 0.:
    limit = min(limit, .5 * abs(curvature))
  target = 2. * .16 * authority * max(0., abs(error) - .04) / max(25., 1.5 * speed)**2
  return min(target, limit)


class WeightedPaintWidth:
  """Hybrid can retain a measured painted width without promoting it to Normal's long-term learner."""

  def __init__(self):
    self.clear()

  def clear(self) -> None:
    self.width: float | None = None
    self.low, self.high = math.inf, -math.inf
    self.credit = self.age = self.travel = 0.
    self.previous: tuple[float, float] | None = None
    self.anchor: int | None = None
    self.sources: tuple[str, str] | None = None
    self.paused = self.magnitude = 0.
    self.votes = 0

  @property
  def ready(self) -> bool:
    return self.width is not None and self.credit >= WIDTH_LEARN_TIME and (self.anchor is not None or self.age == 0.)

  @staticmethod
  def _widths(fit: BoundaryFit) -> np.ndarray | None:
    left, right = fit.paint[1:3]
    widths = right - left
    # Edges may veto the pair. They never supply a width or widen a target.
    if (fit.edges_only or fit.x[-1] < SPATIAL_MIN_HORIZON or np.any(fit.paint[:-1] > fit.paint[1:]) or
        np.any(fit.road[0] > left) or np.any(fit.road[1] < right) or np.any(left >= 0.) or np.any(right <= 0.) or
        np.min(widths) < CONSENSUS_NARROW_LOW or np.max(widths) > SPATIAL_MAX_WIDTH or np.ptp(widths) > SHAPE_AGREE):
      return None
    return widths

  def observe(self, fit: BoundaryFit, dt: float) -> None:
    # Only an active Normal pair earns credit. Score the weaker line and
    # worse uncertainty separately, with at most one observation per tick.
    widths = self._widths(fit)
    left, right = fit.paint[1:3]
    confidence = min(1., (min(fit.probs) - .70) / .25)
    precision = min(1., (WIDTH_LEARN_STD - float(max(fit.ls))) / .10)
    if (widths is None or min(fit.probs) < .70 or max(fit.ls) > WIDTH_LEARN_STD or np.min(widths) < MIN_LANE_WIDTH or
        max(np.ptp(left), np.ptp(right)) > SHAPE_AGREE or np.ptp(widths) > .20):
      self.clear()
      return

    # Equal distance sampling avoids overweighting the near-field model knots.
    # Bound the entire run so a gradual taper cannot move the reference indefinitely.
    sample = float(np.median(widths[fit.x == np.floor(fit.x)]))
    distances = (-float(left[0]), float(right[0]))
    if (self.anchor is not None or max(self.high, sample) - min(self.low, sample) > WIDTH_LEARN_CHANGE or
        (self.previous is not None and any(abs(d - p) > MOTION_MAX_STEP for d, p in zip(distances, self.previous, strict=True)))):
      self.clear()
    self.previous = distances
    # A brief, geometrically consistent dip can pause acquisition. It cannot
    # start a handoff, refresh an existing measurement, or earn any time.
    if min(fit.probs) < .80 or confidence * precision < .25:
      self.age += dt
      if self.age > PAINT_GAP_TIME:
        self.clear()
      return
    self.age = 0.
    self.low, self.high = min(self.low, sample), max(self.high, sample)
    weight = min(dt, DT) * confidence * precision
    self.width = sample if self.width is None else self.width + weight / (1. + weight) * (sample - self.width)
    self.credit = min(WIDTH_LEARN_TIME, self.credit + weight)

  def correction(self, fit: BoundaryFit, dt: float, speed: float, curvature: float) -> float:
    # Freeze the last actual measurement. Neither following one line nor
    # using the current midpoint renews the width or its age.
    self.sources = None
    widths = self._widths(fit)
    if (not self.ready or self.previous is None or self.width is None or widths is None or
        self.age + dt > WEIGHTED_TIME or self.travel + speed * dt > WEIGHTED_DISTANCE or
        np.max(np.abs(widths - self.width)) > SHAPE_AGREE):
      self.clear()
      return 0.
    self.age += dt
    self.travel += speed * dt

    distances = (-float(fit.paint[1, 0]), float(fit.paint[2, 0]))
    if self.anchor is None:
      # The last measured pair and the first dropout must agree on which
      # side is crowded. Never pick a side by breaking a tie.
      side = int(distances[1] < distances[0])
      if min(d[1 - side] - d[side] for d in (distances, self.previous)) <= .08:
        self.clear()
        return 0.
      self.anchor = side
    a = self.anchor
    direction = 1 if a == 0 else -1
    near = -direction * fit.paint[1 + a]
    far = direction * fit.paint[2 - a]
    paired = fit.probs[1 - a] >= .70
    if (fit.probs[a] < (.80 if paired else SINGLE_LINE_RETAIN_PROB) or fit.ls[a] > WIDTH_LEARN_STD or
        abs(distances[a] - self.previous[a]) > MOTION_MAX_STEP or np.ptp(near[:fit.count]) > SHAPE_AGREE or
        np.ptp(near) > .50 or (paired and (fit.ls[1 - a] > SINGLE_LINE_STD or np.ptp(far) > SHAPE_AGREE or
                                         abs(distances[1 - a] - self.previous[1 - a]) > MOTION_MAX_STEP))):
      self.clear()
      return 0.
    self.previous = distances

    # Limit the target to the nearer midpoint over the steering horizon.
    # Any conflicting direction farther ahead silences steering immediately.
    margin = .5 * (far - near)
    error = float(min(np.min(margin[:fit.count]), .5 * self.width - np.max(near[:fit.count])))
    # Count every frame until steering resumes, including partial votes.
    self.paused += dt
    if (np.min(widths) < MIN_LANE_WIDTH or np.max(np.abs(widths - self.width)) > WIDTH_LEARN_CHANGE or
        np.min(margin) <= 0. or np.max(near) >= .5 * self.width or error <= .04 or np.max(margin) > .90):
      self.votes = 0
      self.magnitude = 0.
    else:
      self.votes = min(WEIGHTED_VOTES, self.votes + 1)
    if self.paused > WEIGHTED_PAUSE:
      self.clear()
      return 0.
    if self.votes < WEIGHTED_VOTES:
      return 0.

    self.paused = 0.
    self.sources = ('painted', 'painted') if paired else (('painted', 'learnedWidth') if a == 0 else ('learnedWidth', 'painted'))
    self.magnitude = min(self.magnitude + .25 * ENGAGE_STEP, _bounded_correction(direction * error, speed, curvature, .5))
    return direction * self.magnitude


class CenteringPolicy:
  def __init__(self, logger=None):
    self.normal = LanePolicy(logger)
    self.weighted = WeightedPaintWidth()
    self.history: deque[Corridor] = deque(maxlen=EDGE_FRAMES)
    self.hybrid_window: deque[tuple[float, Corridor]] = deque(maxlen=HYBRID_WINDOW)
    self.recent: deque[tuple[float, float, OffsetEvidence]] = deque(maxlen=SPATIAL_FRAMES)
    self.last_time: float | None = None
    self._release()

  def _release(self) -> None:
    self.history.clear()
    self.hybrid_window.clear()
    self.continuous = False
    self.base_magnitude = 0.
    self.recovery_start = 0.
    self.recovery_frames = 0
    self.started_at = 0.
    self.active_edge: Corridor | None = None
    self.correction = 0.
    self.confirmed = False
    self.recent.clear()
    self.spatial_width: float | None = None
    self.width_time = self.width_travel = 0.
    self.bridge: WidthBridge | None = None
    self.previous: Corridor | None = None

  @property
  def bridge_active(self) -> bool:
    return self.bridge is not None

  def _bridge_seed(self, now: float, travel: float) -> WidthBridge | None:
    # Only an active, spatially supported Hybrid correction can start a bridge.
    # Retain its measurement time even while live candidates are requalifying.
    seed = self.bridge
    if seed is None:
      current = self.active_edge
      if (current is None or current.edges_only or self.spatial_width is None or len(self.recent) < SPATIAL_FRAMES or
          sum(sample.strong for _, _, sample in self.recent) < 4 or sum(sample.width is not None for _, _, sample in self.recent) < 2):
        return None
      anchor = current.sources.index('painted')
      seed = WidthBridge(anchor, self.spatial_width, self.width_time, self.width_travel, self.base_magnitude, abs(current.error))
    # Allow 1 ms of camera timestamp jitter at the cutoff. A fast stream
    # cannot earn more fallback frames than the nominal model rate.
    if (now - seed.measured_at > BRIDGE_TIME + .001 or seed.frames >= round(BRIDGE_TIME / DT) or
        seed.travel + travel > BRIDGE_DISTANCE):
      return None
    return seed

  def _bridge_correction(self, fit: BoundaryFit, seed: WidthBridge, travel: float, speed: float, curvature: float) -> float:
    error = _bridge_error(fit, seed)
    if error is None:
      return 0.
    # Recompute from fresh paint at provisional authority. Never increase the
    # previous contribution, reverse a turn, or learn from the inferred side.
    magnitude = min(seed.limit, _bounded_correction(error, speed, curvature, .5))
    self.bridge = WidthBridge(seed.anchor, seed.width, seed.measured_at, seed.travel + travel, magnitude, seed.offset, seed.frames + 1)
    return math.copysign(magnitude, error)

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
      self.width_time, self.width_travel = now, 0.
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
        (self.continuous and strong_count < frames // 2)):
      # During acquisition slide the window forward. An active correction
      # that loses support must requalify from scratch.
      if self.continuous:
        self.history.clear()
      return False
    if not self.continuous and (strong_count < .75 * frames or not all(self.history[-i].strong for i in range(1, 5))):
      return False

    return True

  def _can_recover(self, current: Corridor, now: float, provisional: bool) -> bool:
    """Count good observations across brief width dips only during live provisional support."""
    window = self.hybrid_window
    if not provisional or not current.stable_hybrid or (current.standard and not self.history):
      window.clear()
      return False
    while window and now - window[0][0] > (HYBRID_WINDOW - 1) * DT + .005:
      window.popleft()
    if not current.standard or (window and not window[-1][1].standard):
      # Limit the gap in both camera time and frames. Neither a slow nor
      # a fast stream should extend it. Allow one interval for the return.
      last = next(((i, t) for i, (t, c) in enumerate(reversed(window)) if c.standard), None)
      extra = int(current.standard)
      if last is None or last[0] + 1 > WIDTH_DIP_FRAMES + extra or now - last[1] > WIDTH_DIP_TIME + extra * DT + .005:
        window.clear()
        if not current.standard:
          return False
    window.append((now, current))
    # Only supplement the normal confirmation process while rebuilding its history.
    if not current.standard or len(self.history) >= HYBRID_FRAMES or len(window) < HYBRID_FRAMES:
      return False
    valid = [(t, c.width) for t, c in window if c.standard]
    if len(valid) < HYBRID_FRAMES or now - valid[-HYBRID_FRAMES][0] < (HYBRID_FRAMES - 1) * DT - .005:
      return False
    widths = [width for _, width in valid]
    limited = [c.limited_width for _, c in window]
    return (max(widths) - min(widths) <= SHAPE_AGREE and max(limited) - min(limited) <= .30 and
            abs(current.width - median(widths)) <= .25 and abs(current.limited_width - median(limited)) <= .25)

  def _track(self, current: Corridor, speed: float, curvature: float, now: float) -> float:
    prev = self.previous
    if prev is not None and (prev.sources != current.sources or prev.error * current.error <= 0. or
                             abs(prev.error - current.error) > .15 or abs(prev.limited_width - current.limited_width) > .25):
      self._release()
    self.previous = current
    self.continuous = self._confirmed(current, now)
    provisional = self._offset_ready(current, now) if not current.edges_only else False
    if self._can_recover(current, now, provisional):
      if not self.recovery_frames:
        self.recovery_start = now
      if now - self.recovery_start >= self.recovery_frames * DT - .005:
        self.recovery_frames = min(self.recovery_frames + 1, RECOVERY_FRAMES)
    else:
      self.recovery_frames = 0
    self.confirmed = self.continuous or self.recovery_frames == RECOVERY_FRAMES
    if not self.continuous and not provisional:
      self.base_magnitude = 0.
      self.active_edge = None
      self.correction = 0.
      return 0.

    # Keep the original ramp independent. No recovery contribution can seed
    # a bridge, start steering, or survive a narrowing or loss of evidence.
    authority = .5 if current.edges_only or not self.continuous else 1.
    error = abs(current.error)
    if not self.continuous and self.spatial_width is not None:
      error = max(0., error - .5 * max(0., current.limited_width - self.spatial_width))
    target = math.copysign(error, current.error)
    limit = _bounded_correction(target, speed, curvature, authority)
    step = ENGAGE_STEP * (.25 if not self.continuous else .5)
    if not self.continuous and current.offset is not None and not current.offset.precise:
      limit = min(limit, .5 * self.base_magnitude)
    self.base_magnitude = min(limit, self.base_magnitude + step)
    magnitude = self.base_magnitude
    # The first returning frame verifies support without adding a pulse.
    if self.recovery_frames > 1 and magnitude > 0.:
      authority = .5 + .5 * (self.recovery_frames - 1) / (RECOVERY_FRAMES - 1)
      recovered = _bounded_correction(target, speed, curvature, authority)
      # Against a bend, taper the increment to zero where the original
      # request cancels the model. Recovery alone cannot reverse that request.
      if target * curvature < 0.:
        recovered = min(recovered, magnitude + abs(abs(curvature) - magnitude))
      magnitude = min(recovered, abs(self.correction) + step)
    self.correction = math.copysign(magnitude, current.error)
    self.active_edge = current if magnitude > 0. else None
    return self.correction

  def update(self, model_output: dict[str, np.ndarray], e2e_curvature: float, v_ego: float, *,
             lane_policy_enabled: bool, lateral_active: bool, steering_pressed: bool, blinkers_active: bool,
             lane_change_active: bool, frame_time: float, hybrid_enabled: bool, edge_only_enabled: bool) -> float:
    result = self.normal.update(model_output, e2e_curvature, v_ego, blinkers_active=blinkers_active,
                                lane_policy_enabled=lane_policy_enabled, lateral_active=lateral_active,
                                steering_pressed=steering_pressed, frame_time=frame_time, lane_change_active=lane_change_active)
    dt = frame_time - self.last_time if self.last_time is not None else DT
    fresh = math.isfinite(frame_time) and .5 * DT <= dt <= 1.5 * DT
    self.last_time = frame_time
    if (not lane_policy_enabled or not lateral_active or steering_pressed or blinkers_active or
        lane_change_active or not (hybrid_enabled or edge_only_enabled) or not fresh or not math.isfinite(v_ego) or
        not MIN_CENTERING_SPEED <= v_ego <= 55. / 1.5 or not math.isfinite(e2e_curvature) or abs(e2e_curvature) * v_ego**2 > 1.5):
      self._release()
      self.weighted.clear()
      return result
    if not hybrid_enabled:
      self.weighted.clear()
    try:
      if self.normal.active:
        self._release()
        if hybrid_enabled and self.normal.left_source == self.normal.right_source == 'painted':
          fit = _fit(model_output, v_ego, True, False, allow_bridge=True, allow_pair=True)
          if fit is not None:
            self.weighted.observe(fit, dt)
            return result
        self.weighted.clear()
        return result

      travel = v_ego * dt
      seed = self._bridge_seed(frame_time, travel) if hybrid_enabled else None
      self.bridge = None
      self.width_travel += travel
      fit = _fit(model_output, v_ego, hybrid_enabled, edge_only_enabled, allow_bridge=seed is not None or self.weighted.ready,
                 allow_pair=self.weighted.ready)
      if fit is not None:
        # Keep qualifying live inputs in parallel. A bridge never earns history.
        current = _corridor(fit, self.active_edge is not None)
        if current is None:
          self._release()
        else:
          correction = self._track(current, v_ego, result, frame_time)
          if self.active_edge is not None:
            self.weighted.clear()
            return result + correction
        if seed is not None:
          self.weighted.clear()
          return result + self._bridge_correction(fit, seed, travel, v_ego, result)
        if self.weighted.ready:
          return result + self.weighted.correction(fit, dt, v_ego, result)
        self.weighted.clear()
        return result
    except (KeyError, IndexError, TypeError, AttributeError, ValueError, FloatingPointError, OverflowError):
      pass  # missing or malformed edge inputs cannot suppress the Normal result
    self._release()
    self.weighted.clear()
    return result

  def fill_state(self, state, enabled: bool, lateral_active: bool, steering_pressed: bool) -> None:
    self.normal.fill_state(state, enabled, lateral_active, steering_pressed)
    state.edgeWidth = state.limitedWidth = state.edgeOffset = state.edgeCorrection = 0.
    if not enabled or not lateral_active or steering_pressed:
      return
    if self.weighted.sources is not None:
      state.active = True
      state.leftSource, state.rightSource = self.weighted.sources
    elif self.bridge is not None:
      state.active = True
      state.leftSource, state.rightSource = ('painted', 'learnedWidth') if self.bridge.anchor == 0 else ('learnedWidth', 'painted')
    elif self.active_edge is not None:
      state.active = True
      state.leftSource, state.rightSource = self.active_edge.sources
      state.edgeWidth = self.active_edge.width
      state.limitedWidth = self.active_edge.limited_width
      state.edgeOffset = self.active_edge.error
      state.edgeCorrection = self.correction
