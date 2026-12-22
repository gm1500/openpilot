"""Fit an E2E-shaped lane target over the shared, reliable path horizon.

The virtual target is used for a bounded curvature correction. The raw model
path stays intact for logging and fallback. Positive offset means lane right.
"""
import math
import time

import numpy as np

from openpilot.selfdrive.modeld.constants import ModelConstants, Plan
from openpilot.selfdrive.modeld.lane_geometry import geometry_consensus

DT = 1.0 / ModelConstants.MODEL_RUN_FREQ
ARM_LINE_PROB = 0.60                        # both precise, consistent inner lines
RETAIN_LINE_PROB = 0.70                     # existing retention floor without corroborating geometry
STRONG_LINE_PROB = 0.92                     # narrow-lane tolerance and feedback still need strong paint
MIN_LANE_WIDTH = 2.6                         # m
MAX_LANE_WIDTH = 5.2                         # m
MIN_WIDTH_MARGIN = 0.10                     # m admission margin; upper bound also retained while active
MAX_WIDTH_CHANGE = 0.75                     # m across the fitted horizon
NARROW_RETAIN_MEDIAN, NARROW_RETAIN_LOW = 2.50, 2.45  # m, tolerance for live model width estimates only
NARROW_RETAIN_SPREAD = 0.20                  # m, require near-parallel painted boundaries
NARROW_RETAIN_STD = 0.10                     # m, maximum near-field uncertainty of either painted line
CONSENSUS_NARROW_LOW = 2.45                  # m; completed width history and three agreeing live shapes only
LEARNED_NARROW_SPREAD = 0.35                 # m, only when the live width agrees with a completed width history
ARM_WIDTH_TIME = 0.25                       # s of normal admission before bridging a brief width-margin dip
ARM_WIDTH_PROB = 0.95                       # both live lines when counting frames inside the admission margin
ARM_WIDTH_SPREAD = 0.10                     # m, maximum variation from the vehicle through the full fit
ARM_MAX_OFFSET = 0.35                       # m, keep the vehicle near the middle during margin qualification
ARM_MAX_LAT_RATE = 0.15                     # m/s, avoid acquiring a narrow pair while still crossing the lane
ARM_TIME = 0.75                             # s of qualified two-line confidence
WIDTH_LEARN_TIME = 3.0                      # s of precise, consistent two-line measurements
WIDTH_LEARN_GAP = 0.75                      # s pause allowed; missing frames earn no confidence
WIDTH_LEARN_STD = 0.20                      # m; average only stable, high-probability paired paint
WIDTH_LEARN_SPREAD = 0.35                   # m across the fitted horizon
WIDTH_LEARN_CHANGE = 0.25                   # m; new geometry must relearn the width
SPATIAL_MIN_HORIZON = 28.0                  # m; include the near field and at least 20 m beyond the fit start
SPATIAL_MAX_WIDTH = 4.2                     # m; a wide road cannot establish a provisional lane
WIDTH_MEMORY_TIME = 60.0                    # s without a strong two-line refresh
WIDTH_MEMORY_DISTANCE = 1500.0              # m without a strong two-line refresh
SINGLE_LINE_PROB = 0.92
SINGLE_LINE_RETAIN_PROB = 0.85
SINGLE_LINE_STD = 0.12
PAINT_GAP_TIME = 0.30                       # s; only with plausible current geometry
PAINT_GAP_PROB = 0.50
WIDTH_FIT_START, WIDTH_FIT_END = 8.0, 55.0    # m
ANCHOR_BLEND_START, ANCHOR_BLEND_END = 10.0, 45.0  # m, spatial transition to lane geometry
ANCHOR_FIT_START, ANCHOR_FIT_END = 8.0, 55.0  # m, shared lane/E2E fit, no extrapolation
ANCHOR_FALLBACK_END = 30.0                   # m, short-plan fit without extrapolation
MIN_LOOKAHEAD, MAX_LOOKAHEAD = 32.0, 45.0     # m
PATH_WEIGHT_SPREAD = 0.25                   # fraction of lookahead, spatial weighting
HEADING_GAIN = 0.55
NEAR_FIT_END = 20.0                         # m, lane-relative offset and tangent
MOTION_BIAS_TIME = 2.0                       # s, reconcile heading with offset changes
MOTION_MAX_BIAS = 0.10                      # m/s
MOTION_MAX_GAP = 0.15                       # s, reject stale frame history
MOTION_MAX_STEP = 0.10                      # m/frame, reject lane estimate jumps
APPROACH_TIME = 0.20                        # s
APPROACH_MAX_FRACTION = 0.25
BIAS_ARM_TIME = 2.0                         # s of steady, same-side error
BIAS_MAX_PAUSE = 2.0                        # s, discard qualification after long motion
BIAS_DEADBAND = 0.015                       # m
BIAS_MAX_OFFSET = 0.35                      # m, leave large transients to base anchoring
BIAS_MAX_RATE = 0.05                        # m/s, integrate only during steady motion
BIAS_KI = 0.00008                           # 1/(m^2 s)
BIAS_MAX = 0.00015                          # 1/m, inside the shared correction limit
BIAS_BUILD_RATE = 0.00001                   # 1/(m s)
BIAS_RELEASE_PREVIEW = 0.35                 # s
BIAS_RELEASE_GAIN = 0.003                   # 1/(m^2 s)
BIAS_RELEASE_RATE = 0.00008                 # 1/(m s)
CURVE_THRESHOLD = 0.00060                   # 1/m, guard lane-target reversals in curves
CURVE_REVERSAL_SPEEDS = (0.0, 100.0 / 3.6)  # m/s; low speed through highway speed
CURVE_REVERSAL_TIMES = (0.30, 0.05)         # s; POC, rounded to model frames
TURN_THRESHOLD = 0.00015                    # 1/m, detect meaningful E2E direction changes
TURN_RELEASE_TIME = 0.35                    # s
MAX_CORRECTION = 0.00045                    # 1/m
MIN_CENTERING_SPEED = 2.8                   # m/s, leave crawl and standstill to E2E
LOW_SPEED_END = 16.0                        # m/s
SHORT_FIT_START, SHORT_MIN_HORIZON = 3.0, 8.0  # m
SHORT_MAX_LOOKAHEAD = 30.0                  # m
LOW_SPEED_MAX_CORRECTION = 0.0020           # 1/m
LOW_SPEED_MAX_LAT_ACCEL = 0.25              # m/s² of additional lateral acceleration
ENGAGE_STEP, RELEASE_STEP = 0.00008, 0.00020 # 1/m per model frame
CORRECTION_DEADBAND = 0.000012               # 1/m
MAX_LANE_CHANGE_PROB = 0.10
LOG_INTERVAL = 1.0                         # s


def is_enabled(value: bytes | bool | None) -> bool:
  if value is None:
    return True
  return value == b"1" if isinstance(value, (bytes, bytearray)) else bool(value)


def sign(value: float) -> int:
  return 1 if value > 0.0 else -1 if value < 0.0 else 0


def curve_reversal_frames(v_ego: float) -> int:
  return round(float(np.interp(v_ego, CURVE_REVERSAL_SPEEDS, CURVE_REVERSAL_TIMES)) / DT)


def inner_probs(model_output: dict[str, np.ndarray]) -> tuple[float, float]:
  probs = np.asarray(model_output['lane_lines_prob'])
  if probs.shape != (1, 8):
    raise ValueError(f"expected lane_lines_prob shape (1, 8), got {probs.shape}")
  return float(probs[0, 3]), float(probs[0, 5])


def lane_width(left: np.ndarray, right: np.ndarray, fit: np.ndarray, *, retaining: bool = False,
               stable_narrow: bool = False, narrow_spread: float = NARROW_RETAIN_SPREAD) -> tuple[float, bool]:
  low, median, high = np.percentile((right - left)[fit], (10.0, 50.0, 90.0))
  # Keep a margin when acquiring paint. With strong live paint, a small narrowing
  # need not reset active centering. No previous width or geometry is reused.
  minimum = MIN_LANE_WIDTH if retaining else MIN_LANE_WIDTH + MIN_WIDTH_MARGIN
  valid = (MIN_LANE_WIDTH <= median <= MAX_LANE_WIDTH and low >= minimum and
           high <= MAX_LANE_WIDTH - MIN_WIDTH_MARGIN and high - low <= MAX_WIDTH_CHANGE)
  if stable_narrow:
    valid |= (NARROW_RETAIN_MEDIAN <= median <= MAX_LANE_WIDTH and low >= NARROW_RETAIN_LOW and
              high <= MAX_LANE_WIDTH - MIN_WIDTH_MARGIN and high - low <= narrow_spread)
  return float(median), bool(valid)


def spatial_paint_width(x: np.ndarray, left: np.ndarray, right: np.ndarray, position: np.ndarray,
                        path_std: np.ndarray | None, *, reference: float | None = None, edges: np.ndarray | None = None) -> float | None:
  """Measure a single painted pair over the continuous, reliable part of the plan."""
  px, py = position[:, 0], position[:, 1]
  if (path_std is None or not np.isfinite(path_std).all() or np.any(path_std < 0.) or path_std[0] > .5 or
      not np.isfinite(position[:, :2]).all() or abs(px[0]) > .05 or np.any(np.diff(px) <= 0.)):
    return None
  uncertain = np.flatnonzero(path_std > .5)
  end = min(x[-1], px[uncertain[0] - 1] if uncertain.size else px[-1])
  if end < SPATIAL_MIN_HORIZON:
    return None

  # Test every breakpoint of the piecewise-linear curves. Weight the median by
  # distance, since the native lane samples are clustered near the car.
  stations = np.concatenate((x[x < end], px[(px > 0.) & (px < end)], [end]))
  path = np.interp(stations, px, py)
  l, r = np.interp(stations, x, left), np.interp(stations, x, right)
  widths = r - l
  if not (np.all(l < path) and np.all(path < r) and np.min(widths) >= MIN_LANE_WIDTH + MIN_WIDTH_MARGIN and
          np.max(widths) <= SPATIAL_MAX_WIDTH and max(np.ptp(widths), np.ptp(path - l), np.ptp(r - path)) <= WIDTH_LEARN_SPREAD):
    return None
  if reference is not None:
    # While bridging, require live agreement at every station. An edge may
    # veto a painted pair but cannot contribute to its width estimate.
    if (end < min(WIDTH_FIT_END, px[-1]) or not isinstance(edges, np.ndarray) or edges.shape != (1, 2, len(x), 2) or
        np.max(np.abs(widths - reference)) > WIDTH_LEARN_CHANGE):
      return None
    a, b = (np.interp(stations, x, y) for y in edges[0, :, :, 0])
    if not (np.isfinite(a).all() and np.isfinite(b).all() and np.all(a <= l) and np.all(r <= b)):
      return None
  return float(np.median(np.interp(np.arange(0., end + 1e-6), x, right - left)))


def anchor_gain(x: np.ndarray | float) -> np.ndarray | float:
  progress = np.clip((np.asarray(x) - ANCHOR_BLEND_START) / (ANCHOR_BLEND_END - ANCHOR_BLEND_START), 0.0, 1.0)
  return progress ** 3 * (10.0 + progress * (-15.0 + 6.0 * progress))


def blend_path(center: np.ndarray, e2e: np.ndarray, x: np.ndarray) -> tuple[np.ndarray, float]:
  """Align E2E's offset/heading over the whole fit, then blend residual shape.

  Near samples retain E2E's shape plus the affine alignment. Far samples reach
  the lane midpoint. This virtual target need not start at the vehicle origin:
  its displacement is a tracking error, not a curvature to differentiate.
  """
  heading, offset = np.polyfit(x, center - e2e, 1)
  aligned = e2e + offset + heading * x
  return aligned + anchor_gain(x) * (center - aligned), float(heading)


def correction_limit(speed: float) -> float:
  if speed >= LOW_SPEED_END:
    return MAX_CORRECTION
  ramp = min((LOW_SPEED_END - speed) / 8., 1.)
  return min(MAX_CORRECTION + (LOW_SPEED_MAX_CORRECTION - MAX_CORRECTION) * ramp,
             LOW_SPEED_MAX_LAT_ACCEL / max(speed * speed, 1.))


def short_fit_end(speed: float) -> float:
  return min(SHORT_MAX_LOOKAHEAD, max(NEAR_FIT_END, 2. * speed))


def near_line_stds(output: dict[str, np.ndarray]) -> np.ndarray:
  stds = np.asarray(output.get('lane_lines_stds', []))
  return stds[0, 1:3, 0, 0] if stds.shape == output['lane_lines'].shape else np.full(2, np.inf)


def use_short_fit(output: dict[str, np.ndarray], speed: float) -> bool:
  if speed >= LOW_SPEED_END:
    return False
  # Uncertain paint cannot unlock the shorter fit or higher limit. Keep the
  # original fit if the plan and lane geometry still pass its normal checks.
  stds = near_line_stds(output)
  return bool(np.all((stds >= 0.) & (stds <= .30)))


def short_anchor(plan_x: np.ndarray, plan_y: np.ndarray, center: np.ndarray, x: np.ndarray,
                 speed: float) -> tuple[float, float, float]:
  # A predicted stop behind a lead may leave repeated or reversing samples.
  # Never sort the tail, interpolate through a gap, or extend the stopped path.
  stopped = np.flatnonzero(np.diff(plan_x) <= 0.)
  if stopped.size:
    end = stopped[0] + 1
    plan_x, plan_y = plan_x[:end], plan_y[:end]
  if len(plan_x) < 4 or not np.isfinite(plan_x).all() or not np.isfinite(plan_y).all():
    raise ValueError("invalid short E2E position path")
  fit = (x >= SHORT_FIT_START) & (x <= min(short_fit_end(speed), plan_x[-1]))
  fit_x = x[fit]
  if len(fit_x) < 3 or fit_x[-1] < SHORT_MIN_HORIZON or plan_x[0] > fit_x[0]:
    raise ValueError("short path lacks a shared lane horizon")
  lookahead = min(max(2. * speed, SHORT_MIN_HORIZON), float(fit_x[-1]))
  residual = center[fit] - np.interp(fit_x, plan_x, plan_y)
  if not np.isfinite(residual).all():
    raise ValueError("invalid short-path lane residual")
  weights = np.exp(-0.5 * ((fit_x - lookahead) / max(3., lookahead * .30)) ** 2)
  error = float(np.dot(weights, residual) / weights.sum())
  limit = correction_limit(speed)
  return float(np.clip(2. * error / lookahead ** 2, -limit, limit)), error, lookahead


def anchor_correction(output: dict[str, np.ndarray], center: np.ndarray, x: np.ndarray, speed: float) -> tuple[float, float, float]:
  position = np.asarray(output['plan'][0, :, Plan.POSITION], dtype=np.float64)
  if position.ndim != 2 or position.shape[1] < 2:
    raise ValueError("E2E position path has an invalid shape")
  plan_x, plan_y = position[:, 0], position[:, 1]
  if use_short_fit(output, speed):
    return short_anchor(plan_x, plan_y, center, x, speed)
  valid = np.isfinite(plan_x) & np.isfinite(plan_y)
  plan_x, plan_y = plan_x[valid], plan_y[valid]
  if plan_x.shape[0] < 4 or np.any(np.diff(plan_x) <= 0.0):
    raise ValueError("E2E position path is not a finite increasing path")
  fit = (x >= ANCHOR_FIT_START) & (x <= ANCHOR_FALLBACK_END)
  if np.count_nonzero(fit) < 3:
    raise ValueError("lane horizon has too few anchor samples")
  if plan_x[0] > x[fit][0] or plan_x[-1] < x[fit][-1]:
    raise ValueError("E2E position path does not cover the anchor horizon")
  fit = (x >= ANCHOR_FIT_START) & (x <= ANCHOR_FIT_END) & (x <= plan_x[-1])
  fit_x = x[fit]
  e2e = np.interp(fit_x, plan_x, plan_y)
  relative = center[fit] - e2e
  if not np.all(np.isfinite(relative)):
    raise ValueError("lane/E2E anchor path is not finite")
  lookahead = float(np.clip(2.0 * speed, MIN_LOOKAHEAD, MAX_LOOKAHEAD))
  target, heading = blend_path(center[fit], e2e, fit_x)
  gain = anchor_gain(fit_x)
  # Keep the established heading damping and fit all reliable target samples.
  field = gain * (target - e2e - (1.0 - HEADING_GAIN) * heading * fit_x)
  weights = np.exp(-0.5 * ((fit_x - lookahead) / (PATH_WEIGHT_SPREAD * lookahead)) ** 2)
  weights *= np.gradient(fit_x) * fit_x ** 2
  # Normalize the least-squares arc response to a parallel path displacement.
  error = float(anchor_gain(lookahead) * np.dot(weights, field) / np.dot(weights, gain))
  correction = float(np.clip(2.0 * error / (lookahead * lookahead), -MAX_CORRECTION, MAX_CORRECTION))
  return correction, error, lookahead


def near_geometry(center: np.ndarray, x: np.ndarray) -> tuple[float, float]:
  fit = (x >= 0.0) & (x <= NEAR_FIT_END)
  if np.count_nonzero(fit) < 3 or not np.all(np.isfinite(center[fit])):
    raise ValueError("invalid near-lane geometry")
  _, heading, offset = np.polyfit(x[fit], center[fit], 2)
  return float(offset), float(heading)


def soften_correction(correction: float) -> float:
  if abs(correction) >= CORRECTION_DEADBAND:
    return correction
  ramp = float(np.clip((abs(correction) / CORRECTION_DEADBAND - 0.5) * 2.0, 0.0, 1.0))
  return correction * ramp * ramp * (3.0 - 2.0 * ramp)


def approach_scale(offset: float, rate: float) -> float:
  if offset * rate >= 0.0:
    return 1.0
  near_weight = float(np.clip((0.30 - abs(offset)) / 0.20, 0.0, 1.0))
  fraction = min(APPROACH_TIME * abs(rate) / max(abs(offset), 1e-6), APPROACH_MAX_FRACTION)
  return 1.0 - near_weight * fraction


class LanePolicy:
  def __init__(self, logger=None):
    self.logger = logger
    self.last_mode = None
    self.last_mode_time = self.last_anchor_time = 0.0
    self.error_logged = False
    self.reset()

  @property
  def blending(self) -> bool:
    """HUD status while fresh two-line confidence is qualifying."""
    return not self.active and self.arm_time > 0.0

  def reset(self) -> None:
    self.curve_release_frames = 0
    self.active = False
    self.arm_time = self.correction = 0.0
    self.arm_width_ref: float | None = None
    self.used_width_margin = False
    self.last_turn_sign = self.last_curve_sign = 0
    self.turn_release = 0.0
    self.learned_width = None
    self.spatial_width: float | None = None
    self.width_time = self.width_age = self.width_travel = self.gap_time = 0.0
    self.arm_gap = self.width_gap = 0.0
    self.line_age = [math.inf, math.inf]
    self.geometry_time = None
    self.geometry_dt = DT
    self.last_center_offset = None
    self.anchor_side = None
    self.left_source = self.right_source = 'none'
    self.geometry_consensus = 'unavailable'
    self.reset_motion()
    self.reset_bias()

  def reset_motion(self) -> None:
    self.motion_time: float | None = None
    self.motion_offset = self.motion_bias = 0.0

  def reset_bias_arm(self) -> None:
    self.bias_arm_time = self.bias_pause_time = 0.0
    self.bias_error_sign = 0

  def reset_bias(self) -> None:
    self.bias = 0.0
    self.reset_bias_arm()

  def _mode(self, mode: str) -> None:
    now = time.monotonic()
    if self.logger is not None and mode != self.last_mode and now - self.last_mode_time >= LOG_INTERVAL:
      self.logger.info(f"ui-lp-full-center: {mode}")
      self.last_mode, self.last_mode_time = mode, now

  def _fallback(self, e2e: float, reason: str) -> float:
    self.reset()
    self._mode(reason)
    return float(e2e)

  def _record(self, lookahead: float, error: float, e2e: float, offset: float, rate: float, geometric_rate: float,
              ready: bool) -> None:
    now = time.monotonic()
    if self.logger is not None and now - self.last_anchor_time >= LOG_INTERVAL:
      self.logger.info(" ".join((
        f"lp-e2e-blend: x={lookahead:.1f}m error={error:+.3f}m corr={self.correction:+.6f} e2e={e2e:+.6f}",
        f"offset={offset:+.3f}m rate={rate:+.3f}m/s bias={self.bias:+.6f}",
        f"geom_rate={geometric_rate:+.3f}m/s rate_bias={self.motion_bias:+.3f}m/s motion_ready={int(ready)}",
        f"bias_arm={self.bias_arm_time:.2f}s bias_pause={self.bias_pause_time:.2f}s",
        f"sources={self.left_source}/{self.right_source} width={self.learned_width} width_age={self.width_age:.2f}s",
        f"geometry={self.geometry_consensus}",
      )))
      self.last_anchor_time = now

  def _stable_arm_pair(self, x: np.ndarray, left: np.ndarray, right: np.ndarray, speed: float, width: float) -> bool:
    """Check the full painted corridor, including the near field while settling after a lane change."""
    if speed < LOW_SPEED_END or self.arm_width_ref is None or abs(width - self.arm_width_ref) > MIN_WIDTH_MARGIN:
      return False
    widths = (right - left)[x <= WIDTH_FIT_END]
    if not (np.min(widths) >= MIN_LANE_WIDTH and np.ptp(widths) <= ARM_WIDTH_SPREAD and
            np.max(widths) <= MAX_LANE_WIDTH - MIN_WIDTH_MARGIN):
      return False
    offset, heading = near_geometry(.5 * (left + right), x)
    return (abs(offset) <= ARM_MAX_OFFSET and abs(speed * heading) <= ARM_MAX_LAT_RATE and
            (self.last_center_offset is None or abs(offset - self.last_center_offset) <= MOTION_MAX_STEP))

  def _centerline(self, output: dict[str, np.ndarray], x: np.ndarray, speed: float, spatial_allowed: bool) -> tuple[np.ndarray | None, bool, bool]:
    """Return the center, corroborated pair status and strong-paint status."""
    left, right = output['lane_lines'][0, 1:3, :, 0].astype(np.float64)
    left_prob, right_prob = inner_probs(output)
    if use_short_fit(output, speed):
      # Distant lane estimates beyond a stopped lead can diverge.
      fit = (x >= SHORT_FIT_START) & (x <= short_fit_end(speed))
    else:
      fit = (x >= WIDTH_FIT_START) & (x <= WIDTH_FIT_END)
    if x.shape != left.shape or np.count_nonzero(fit) < 3:
      raise ValueError("lane-line horizon does not match ModelConstants.X_IDXS")
    near_stds = near_line_stds(output)
    precise = np.isfinite(near_stds) & (near_stds >= 0.) & (near_stds <= WIDTH_LEARN_STD)
    position = np.asarray(output['plan'][0, :, Plan.POSITION], dtype=float)
    plan_stds = np.asarray(output.get('plan_stds', []))
    path_std = plan_stds[0, :, 1] if plan_stds.shape == output['plan'].shape else None
    self.geometry_consensus = geometry_consensus(x, left, right, position[:, 0], position[:, 1], path_std)
    valid_left = np.isfinite(left_prob) and np.all(np.isfinite(left[fit]))
    valid_right = np.isfinite(right_prob) and np.all(np.isfinite(right[fit]))
    consistent_pair = (valid_left and valid_right and np.all(precise) and
                       np.ptp(right[fit] - left[fit]) <= WIDTH_LEARN_SPREAD)
    # Lower confidence needs agreement between both painted lines and the E2E path.
    corroborated = self.geometry_consensus == 'all' and consistent_pair
    pair_floor = ARM_LINE_PROB if corroborated else RETAIN_LINE_PROB
    valid_left &= left_prob >= pair_floor
    valid_right &= right_prob >= pair_floor
    if self.geometry_consensus in ('left', 'right'):
      anchor = 1 if self.geometry_consensus == 'left' else 0
      if (min(left_prob, right_prob) < RETAIN_LINE_PROB or (left_prob, right_prob)[anchor] < SINGLE_LINE_PROB or
          not 0. <= near_stds[anchor] <= SINGLE_LINE_STD):
        self.geometry_consensus = 'ambiguous'
    rejected = (self.geometry_consensus == 'left', self.geometry_consensus == 'right')
    valid_left &= not rejected[0]
    valid_right &= not rejected[1]
    for side, probability in enumerate((left_prob, right_prob)):
      self.line_age[side] += self.geometry_dt
      if not rejected[side] and probability >= SINGLE_LINE_PROB and 0. <= near_stds[side] <= SINGLE_LINE_STD:
        self.line_age[side] = 0.0
    self.width_age += self.geometry_dt
    self.width_travel += max(0., speed) * self.geometry_dt
    spatial_allowed &= 0. <= left_prob <= 1. and 0. <= right_prob <= 1.
    if not spatial_allowed or self.width_age > PAINT_GAP_TIME:
      self.spatial_width = None
    center, arm_pair, strong = None, False, False
    if valid_left and valid_right:
      strong = min(left_prob, right_prob) >= STRONG_LINE_PROB
      width, valid_width = lane_width(left, right, fit, retaining=self.active and strong)
      margin_arm = False
      if not self.active:
        # Only a normal-width start can seed a run. Pin its width so a gradual
        # taper cannot qualify through a series of small changes.
        if self.arm_time == 0.:
          self.arm_width_ref = width if valid_width else None
        if self.arm_width_ref is not None:
          stable = (corroborated and position[0, 0] <= WIDTH_FIT_START and position[-1, 0] >= WIDTH_FIT_END and
                    min(left_prob, right_prob) >= ARM_WIDTH_PROB and
                    np.all(near_stds <= NARROW_RETAIN_STD) and self._stable_arm_pair(x, left, right, speed, width))
          if not stable:
            self.arm_width_ref = None
            if self.used_width_margin:
              return None, False, False  # never transfer margin credit to a weaker or different pair
          elif not valid_width:
            margin_arm = True
            self.used_width_margin = True
            valid_width = True
      trusted_width = (self.learned_width is not None and self.width_time >= WIDTH_LEARN_TIME and
                       self.width_age <= WIDTH_MEMORY_TIME and self.width_travel <= WIDTH_MEMORY_DISTANCE and
                       abs(width - self.learned_width) <= WIDTH_LEARN_CHANGE)
      precise_anchor = any(probability >= SINGLE_LINE_PROB and 0. <= std <= SINGLE_LINE_STD
                           for probability, std in zip((left_prob, right_prob), near_stds, strict=True))
      if not valid_width and self.active and trusted_width and precise_anchor and min(left_prob, right_prob) >= RETAIN_LINE_PROB:
        # One boundary can lose confidence while both still describe the learned
        # lane. Keep the active width bounds instead of reapplying cold admission
        # margins; use the current midpoint, never a frozen path.
        _, valid_width = lane_width(left, right, fit, retaining=True)
      if not valid_width and self.active and strong:
        # A narrow estimate needs precise near-field paint and near-parallel
        # geometry across the current fit; no previous width is carried over.
        if np.all(np.isfinite(near_stds)) and np.all((near_stds >= 0.0) & (near_stds <= NARROW_RETAIN_STD)):
          _, valid_width = lane_width(left, right, fit, stable_narrow=True)
      if (not valid_width and self.active and strong and trusted_width and self.geometry_consensus == 'all' and
          np.all(np.isfinite(near_stds)) and np.all((near_stds >= 0.) & (near_stds <= NARROW_RETAIN_STD))):
        # A precise, parallel estimate can straddle the 2.50 m threshold by a
        # few centimetres. Retain only a recently learned lane and current
        # midpoint. This cannot acquire a narrow lane or refresh its memory.
        low, median, high = np.percentile((right - left)[fit], (10., 50., 90.))
        valid_width = (CONSENSUS_NARROW_LOW <= low <= median <= MAX_LANE_WIDTH and
                       high <= MAX_LANE_WIDTH - MIN_WIDTH_MARGIN and high - low <= NARROW_RETAIN_SPREAD)
      if (not valid_width and self.active and trusted_width and min(left_prob, right_prob) >= SINGLE_LINE_RETAIN_PROB and
          max(left_prob, right_prob) >= STRONG_LINE_PROB and np.all(np.isfinite(near_stds)) and
          np.all((near_stds >= 0.) & (near_stds <= .18))):
        # A short, small narrowing with precise live paint need not erase a
        # trusted width. Use the current midpoint, not the remembered boundaries.
        _, valid_width = lane_width(left, right, fit, stable_narrow=True, narrow_spread=LEARNED_NARROW_SPREAD)
      width_gap = False
      if (not valid_width and not self.active and self.arm_time >= ARM_WIDTH_TIME and strong and
          self.learned_width is not None and abs(width - self.learned_width) <= WIDTH_LEARN_CHANGE and
          np.all(np.isfinite(near_stds)) and np.all((near_stds >= 0.) & (near_stds <= SINGLE_LINE_STD))):
        _, valid_width = lane_width(left, right, fit, retaining=True)
        width_gap = valid_width
        # Do not throw away already qualified frames for a brief dip into the
        # active width margin. The dip earns no arming or width confidence and
        # the existing paint-gap timer still limits how long it can be bridged.
        strong = False
      if valid_width:
        center = 0.5 * (left + right)
        arm_pair = not width_gap and corroborated
        width_confident = min(left_prob, right_prob) >= .90 and max(left_prob, right_prob) >= .95
        width_geometry = self.geometry_consensus in ('all', 'path', 'unavailable') and width >= MIN_LANE_WIDTH
        # Admission-margin frames can qualify the live pair, never a single-line fallback.
        if not margin_arm and not width_gap and width_geometry and width_confident and consistent_pair:
          if self.learned_width is None or abs(width - self.learned_width) > WIDTH_LEARN_CHANGE:
            self.learned_width, self.width_time = width, 0.0
            self.spatial_width = None
          alpha = self.geometry_dt / (1.0 + self.geometry_dt)
          self.learned_width += alpha * (width - self.learned_width)
          self.width_time = min(WIDTH_LEARN_TIME, self.width_time + self.geometry_dt)
          # Keep early evidence separate from the long-term single-line and narrow-lane exceptions.
          if spatial_allowed and self.width_time < WIDTH_LEARN_TIME and self.geometry_consensus != 'path':
            if self.spatial_width is None or abs(width - self.spatial_width) > WIDTH_LEARN_CHANGE:
              self.spatial_width = spatial_paint_width(x, left, right, position, path_std)
            else:
              self.spatial_width += alpha * (width - self.spatial_width)
          else:
            self.spatial_width = None
          self.width_age = self.width_travel = 0.0
          self.width_gap = 0.0
        else:
          if not corroborated or (self.spatial_width is not None and abs(width - self.spatial_width) > WIDTH_LEARN_CHANGE):
            self.spatial_width = None
          self.width_gap += self.geometry_dt
          if self.width_gap > WIDTH_LEARN_GAP and self.width_time < WIDTH_LEARN_TIME:
            self.width_time = 0.0
        self.left_source = self.right_source = 'painted'
        self.anchor_side = None
        self.gap_time = 0.0
      else:
        return None, False, False  # two visible lines disagree; memory must not conceal a split
    elif (self.active and self.spatial_width is not None and corroborated and
          min(left_prob, right_prob) >= PAINT_GAP_PROB and max(left_prob, right_prob) >= SINGLE_LINE_PROB and
          near_stds[int(right_prob > left_prob)] <= SINGLE_LINE_STD):
      # Bridge only a confidence dip using both current painted curves.
      if spatial_paint_width(x, left, right, position, path_std, reference=self.spatial_width, edges=output.get('road_edges')) is not None:
        center = .5 * (left + right)
        self.left_source = self.right_source = 'painted'
        self.gap_time = self.width_age  # the bridge never refreshes either estimate
    elif (self.active and self.learned_width is not None and self.width_time >= WIDTH_LEARN_TIME and
          self.width_age <= WIDTH_MEMORY_TIME and self.width_travel <= WIDTH_MEMORY_DISTANCE):
      probabilities = (left_prob, right_prob)
      lines = (left, right)
      for side in (0, 1):
        threshold = SINGLE_LINE_RETAIN_PROB if self.anchor_side == side or self.line_age[side] <= PAINT_GAP_TIME else SINGLE_LINE_PROB
        if (not rejected[side] and probabilities[side] >= threshold and
            (probabilities[1 - side] < RETAIN_LINE_PROB or rejected[1 - side]) and
            0. <= near_stds[side] <= SINGLE_LINE_STD and np.all(np.isfinite(lines[side]))):
          center = lines[side] + (0.5 if side == 0 else -0.5) * self.learned_width
          self.left_source, self.right_source = ('painted', 'learnedWidth') if side == 0 else ('learnedWidth', 'painted')
          self.anchor_side = side
          self.gap_time = 0.0
          break
      if (center is None and not any(rejected) and min(probabilities) >= PAINT_GAP_PROB and
          np.all(near_stds <= SINGLE_LINE_STD) and np.all(precise)):
        width, valid_width = lane_width(left, right, fit, retaining=True)
        self.gap_time += self.geometry_dt
        if valid_width and abs(width - self.learned_width) <= WIDTH_LEARN_CHANGE and self.gap_time <= PAINT_GAP_TIME:
          center = 0.5 * (left + right)  # bridge confidence dips with fresh geometry, never a frozen path
          self.left_source = self.right_source = 'painted'
    else:
      self.width_time = 0.0 if self.width_time < WIDTH_LEARN_TIME else self.width_time
    if center is not None:
      offset, _ = near_geometry(center, x)
      if not strong and (self.anchor_side is not None or self.gap_time > 0.0):
        if (abs(offset) > 1.2 or self.last_center_offset is None or
            abs(offset - self.last_center_offset) > max(.25, .1 * max(0., speed) * self.geometry_dt)):
          return None, False, False
      self.last_center_offset = offset
      return center, arm_pair, strong
    return None, False, False

  def fill_state(self, state, enabled: bool, lateral_active: bool, steering_pressed: bool) -> None:
    state.valid, state.enabled = True, enabled
    state.active = enabled and self.active and lateral_active and not steering_pressed
    visible = enabled and (self.active or self.arm_time > 0.0)
    state.leftSource = self.left_source if visible else 'none'
    state.rightSource = self.right_source if visible else 'none'

  def update_motion(self, offset: float, geometric_rate: float, allowed: bool,
                    frame_time: float | None = None) -> tuple[float, bool]:
    """Remove persistent heading-rate error without filtering the steering command."""
    if not allowed:
      self.reset_motion()
      return geometric_rate, False
    if frame_time is None:
      frame_time = 0.0 if self.motion_time is None else self.motion_time + DT
    if not all(math.isfinite(value) for value in (offset, geometric_rate, frame_time)):
      self.reset_motion()
      raise ValueError("invalid lane-motion sample")
    ready = False
    if self.motion_time is not None:
      dt, step = frame_time - self.motion_time, offset - self.motion_offset
      ready = 0.0 < dt <= MOTION_MAX_GAP and abs(step) < MOTION_MAX_STEP
      if ready:
        innovation = dt * (geometric_rate - self.motion_bias) - step
        self.motion_bias = float(np.clip(self.motion_bias + innovation / (MOTION_BIAS_TIME + dt), -MOTION_MAX_BIAS, MOTION_MAX_BIAS))
      else:
        self.motion_bias = 0.0
    self.motion_time, self.motion_offset = frame_time, offset
    return geometric_rate - self.motion_bias, ready

  def update_bias(self, offset: float, rate: float, base: float, allowed: bool) -> float:
    """Learn steady centering error; hold at centre and unwind before crossing."""
    if not allowed or abs(offset) > BIAS_MAX_OFFSET:
      self.reset_bias()
      return 0.0
    error = math.copysign(max(abs(offset) - BIAS_DEADBAND, 0.0), offset)
    bias_sign = sign(self.bias)
    projected = offset + BIAS_RELEASE_PREVIEW * rate
    release = bias_sign * min(bias_sign * offset, bias_sign * projected, 0.0)
    if release * self.bias < 0.0:
      change = float(np.clip(BIAS_RELEASE_GAIN * release, -BIAS_RELEASE_RATE, BIAS_RELEASE_RATE)) * DT
      self.bias = math.copysign(max(abs(self.bias) - abs(change), 0.0), self.bias)
      self.reset_bias_arm()
    elif error == 0.0:
      self.reset_bias_arm()
    else:
      if sign(error) != self.bias_error_sign:
        self.reset_bias_arm()
      self.bias_error_sign = sign(error)
      steady = abs(rate) <= BIAS_MAX_RATE
      if steady:
        self.bias_pause_time = 0.0
        self.bias_arm_time = min(self.bias_arm_time + DT, BIAS_ARM_TIME)
      else:
        self.bias_pause_time = min(self.bias_pause_time + DT, BIAS_MAX_PAUSE)
        if self.bias_pause_time >= BIAS_MAX_PAUSE:
          self.bias_arm_time = 0.0
      if steady and self.bias_arm_time >= BIAS_ARM_TIME:
        change = float(np.clip(BIAS_KI * error, -BIAS_BUILD_RATE, BIAS_BUILD_RATE)) * DT
        candidate = float(np.clip(self.bias + change, -BIAS_MAX, BIAS_MAX))
        total = base + candidate
        if abs(total) <= MAX_CORRECTION or change * total < 0.0:
          self.bias = candidate
    return self.bias

  def _track_turn(self, e2e: float) -> None:
    if abs(e2e) >= TURN_THRESHOLD:
      direction = sign(e2e)
      if self.last_turn_sign and direction != self.last_turn_sign:
        self.turn_release = TURN_RELEASE_TIME
      self.last_turn_sign = direction

  def _guard_correction(self, correction: float, e2e: float, v_ego: float) -> tuple[float, bool]:
    """Release stale alignment during lane-target or E2E turn reversals."""
    # A wider reversal deadband ignores small sign noise around centre. The
    # speed-dependent pause is captured at entry. Neither speed changes nor
    # reversals during the pause can extend it.
    target_sign = sign(correction) if abs(correction) >= 2.0 * CORRECTION_DEADBAND else 0
    if abs(e2e) >= CURVE_THRESHOLD:
      if target_sign:
        if self.curve_release_frames == 0 and self.last_curve_sign and target_sign != self.last_curve_sign:
          self.curve_release_frames = curve_reversal_frames(v_ego)
        self.last_curve_sign = target_sign
    else:
      self.last_curve_sign = 0
    guarded = self.turn_release > 0.0 or self.curve_release_frames > 0
    if self.turn_release > 0.0:
      self.reset_motion()
      self.turn_release = max(0.0, self.turn_release - DT)
      if correction * e2e < 0.0:
        correction = 0.0
    if self.curve_release_frames > 0:
      self.curve_release_frames -= 1
      correction = 0.0
    return correction, guarded

  def update(self, model_output: dict[str, np.ndarray], e2e_curvature: float, v_ego: float,
             blinkers_active: bool = False, lane_policy_enabled: bool = False,
             lateral_active: bool = False, steering_pressed: bool = False, frame_time: float | None = None,
             lane_change_active: bool = False) -> float:
    if not lane_policy_enabled:
      return self._fallback(e2e_curvature, "stock-e2e (lane toggle off)")
    if steering_pressed:
      return self._fallback(e2e_curvature, "stock-e2e fallback: driver steering")
    if lane_change_active:
      return self._fallback(e2e_curvature, "stock-e2e fallback: lane-change state")
    if blinkers_active:
      return self._fallback(e2e_curvature, "stock-e2e fallback: blinker")
    try:
      if not all(math.isfinite(value) for value in (v_ego, e2e_curvature)):
        raise ValueError("non-finite speed or E2E curvature")
      if v_ego < MIN_CENTERING_SPEED:
        return self._fallback(e2e_curvature, "stock-e2e fallback: below centering speed")
      if frame_time is not None:
        if not math.isfinite(frame_time):
          raise ValueError("invalid lane frame time")
        dt = frame_time - self.geometry_time if self.geometry_time is not None else DT
        if not 0. < dt <= MOTION_MAX_GAP:
          return self._fallback(e2e_curvature, "stock-e2e fallback: stale lane geometry")
        self.geometry_time, self.geometry_dt = frame_time, dt
      else:
        self.geometry_dt = DT
      # Desire slots 3/4 are lane-change left/right in the model output layout.
      desire = model_output['desire_state'][0]
      lane_change_prob = float(desire[3] + desire[4])
      if not math.isfinite(lane_change_prob):
        raise ValueError("non-finite lane-change probability")
      if lane_change_prob > MAX_LANE_CHANGE_PROB:
        return self._fallback(e2e_curvature, "stock-e2e fallback: lane-change intent")
      x = np.asarray(ModelConstants.X_IDXS, dtype=np.float64)
      spatial_allowed = (lateral_active and .5 * DT <= self.geometry_dt <= 1.5 * DT and abs(e2e_curvature) * v_ego ** 2 < 1.5 and
                         np.all(desire[1:5] >= 0.) and np.sum(desire[1:5]) <= MAX_LANE_CHANGE_PROB)
      center, arm_pair, strong = self._centerline(model_output, x, v_ego, spatial_allowed)
      if center is None:
        return self._fallback(e2e_curvature, "stock-e2e fallback: lane geometry or confidence")
      if not self.active:
        left_prob, right_prob = inner_probs(model_output)
        trusted_pair = (self.width_time >= WIDTH_LEARN_TIME and self.width_age == 0. and
                        min(left_prob, right_prob) >= .90 and max(left_prob, right_prob) >= .95)
        if strong or trusted_pair or arm_pair:
          self.arm_time = min(self.arm_time + self.geometry_dt, ARM_TIME)
          self.arm_gap = 0.0
        else:
          self.arm_gap += self.geometry_dt
          if min(inner_probs(model_output)) < SINGLE_LINE_RETAIN_PROB or self.arm_gap > PAINT_GAP_TIME:
            self.arm_time = 0.0
        if self.arm_time < ARM_TIME:
          self._mode("stock-e2e fallback: arming lane confidence")
          return float(e2e_curvature)
        self.active = True

      correction, error, lookahead = anchor_correction(model_output, center, x, v_ego)
      offset, heading = near_geometry(center, x)
      if not all(math.isfinite(value) for value in (correction, error, offset, heading)):
        raise ValueError("non-finite centering geometry")
      # Show available paint while inactive, but start each engagement from zero correction.
      if not lateral_active:
        self.correction = 0.
        self.reset_motion()
        self.reset_bias()
        return float(e2e_curvature)
      self._track_turn(e2e_curvature)
      feedback_allowed = strong and v_ego >= 10.0 and abs(e2e_curvature) * v_ego ** 2 < 1.5
      motion_allowed = feedback_allowed and abs(offset) <= BIAS_MAX_OFFSET and self.turn_release <= 0.0
      geometric_rate = v_ego * heading
      rate, ready = self.update_motion(offset, geometric_rate, motion_allowed, frame_time)
      if strong and correction * offset > 0.0:
        correction *= approach_scale(offset, rate)
      correction, guarded = self._guard_correction(soften_correction(correction), e2e_curvature, v_ego)
      if guarded:
        rate, ready = geometric_rate, False
      correction += self.update_bias(offset, rate, correction, feedback_allowed and ready)
      # Only strong paired paint may use the additional low-speed authority.
      limit = correction_limit(v_ego)
      target_limit = limit if strong and use_short_fit(model_output, v_ego) else MAX_CORRECTION
      correction = float(np.clip(correction, -target_limit, target_limit))
      # Smooth entry, with faster release when an old correction becomes stale.
      releasing = abs(correction) < abs(self.correction) or correction * self.correction < 0.0
      step = RELEASE_STEP if releasing else ENGAGE_STEP
      self.correction += float(np.clip(correction - self.correction, -step, step))
      # A confidence dip releases the extra correction at the normal rate.
      # The speed-dependent physical bound still applies on every frame.
      self.correction = max(-limit, min(limit, self.correction))
      self._record(lookahead, error, e2e_curvature, offset, rate, geometric_rate, ready)
      self.error_logged = False
      self._mode("E2E path fit")
      return float(e2e_curvature + self.correction)
    except (KeyError, IndexError, TypeError, ValueError, FloatingPointError, np.linalg.LinAlgError) as err:
      if not self.error_logged and self.logger is not None:
        self.logger.warning(f"ui-lp-full-center input error: {type(err).__name__}: {err}")
      self.error_logged = True
      return self._fallback(e2e_curvature, "stock-e2e fallback: lane-policy input error")
