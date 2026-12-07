"""Highway road-grade estimate; no planner or actuator commands are modified here.

Calibrated vehicle pitch still contains a slowly varying attitude/body offset. GPS
vertical velocity anchors that offset; pitch supplies the faster terrain changes.
An invalid result holds the last trusted acceleration for a caller-managed handoff.
"""
from collections import deque
from dataclasses import dataclass
import math
from statistics import median


@dataclass(frozen=True)
class GradeInputs:
  now: float
  v_ego: float
  a_ego: float
  pitch: float
  pitch_rate: float
  mount_pitch: float
  pose_time: float
  pose_valid: bool
  gps_time: float
  gps_n: float
  gps_e: float
  gps_d: float
  gps_valid: bool
  gps_has_fix: bool
  gps_speed_accuracy: float
  pedals_pressed: bool = False
  esp_active: bool = False


@dataclass(frozen=True)
class GradeEstimate:
  accel: float = 0.0
  valid: bool = False
  ready: bool = False
  pitch_bias: float = 0.0
  gps_accel: float = 0.0
  reason: str = "uninitialized"
  sample_count: int = 0


class GradeEstimator:
  MIN_SPEED = 25.0  # m/s; only the highway regime was analyzed
  MAX_ACCEL = 0.5  # m/s², about 5% grade
  MAX_ACCEL_RATE = 0.1  # m/s³ while qualified; availability transitions belong to the caller
  POSE_MAX_AGE = 0.3
  GPS_MAX_AGE = 1.5
  GPS_BRIDGE_AGE = 3.0  # absolute age of the last accepted fix, never refreshed by a rejected fix
  RESET_AFTER = 5.0
  QUALIFY_TIME = 10.0
  QUALIFY_SAMPLES = 8
  QUALIFY_MAX_GAP = 3.0
  QUALIFY_WINDOW = 20.0
  QUALIFY_BIAS_MAD = 0.006  # rad; reject inconsistent offset observations during warmup
  PITCH_TAU = 0.5
  STEADY_ACCEL_TAU = 0.5
  STEADY_PITCH_RATE_TAU = 0.3
  GPS_TAU = 2.0
  BIAS_TAU = 45.0
  MAX_DISAGREEMENT = 0.02  # rad; sustained discrepancy invalidates the estimate
  DISAGREEMENT_TIME = 2.0
  GRAVITY = 9.81

  def __init__(self):
    self._now: float | None = None
    self._mount_pitch: float | None = None
    self._invalid_since: float | None = None
    self._accel = 0.0
    self.estimate = GradeEstimate()
    self._reset_learning()

  def _reset_learning(self):
    # Keep _accel for the caller's fade/handoff; it must not be used while invalid.
    self._ready = False
    self._pitch: float | None = None
    self._steady_accel: float | None = None
    self._steady_pitch_rate: float | None = None
    self._gps_pitch: float | None = None
    self._bias = 0.0
    self._mount_pitch = None
    self._last_gps_time: float | None = None
    self._last_gps_angle: float | None = None
    self._disagreement_since: float | None = None
    self._disagreement_latched = False
    self._qualification: deque[tuple[float, float]] = deque(maxlen=64)
    self._gps_angles: deque[float] = deque(maxlen=3)

  def _result(self, valid: bool, reason: str) -> GradeEstimate:
    self.estimate = GradeEstimate(
      accel=self._accel,
      valid=valid,
      ready=self._ready,
      pitch_bias=self._bias,
      gps_accel=self.GRAVITY * math.sin(self._gps_pitch) if self._gps_pitch is not None else 0.0,
      reason=reason,
      sample_count=len(self._qualification),
    )
    return self.estimate

  def _invalid(self, now: float, reason: str, preserve_qualification: bool = False) -> GradeEstimate:
    if self._invalid_since is None:
      self._invalid_since = now
    if now - self._invalid_since >= self.RESET_AFTER:
      self._reset_learning()
    elif not self._ready and not preserve_qualification:
      # Hard sensor/driver faults invalidate the warmup. Isolated poor GPS fixes
      # are skipped instead; distinct accepted fixes still have a bounded gap.
      self._qualification.clear()
    return self._result(False, reason)

  @staticmethod
  def _filter(previous: float, sample: float, dt: float, tau: float) -> float:
    return previous + -math.expm1(-dt / tau) * (sample - previous)

  def _publish_estimate(self, now: float, dt: float, *, qualified_now: bool = False,
                        check_gps: bool = True, reason: str = "valid") -> GradeEstimate:
    if not self._ready or self._gps_pitch is None or self._pitch is None:
      self._invalid_since = None
      return self._result(False, "qualifying")
    grade_pitch = self._pitch - self._bias
    if check_gps:
      if abs(grade_pitch - self._gps_pitch) > self.MAX_DISAGREEMENT:
        if self._disagreement_since is None:
          self._disagreement_since = now
        if now - self._disagreement_since >= self.DISAGREEMENT_TIME:
          self._disagreement_latched = True
      else:
        self._disagreement_since = None
        self._disagreement_latched = False
    else:
      # Missing GPS cannot establish a new discrepancy, or erase a proven one.
      self._disagreement_since = None
    if self._disagreement_latched:
      return self._invalid(now, "pitch_gps_disagreement")

    self._invalid_since = None
    target = max(-self.MAX_ACCEL, min(self.GRAVITY * math.sin(grade_pitch), self.MAX_ACCEL))
    if qualified_now:
      # Terrain may have changed during a long outage. The caller ramps this
      # freshly qualified value into actuation instead of using the old sign.
      self._accel = target
    else:
      step = self.MAX_ACCEL_RATE * dt
      self._accel += max(-step, min(target - self._accel, step))
    return self._result(True, reason)

  def _gps_unavailable(self, now: float, dt: float, reason: str) -> GradeEstimate:
    if self._last_gps_time is not None:
      age = now - self._last_gps_time
      if self._ready and 0 <= age <= self.GPS_BRIDGE_AGE:
        # Use the learned bias with fresh vehicle pitch, never the rejected GPS
        # angle, and do not learn or refresh the age of this bridge.
        return self._publish_estimate(now, dt, check_gps=False, reason="gps_bridge")
      if age >= self.RESET_AFTER:
        self._reset_learning()
    return self._invalid(now, reason, preserve_qualification=True)

  def update(self, s: GradeInputs) -> GradeEstimate:
    if not math.isfinite(s.now):
      self._reset_learning()
      self._now = None
      self._invalid_since = None
      return self._result(False, "invalid_time")
    if self._now is not None and s.now < self._now:
      self._reset_learning()
      self._now = s.now
      self._invalid_since = None
      return self._result(False, "time_reversed")
    dt = min(s.now - self._now, 0.2) if self._now is not None else 0.0
    if self._now is not None and s.now - self._now > self.RESET_AFTER:
      self._reset_learning()
    self._now = s.now

    pose_numbers = (s.v_ego, s.a_ego, s.pitch, s.pitch_rate, s.mount_pitch, s.pose_time)
    if not all(math.isfinite(x) for x in pose_numbers):
      return self._invalid(s.now, "invalid_pose")
    if not s.pose_valid or not 0 <= s.now - s.pose_time <= self.POSE_MAX_AGE:
      return self._invalid(s.now, "stale_pose")
    if abs(s.pitch) > 0.35 or abs(s.pitch_rate) > 0.1:
      return self._invalid(s.now, "body_motion")
    if self._mount_pitch is not None and abs(s.mount_pitch - self._mount_pitch) > 0.01:
      self._reset_learning()
      self._mount_pitch = s.mount_pitch
      return self._invalid(s.now, "calibration_changed")
    if self._mount_pitch is None:
      # Compare against the calibration epoch, not the immediately previous sample:
      # many small changes can invalidate the learned bias just like one large jump.
      self._mount_pitch = s.mount_pitch
    if s.v_ego < self.MIN_SPEED:
      return self._invalid(s.now, "low_speed")
    if s.pedals_pressed or s.esp_active:
      return self._invalid(s.now, "driver_or_esp")

    if self._pitch is None:
      self._pitch = s.pitch
    else:
      self._pitch = self._filter(self._pitch, s.pitch, dt, self.PITCH_TAU)
    # Wheel-derived acceleration and angular rate can be noisy at control rate.
    # These causal means are used only to decide whether bias learning is safe;
    # neither the car state nor the planner's acceleration is modified.
    if self._steady_accel is None:
      self._steady_accel, self._steady_pitch_rate = s.a_ego, s.pitch_rate
    else:
      self._steady_accel = self._filter(self._steady_accel, s.a_ego, dt, self.STEADY_ACCEL_TAU)
      self._steady_pitch_rate = self._filter(self._steady_pitch_rate, s.pitch_rate, dt, self.STEADY_PITCH_RATE_TAU)

    gps_numbers = (s.gps_time, s.gps_n, s.gps_e, s.gps_d, s.gps_speed_accuracy)
    if not all(math.isfinite(x) for x in gps_numbers) or not s.gps_valid or not s.gps_has_fix:
      return self._gps_unavailable(s.now, dt, "invalid_gps")
    gps_age = s.now - s.gps_time
    if gps_age < 0:
      return self._invalid(s.now, "stale_gps")
    if gps_age > self.GPS_MAX_AGE:
      return self._gps_unavailable(s.now, dt, "stale_gps")
    horizontal_speed = math.hypot(s.gps_n, s.gps_e)
    if (horizontal_speed < self.MIN_SPEED - 2.0 or abs(horizontal_speed - s.v_ego) > 2.0 or
        not 0 < s.gps_speed_accuracy <= 1.0 or abs(s.gps_d) > 0.08 * horizontal_speed):
      return self._gps_unavailable(s.now, dt, "gps_quality")
    if self._last_gps_time is not None and s.gps_time < self._last_gps_time:
      return self._invalid(s.now, "gps_reordered")

    new_gps = self._last_gps_time is None or s.gps_time > self._last_gps_time
    qualified_now = False
    steady = abs(self._steady_accel) <= 0.15 and abs(self._steady_pitch_rate) <= 0.02
    if new_gps:
      gps_angle = math.atan2(-s.gps_d, horizontal_speed)
      gps_dt = s.gps_time - self._last_gps_time if self._last_gps_time is not None else 0.0
      # A single vertical-velocity spike must not become a pitch-bias update.
      if (self._last_gps_angle is not None and gps_dt <= 1.5 and
          abs(gps_angle - self._last_gps_angle) > 0.035):
        return self._gps_unavailable(s.now, dt, "gps_jump")
      self._gps_angles.append(gps_angle)
      filtered_sample = median(self._gps_angles)
      if self._gps_pitch is None:
        self._gps_pitch = filtered_sample
      else:
        self._gps_pitch = self._filter(self._gps_pitch, filtered_sample, min(gps_dt, 2.0), self.GPS_TAU)
      self._last_gps_time = s.gps_time
      self._last_gps_angle = gps_angle
      if not self._ready:
        # Keep isolated rejected/unsteady fixes from restarting a ten-second
        # warmup, but do not stitch together evidence across prolonged gaps.
        if self._qualification and s.gps_time - self._qualification[-1][0] > self.QUALIFY_MAX_GAP:
          self._qualification.clear()
        while self._qualification and s.gps_time - self._qualification[0][0] > self.QUALIFY_WINDOW:
          self._qualification.popleft()
      if steady:
        observed_bias = self._pitch - self._gps_pitch
        if self._ready:
          self._bias = self._filter(self._bias, observed_bias, min(gps_dt, 2.0), self.BIAS_TAU)
        else:
          self._qualification.append((s.gps_time, observed_bias))
          if (len(self._qualification) >= self.QUALIFY_SAMPLES and
              self._qualification[-1][0] - self._qualification[0][0] >= self.QUALIFY_TIME):
            bias = median(x[1] for x in self._qualification)
            mad = median(abs(x[1] - bias) for x in self._qualification)
            if mad <= self.QUALIFY_BIAS_MAD:
              self._bias = bias
              self._ready = True
              qualified_now = True

    return self._publish_estimate(s.now, dt, qualified_now=qualified_now)
