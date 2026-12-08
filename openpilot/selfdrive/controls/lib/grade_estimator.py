"""Observe highway gravity-load changes from inertial and wheel measurements.

The force-minus-wheel observation contains an unknown constant sensor/mounting
bias. It is never zeroed by learning a cruising average and is not absolute road
grade. The caller captures a reference and applies only changes from it. Gyro
prediction improves short-term tracking; it does not identify suspension pitch.
"""
from dataclasses import dataclass
import math


@dataclass(frozen=True)
class GradeInputs:
  now: float
  v_ego: float
  a_ego: float
  specific_force: float
  pitch_rate: float
  mount_pitch: float
  accel_time: float
  gyro_time: float
  car_time: float
  pose_time: float
  pose_valid: bool
  imu_valid: bool
  pedals_pressed: bool = False
  esp_active: bool = False


@dataclass(frozen=True)
class GradeEstimate:
  accel: float = 0.0
  valid: bool = False
  ready: bool = False
  raw_accel: float = 0.0
  reason: str = "uninitialized"
  sample_count: int = 0
  epoch: int = 0

  @property
  def retain_on_loss(self) -> bool:
    # Restarting qualification does not change the observation's coordinates.
    # The caller keeps the reference and tracks transferred force until recovery.
    return self.reason in ("stale_accel", "stale_gyro", "stale_car", "stale_pose", "low_speed",
                           "observation_outlier", "body_motion_transient", "qualifying")


class GradeEstimator:
  MIN_SPEED = 25.0
  MAX_OBSERVATION = 2.0  # m/s²; includes the unknown constant offset
  MAX_WHEEL_ACCEL = 3.0
  MAX_PITCH_RATE = 0.1  # rad/s; substantial body motion is not useful terrain evidence
  OUTLIER_BRIDGE_TIME = 0.1  # brief vibration spikes cannot establish a new reference
  # A qualified reference survives a short body-motion episode, including its
  # trailing force outliers. This covers a single impact, not sustained motion;
  # the full ordinary qualification must then complete before estimates are valid.
  BODY_TRANSIENT_TIME = 0.25
  IMU_MAX_AGE = 0.1
  CAR_MAX_AGE = 0.1
  POSE_MAX_AGE = 0.3
  RESET_AFTER = 2.0
  QUALIFY_TIME = 2.0
  QUALIFY_SAMPLES = 40
  QUALIFY_MAX_GAP = 0.1
  OBSERVATION_TAU = 0.75
  GRAVITY = 9.81

  def __init__(self):
    self._now: float | None = None
    self._invalid_since: float | None = None
    self._epoch = 0
    self._accel = 0.0
    self._raw_accel = 0.0
    self._ready = False
    self._sample_count = 0
    self._first_sample_time: float | None = None
    self._last_accel_time: float | None = None
    self._last_gyro_time: float | None = None
    self._mount_pitch: float | None = None
    self._body_transient_since: float | None = None
    self._body_accel_time: float | None = None
    self._body_gyro_time: float | None = None
    self.estimate = GradeEstimate()

  def _reset(self, *, preserve_reference: bool = False):
    if preserve_reference and self._body_transient_since is not None:
      # Qualification resets must not discard sensor ordering within an episode.
      if self._last_accel_time is not None:
        self._body_accel_time = max(self._body_accel_time or self._last_accel_time, self._last_accel_time)
      if self._last_gyro_time is not None:
        self._body_gyro_time = max(self._body_gyro_time or self._last_gyro_time, self._last_gyro_time)
    if not preserve_reference:
      # The mount anchor survives soft resets, so a hard fault still invalidates
      # the caller's reference even after filter history/readiness were cleared.
      if self._sample_count or self._ready or self._mount_pitch is not None:
        self._epoch += 1
      self._mount_pitch = None
      self._clear_body_transient()
    self._ready = False
    self._sample_count = 0
    self._first_sample_time = None
    self._last_accel_time = None
    self._last_gyro_time = None

  def _clear_body_transient(self):
    self._body_transient_since = None
    self._body_accel_time = None
    self._body_gyro_time = None

  def _body_transient(self, s: GradeInputs, reason: str) -> GradeEstimate:
    if self._body_transient_since is None:
      if not self._ready:
        return self._hard_invalid(reason)
      self._body_transient_since = s.now
    if s.now - self._body_transient_since > self.BODY_TRANSIENT_TIME:
      return self._hard_invalid(reason)

    # Reject the entire observation and require fresh continuous qualification.
    # The episode deadline survives clean samples and qualification restarts.
    self._reset(preserve_reference=True)
    # A later gyro publication cannot rehabilitate the accelerometer sample
    # rejected here. Recovery starts strictly after the rejected publication.
    self._body_accel_time = s.accel_time
    self._body_gyro_time = s.gyro_time
    self._invalid_since = None
    return self._result(False, "body_motion_transient" if reason == "body_motion" else "observation_outlier")

  def _result(self, valid: bool, reason: str) -> GradeEstimate:
    self.estimate = GradeEstimate(self._accel, valid, self._ready, self._raw_accel,
                                  reason, self._sample_count, self._epoch)
    return self.estimate

  def _hard_invalid(self, reason: str) -> GradeEstimate:
    self._reset()
    self._invalid_since = None
    return self._result(False, reason)

  def _unavailable(self, now: float, reason: str) -> GradeEstimate:
    if self._invalid_since is None:
      self._invalid_since = now
    if not self._ready or now - self._invalid_since >= self.RESET_AFTER:
      self._reset(preserve_reference=True)
    return self._result(False, reason)

  def update(self, s: GradeInputs) -> GradeEstimate:
    if not math.isfinite(s.now):
      self._now = None
      return self._hard_invalid("invalid_time")
    if self._now is not None and s.now < self._now:
      self._now = s.now
      return self._hard_invalid("time_reversed")
    self._now = s.now

    if not all(math.isfinite(x) for x in (s.specific_force, s.pitch_rate, s.accel_time, s.gyro_time)) or not s.imu_valid:
      return self._hard_invalid("invalid_imu")
    if not all(math.isfinite(x) for x in (s.v_ego, s.a_ego, s.car_time)):
      return self._hard_invalid("invalid_car")
    if not all(math.isfinite(x) for x in (s.mount_pitch, s.pose_time)) or not s.pose_valid or abs(s.mount_pitch) > 0.5:
      return self._hard_invalid("invalid_pose")
    if s.accel_time > s.now or s.gyro_time > s.now:
      return self._hard_invalid("invalid_imu")
    if s.car_time > s.now:
      return self._hard_invalid("invalid_car")
    if s.pose_time > s.now:
      return self._hard_invalid("invalid_pose")
    accel_anchor = self._last_accel_time if self._last_accel_time is not None else self._body_accel_time
    gyro_anchor = self._last_gyro_time if self._last_gyro_time is not None else self._body_gyro_time
    if accel_anchor is not None and s.accel_time < accel_anchor:
      return self._hard_invalid("accel_reordered")
    if gyro_anchor is not None and s.gyro_time < gyro_anchor:
      return self._hard_invalid("gyro_reordered")
    if self._mount_pitch is not None and abs(s.mount_pitch - self._mount_pitch) > 0.01:
      return self._hard_invalid("calibration_changed")
    if s.pedals_pressed or s.esp_active:
      return self._hard_invalid("driver_or_esp")
    if abs(s.pitch_rate) > self.MAX_PITCH_RATE or abs(s.a_ego) > self.MAX_WHEEL_ACCEL:
      return self._body_transient(s, "body_motion")
    raw_accel = s.specific_force - s.a_ego
    self._raw_accel = raw_accel
    if abs(raw_accel) > self.MAX_OBSERVATION:
      if self._body_transient_since is not None:
        return self._body_transient(s, "observation_range")
      if self._ready:
        if self._invalid_since is None:
          self._invalid_since = s.now
        if s.now - self._invalid_since <= self.OUTLIER_BRIDGE_TIME:
          # Skip isolated impacts without learning their value or refreshing the
          # accepted sample age. Sustained bad evidence loses the reference.
          return self._result(False, "observation_outlier")
      return self._hard_invalid("observation_range")

    for age, maximum, reason in ((s.now - s.accel_time, self.IMU_MAX_AGE, "stale_accel"),
                                 (s.now - s.gyro_time, self.IMU_MAX_AGE, "stale_gyro"),
                                 (s.now - s.car_time, self.CAR_MAX_AGE, "stale_car"),
                                 (s.now - s.pose_time, self.POSE_MAX_AGE, "stale_pose")):
      if age > maximum:
        return self._unavailable(s.now, reason)
    if s.v_ego < self.MIN_SPEED:
      return self._unavailable(s.now, "low_speed")

    if self._body_transient_since is not None and self._last_accel_time is None and s.accel_time == self._body_accel_time:
      # Recovery needs new evidence after the last rejected or accepted sample.
      return self._result(False, "qualifying")

    if self._last_accel_time is not None:
      gap = s.accel_time - self._last_accel_time
      # Restart filter qualification after unseen intervals, but keep the
      # reference coordinates. Sparse publications cannot satisfy warmup.
      if gap >= self.RESET_AFTER or (not self._ready and gap > self.QUALIFY_MAX_GAP):
        self._reset(preserve_reference=True)
    if self._invalid_since is not None and s.now - self._invalid_since >= self.RESET_AFTER:
      self._reset(preserve_reference=True)
    self._invalid_since = None
    if self._mount_pitch is None:
      self._mount_pitch = s.mount_pitch
    self._last_gyro_time = s.gyro_time

    if self._last_accel_time is not None and s.accel_time == self._last_accel_time:
      # Re-publication can neither qualify nor repeatedly integrate the gyro.
      return self._result(self._ready, "valid" if self._ready else "qualifying")

    if self._last_accel_time is None:
      self._accel = raw_accel
      self._first_sample_time = s.accel_time
    else:
      dt = s.accel_time - self._last_accel_time
      # A held angular rate must not be extrapolated over an unavailable interval.
      predicted = self._accel + self.GRAVITY * s.pitch_rate * min(dt, self.IMU_MAX_AGE)
      weight = -math.expm1(-dt / self.OBSERVATION_TAU)
      self._accel = max(-self.MAX_OBSERVATION, min(predicted + weight * (raw_accel - predicted), self.MAX_OBSERVATION))
    self._last_accel_time = s.accel_time
    self._sample_count = min(self._sample_count + 1, 65535)
    if (self._first_sample_time is not None and s.accel_time - self._first_sample_time >= self.QUALIFY_TIME and
        self._sample_count >= self.QUALIFY_SAMPLES):
      self._ready = True
      self._clear_body_transient()
    return self._result(self._ready, "valid" if self._ready else "qualifying")
