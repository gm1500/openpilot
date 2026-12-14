"""Offline all-speed Sierra/Silverado candidate. No on-road selection."""
import math

from openpilot.common.pid import PIDController
from openpilot.common.realtime import DT_CTRL
from openpilot.selfdrive.controls.lib.grade_compensation import GradeCompensation
from openpilot.selfdrive.controls.lib.sierra_longcontrol import SierraLongControl


class SierraTargetRelease:
  """Fixed target roll-off compensation, independent of speed and grade."""
  RELEASE_TAU = 0.32  # s; offline candidate, not an identified actuator model
  RELEASE_MAX = 0.16  # m/s^2, and never more than the positive target

  def __init__(self, dt=DT_CTRL):
    self.dt = dt
    self.reset()

  def reset(self):
    self._filtered_target = None

  def release(self, target):
    # Only remove positive effort during target roll-off. No boost on tip-in.
    if target <= 0.0:
      self.reset()
      return 0.0
    if self._filtered_target is None:
      self._filtered_target = target
    self._filtered_target += self.dt / (self.RELEASE_TAU + self.dt) * (target - self._filtered_target)
    return min(target, self.RELEASE_MAX, max(0.0, self._filtered_target - target))


# Keep old offline notebooks importable; this helper no longer has a speed gate.
SierraHighwayDrive = SierraTargetRelease


class SierraFixedPIDController(PIDController):
  def __init__(self, k_i, rate):
    self.drive = SierraTargetRelease(dt=1.0 / rate)
    super().__init__(0.0, k_i, rate=rate)

  def reset(self):
    super().reset()
    self.feedback_enabled = False
    self.drive.reset()
    self.target_release = 0.0

  def update(self, error, error_rate=0.0, speed=0.0, feedforward=0.0, freeze_integrator=False):
    if self.feedback_enabled and all(math.isfinite(x) for x in (error, speed, feedforward)):
      self.target_release = self.drive.release(feedforward)
    else:
      self.drive.reset()
      self.target_release = 0.0

    # The unchanged error is a_target - aEgo. Apply the complete feedforward
    # before the sole stock integral's anti-windup decision, never afterwards.
    return super().update(error, error_rate=error_rate, speed=speed,
                          feedforward=feedforward - self.target_release,
                          freeze_integrator=freeze_integrator)


class SierraFixedLongControl(SierraLongControl):
  """Fixed all-speed feedforward, zero P and the original single Ki schedule.

  Target release works at every valid PID speed without a grade observation.
  The separately qualified highway grade channel uses a fixed road-load
  reference. No online parameter fitting, second integrator or trim cap.
  The parent still owns all transitions, stopping ramps and grade transfers.
  """
  # Combined specific-force and road-load intercept for this Sierra only,
  # calibrated offline with the existing 2586 kg / 0.419 m physical torque map.
  # This is not an absolute mounting pitch or a low-speed grade calibration.
  LOAD_REFERENCE = 0.30

  def __init__(self, CP):
    super().__init__(CP)
    self.pid = SierraFixedPIDController((CP.longitudinalTuning.kiBP, CP.longitudinalTuning.kiV), rate=1 / DT_CTRL)
    self.drive = self.pid.drive
    self.grade_compensation = GradeCompensation(DT_CTRL, reference_accel=self.LOAD_REFERENCE)
