"""Offline Sierra/Silverado cruise candidate. No on-road selection."""
import math

from openpilot.common.realtime import DT_CTRL
from openpilot.selfdrive.controls.lib.grade_compensation import GradeCompensation
from openpilot.selfdrive.controls.lib.longcontrol import LongCtrlState
from openpilot.selfdrive.controls.lib.sierra_longcontrol import SierraLongControl


class SierraHighwayDrive:
  # Combined specific-force and road-load intercept for this Sierra only.
  # Offline medians from 118 and 12e, given the current 2586 kg / 0.419 m map.
  LOAD_REFERENCE = 0.30
  TRIM_MAX = 0.06  # m/s^2, about 65 Nm on the test truck
  RELEASE_TAU = 0.32  # s
  RELEASE_MAX = 0.16  # m/s^2, and never more than the positive target
  DECEL_START = -0.05  # m/s^2, start returning control to the original decel path
  DECEL_END = -0.15  # m/s^2
  SPEED_BLEND = 2.0  # m/s above grade qualification

  def __init__(self):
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
    self._filtered_target += DT_CTRL / (self.RELEASE_TAU + DT_CTRL) * (target - self._filtered_target)
    return min(target, self.RELEASE_MAX, max(0.0, self._filtered_target - target))

  def calculate(self, speed, target, grade, reference, weight):
    """Return the blend weight, release and fixed grade for this command."""
    cut = self.release(target)
    # Undo the acquisition offset on the already qualified, slew-limited
    # observation. Use the same blend on loss so grade credit is paid once.
    fixed = grade + weight * (reference - self.LOAD_REFERENCE)
    fixed = min(GradeCompensation.MAX_ACCEL, max(-GradeCompensation.MAX_ACCEL, fixed))
    # Blend on the planner target. Using wheel error or PID output for this
    # decision turns the measured acceleration noise into a torque step.
    demand_weight = (target - self.DECEL_END) / (self.DECEL_START - self.DECEL_END)
    speed_weight = (speed - GradeCompensation.MIN_SPEED) / self.SPEED_BLEND
    blend = weight * max(0.0, min(1.0, speed_weight, demand_weight))
    return blend, cut, fixed


class SierraFixedLongControl(SierraLongControl):
  """Keep the production command available for city, deceleration and fallback.

  The highway trim uses the same Ki increment, limited separately. The blend
  selects between integral contributions and never adds the two together.
  """

  def __init__(self, CP):
    self.drive = SierraHighwayDrive()
    self._base_output = 0.0
    self._base_i = self.trim = 0.0
    super().__init__(CP)

  def reset(self):
    super().reset()
    self.drive.reset()
    self._base_output = self._base_i = self.trim = 0.0

  def update(self, active, CS, a_target, should_stop, accel_limits, **grade_options):
    # Stopping uses the unmodified previous parent command for its first ramp.
    self.last_output_accel = self._base_output
    self.pid.i = self._base_i
    previous_residual = self._base_i - self.grade_compensation.integral_credit
    base = super().update(active, CS, a_target, should_stop, accel_limits, **grade_options)
    self._base_output = base
    self._base_i = self.pid.i
    grade = self.grade_compensation
    if (self.long_control_state != LongCtrlState.pid or not self.pid.feedback_enabled or
        grade.reference is None or grade.weight <= 0.0 or not math.isfinite(self.pid.i) or
        not self.pid.neg_limit < base < self.pid.pos_limit):
      self.drive.reset()
      self.trim = 0.0
      return base

    w, cut, fixed = self.drive.calculate(CS.vEgo, a_target, self.grade_accel, grade.reference, grade.weight)
    # Credit moving between the grade channel and the PID is existing force.
    # Exclude it from the anti-windup trim and return it exactly once.
    residual = self._base_i - grade.integral_credit
    self.trim = max(-self.drive.TRIM_MAX, min(self.drive.TRIM_MAX, self.trim + (residual - previous_residual)))
    fixed_i = self.trim + grade.integral_credit
    requested = a_target - cut + fixed_i
    if w <= 0.0 or not self.pid.neg_limit < requested < self.pid.pos_limit:
      return base

    # At full weight, drive = target - release + Ki trim + fixed road load.
    # Never integrate the calibrated feedforward or the release as an error.
    self.grade_accel += w * (fixed - self.grade_accel)
    self.pid.p *= 1.0 - w
    self.pid.i += w * (fixed_i - self._base_i)
    self.pid.f = a_target - w * cut
    self.last_output_accel = self.pid.control = base + w * (requested - base)
    return self.last_output_accel
