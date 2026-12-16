"""Sierra grade handoff around the unchanged upstream longitudinal controller."""
import numpy as np

from openpilot.common.realtime import DT_CTRL
from openpilot.selfdrive.controls.lib.gm.grade_compensation import GradeCompensation
from openpilot.selfdrive.controls.lib.longcontrol import LongControl, LongCtrlState, long_control_state_trans


class GradeLongControl(LongControl):
  def __init__(self, CP):
    self.grade_compensation = GradeCompensation(DT_CTRL)
    self.grade_accel = 0.0
    self.grade_integral_transfer = 0.0
    super().__init__(CP)

  def reset(self):
    super().reset()
    self.grade_compensation.reset()
    self.grade_accel = 0.0
    self.grade_integral_transfer = 0.0

  def update(self, active, CS, a_target, should_stop, accel_limits, *,
             grade_enabled=False, grade_valid=False, grade_accel=0.0, grade_epoch=0, grade_retain_on_loss=False):
    # Consult the upstream transition function without changing its state. The
    # parent owns every state transition, stopping ramp, PID update and limit.
    next_state = long_control_state_trans(active, self.long_control_state, should_stop,
                                          CS.brakePressed, CS.cruiseState.standstill)
    if next_state != LongCtrlState.pid:
      return super().update(active, CS, a_target, should_stop, accel_limits)

    # Apply only the known force handoff before the unchanged PID calculation.
    # The parent sets these same limits; establish them now for transfer clipping.
    self.pid.neg_limit, self.pid.pos_limit = accel_limits
    grade = self.grade_compensation.update(enabled=grade_enabled, available=grade_valid, accel=grade_accel,
                                           speed=CS.vEgo, epoch=grade_epoch,
                                           engaging=self.long_control_state != LongCtrlState.pid,
                                           retain_on_loss=grade_retain_on_loss)
    self.grade_accel = grade.accel
    integral_before_handoff = self.pid.i
    if grade.integral_transfer:
      self.pid.i = np.clip(self.pid.i - grade.integral_transfer, self.pid.neg_limit, self.pid.pos_limit)
    integral_after_handoff = self.pid.i

    output_accel = super().update(active, CS, a_target, should_stop, accel_limits)
    self.grade_integral_transfer = float(integral_before_handoff - integral_after_handoff)
    self.grade_compensation.feedback_integral(self.grade_integral_transfer, self.pid.i - integral_after_handoff)
    return output_accel
