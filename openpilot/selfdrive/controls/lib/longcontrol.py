import numpy as np
from opendbc.car.structs import car
from openpilot.common.realtime import DT_CTRL
from openpilot.selfdrive.controls.lib.drive_helpers import CONTROL_N
from openpilot.selfdrive.controls.lib.grade_compensation import GradeCompensation
from openpilot.common.pid import PIDController
from openpilot.selfdrive.modeld.constants import ModelConstants

CONTROL_N_T_IDX = ModelConstants.T_IDXS[:CONTROL_N]

LongCtrlState = car.CarControl.Actuators.LongControlState


def long_control_state_trans(active, long_control_state, should_stop, brake_pressed, cruise_standstill):
  starting_condition = (not should_stop and
                        not cruise_standstill and
                        not brake_pressed)

  if not active:
    long_control_state = LongCtrlState.off

  else:
    if long_control_state == LongCtrlState.off:
      if not starting_condition:
        long_control_state = LongCtrlState.stopping
      else:
        long_control_state = LongCtrlState.pid

    elif long_control_state == LongCtrlState.stopping:
      if starting_condition:
        long_control_state = LongCtrlState.pid

    elif long_control_state == LongCtrlState.pid:
      if should_stop:
        long_control_state = LongCtrlState.stopping

  return long_control_state

class LongControl:
  def __init__(self, CP):
    self.CP = CP
    self.long_control_state = LongCtrlState.off
    self.pid = PIDController(0.0, (CP.longitudinalTuning.kiBP, CP.longitudinalTuning.kiV),
                             rate=1 / DT_CTRL)
    self.last_output_accel = 0.0
    self.grade_compensation = GradeCompensation(DT_CTRL)
    self.grade_accel = 0.0
    self.grade_integral_transfer = 0.0

  def reset(self):
    self.pid.reset()
    self.grade_compensation.reset()
    self.grade_accel = 0.0
    self.grade_integral_transfer = 0.0

  def update(self, active, CS, a_target, should_stop, accel_limits, *,
             grade_enabled=False, grade_valid=False, grade_accel=0.0, grade_retain_on_loss=False):
    """Update longitudinal control. This updates the state machine and runs a PID loop"""
    self.pid.neg_limit = accel_limits[0]
    self.pid.pos_limit = accel_limits[1]

    previous_state = self.long_control_state
    self.long_control_state = long_control_state_trans(active, self.long_control_state, should_stop,
                                                       CS.brakePressed, CS.cruiseState.standstill)
    if self.long_control_state == LongCtrlState.off:
      self.reset()
      output_accel = 0.

    elif self.long_control_state == LongCtrlState.stopping:
      output_accel = self.last_output_accel
      if output_accel > self.CP.stopAccel:
        output_accel = min(output_accel, 0.0)
        # TODO: can we just go straight to stopAccel?
        output_accel -= 1.0 * DT_CTRL  # m/s^2/s while trying to stop
      self.reset()

    else:  # LongCtrlState.pid
      grade = self.grade_compensation.update(enabled=grade_enabled, available=grade_valid, accel=grade_accel,
                                             speed=CS.vEgo, engaging=previous_state != LongCtrlState.pid,
                                             retain_on_loss=grade_retain_on_loss)
      self.grade_accel = grade.accel
      self.grade_integral_transfer = grade.integral_transfer
      integral_before_handoff = self.pid.i
      if grade.integral_transfer:
        # Preserve total requested force through availability changes. Do not
        # transfer normal terrain changes or alter the desired acceleration.
        self.pid.i = np.clip(self.pid.i - grade.integral_transfer, self.pid.neg_limit, self.pid.pos_limit)
      integral_after_handoff = self.pid.i
      error = a_target - CS.aEgo
      output_accel = self.pid.update(error, speed=CS.vEgo,
                                     feedforward=a_target)
      self.grade_integral_transfer = float(integral_before_handoff - integral_after_handoff)
      self.grade_compensation.feedback_integral(self.grade_integral_transfer, self.pid.i - integral_after_handoff)

    self.last_output_accel = np.clip(output_accel, accel_limits[0], accel_limits[1])
    return self.last_output_accel
