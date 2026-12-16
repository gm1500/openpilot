"""Bounded Sierra acceleration feedback around the stock longitudinal controller."""
import math

from opendbc.car.structs import car
from openpilot.common.pid import PIDController
from openpilot.common.realtime import DT_CTRL
from openpilot.selfdrive.controls.lib.gm.grade_longcontrol import GradeLongControl


class SierraPIDController(PIDController):
  KP = 0.25
  MAX_P = 0.2  # m/s^2; feedback corrects tracking without changing the planner target
  P_FILTER_TAU = 0.2  # seconds; suppress wheel-acceleration noise before torque allocation
  MIN_SPEED = 5.0
  FULL_SPEED = 10.0

  def __init__(self, k_i, rate):
    dt = 1.0 / rate
    self._p_alpha = dt / (self.P_FILTER_TAU + dt)
    super().__init__(0.0, k_i, rate=rate)

  def reset(self):
    super().reset()
    self.feedback_enabled = False
    self._filtered_p = 0.0

  def update(self, error, error_rate=0.0, speed=0.0, feedforward=0.0, freeze_integrator=False):
    proportional = 0.0
    if (self.feedback_enabled and all(math.isfinite(x) for x in (error, speed, feedforward))
        and speed > self.MIN_SPEED):
      clipped_p = max(-self.MAX_P, min(self.KP * error, self.MAX_P))
      self._filtered_p += self._p_alpha * (clipped_p - self._filtered_p)
      speed_weight = max(0.0, min((speed - self.MIN_SPEED) / (self.FULL_SPEED - self.MIN_SPEED), 1.0))
      proportional = speed_weight * self._filtered_p
    else:
      # Drop stale acceleration feedback immediately at a gate or launch speed.
      self._filtered_p = 0.0

    # Let the stock integrator's anti-windup see the entire requested output.
    # Restore the P/F telemetry split afterwards; the output and single I state
    # remain the ones calculated by the stock PID and used by the grade handoff.
    output = super().update(error, error_rate=error_rate, speed=speed, feedforward=feedforward + proportional,
                            freeze_integrator=freeze_integrator)
    self.p = proportional
    self.f = feedforward
    return output


class SierraLongControl(GradeLongControl):
  def __init__(self, CP):
    super().__init__(CP)
    self.pid = SierraPIDController((CP.longitudinalTuning.kiBP, CP.longitudinalTuning.kiV), rate=1 / DT_CTRL)

  def update(self, active, CS, a_target, should_stop, accel_limits, **grade_options):
    self.pid.feedback_enabled = (active and CS.canValid and not CS.vehicleSensorsInvalid and not CS.espActive and
                                 not CS.gasPressed and not CS.brakePressed and
                                 CS.gearShifter == car.CarState.GearShifter.drive and
                                 all(math.isfinite(x) for x in (CS.vEgo, CS.aEgo, a_target)))
    # The parent owns the state machine, stopping ramp, resets and grade credit.
    return super().update(active, CS, a_target, should_stop, accel_limits, **grade_options)
