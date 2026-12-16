"""Silverado/Sierra integration around LongControl and the stock planner."""
import time

from opendbc.car.gm.values import CAR
from opendbc.car.structs import car
from openpilot.common.swaglog import cloudlog
from openpilot.selfdrive.controls.lib.gm.grade_control import GradeControl
from openpilot.selfdrive.controls.lib.gm.grade_estimator import GradeEstimate
from openpilot.selfdrive.controls.lib.gm.sierra_longcontrol import SierraLongControl
from openpilot.selfdrive.controls.lib.gm.telemetry import SierraTelemetry


class SierraControls:
  services = ['accelerometer']

  @classmethod
  def create(cls, CP, params):
    if CP.carFingerprint == CAR.CHEVROLET_SILVERADO and CP.openpilotLongitudinalControl:
      return cls(CP, params.get_bool("SierraGradeCompensation"))
    return None

  def __init__(self, CP, enabled: bool):
    self.enabled = enabled
    self.controller = SierraLongControl(CP)
    self.grade = GradeControl()
    self.estimate = GradeEstimate()
    self.telemetry: SierraTelemetry | None = None
    try:
      self.telemetry = SierraTelemetry()
    except Exception:
      cloudlog.exception("Sierra diagnostics unavailable")

  def update(self, CC, sm, pose, calibration_valid, limits):
    CS, plan = sm['carState'], sm['longitudinalPlan']
    self.estimate = self.grade.update(sm, pose, calibration_valid, time.monotonic(), CS)
    allowed = (self.enabled and CS.canValid and not CS.vehicleSensorsInvalid and not CS.espActive and
               not CS.gasPressed and not CS.brakePressed and CS.gearShifter == car.CarState.GearShifter.drive)
    CC.actuators.accel = float(self.controller.update(
      CC.longActive, CS, plan.aTarget, plan.shouldStop, limits, grade_enabled=allowed,
      grade_valid=self.estimate.valid, grade_accel=self.estimate.accel, grade_epoch=self.estimate.epoch,
      grade_retain_on_loss=self.estimate.retain_on_loss))
    CC.actuators.longControlState = self.controller.long_control_state
    CC.gradeCompensation.accel = float(self.controller.grade_accel)
    CC.gradeCompensation.valid = allowed and CC.longActive and self.controller.long_control_state == car.CarControl.Actuators.LongControlState.pid

  def publish(self, sm, CC, stamp: int):
    if self.telemetry is None:
      return
    try:
      self.telemetry.publish(sm, CC.as_reader(), stamp, self.estimate, self.enabled,
                             self.controller.grade_compensation.reference, float(self.controller.grade_integral_transfer))
    except Exception:
      # Log once. The normal controlsState and carControl have already been sent.
      self.telemetry = None
      cloudlog.exception("Disabling Sierra diagnostics")
