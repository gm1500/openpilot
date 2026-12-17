"""Keep the historical 0.33 comparison separate from live Sierra commands."""
import math

from openpilot.selfdrive.controls.lib.grade_compensation import GradeCompensation
from openpilot.selfdrive.controls.lib.grade_control import matches_sierra_profile
from openpilot.selfdrive.controls.lib.grade_estimator import GradeEstimate


class SierraGradeShadow:
  REFERENCE = 0.33  # m/s^2, specific to the evaluated truck and mount

  def __init__(self, dt: float):
    self._comp = GradeCompensation(dt, reference=self.REFERENCE)

  def publish(self, out, estimate: GradeEstimate, *, speed: float, active: bool, calibration, source) -> None:
    """Write only shadow fields on a fresh controlsState.gradeCompensation message."""
    out.shadowProfileValid = matches_sierra_profile(calibration, source)
    comp = self._comp
    if comp.epoch != estimate.epoch:
      comp.reset()

    available = estimate.valid and estimate.ready and speed >= comp.MIN_SPEED
    if (not active or not out.shadowProfileValid or not math.isfinite(speed) or
        not math.isfinite(estimate.accel) or abs(estimate.accel) > comp.MAX_OBSERVATION or
        (not available and not estimate.retain_on_loss)):
      comp.reset()
      return

    # Keep the private limiter running through trusted gaps. Its integral
    # bookkeeping assumes an unclipped transfer and never accesses the PID.
    cmd = comp.update(enabled=True, available=available, accel=estimate.accel,
                      speed=speed, epoch=estimate.epoch, retain_on_loss=estimate.retain_on_loss)
    comp.feedback_integral(cmd.integral_transfer)
    if comp.filtered_accel is not None:
      out.shadowReferenceAccel = self.REFERENCE
      out.shadowFilteredAccel = float(comp.filtered_accel)
      out.shadowAccel = float(cmd.accel)
      out.shadowValid = True
