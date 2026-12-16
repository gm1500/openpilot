"""Log a fixed-reference hill correction alongside the live Sierra controller."""
import math
from dataclasses import dataclass

from openpilot.cereal import log
from openpilot.selfdrive.controls.lib.gm.grade_compensation import GradeCompensation
from openpilot.selfdrive.controls.lib.gm.grade_estimator import GradeEstimate


@dataclass
class ShadowSample:
  shadowProfileValid: bool = False
  shadowValid: bool = False
  shadowReferenceAccel: float = 0.0
  shadowFilteredAccel: float = 0.0
  shadowAccel: float = 0.0


class SierraGradeShadow:
  REFERENCE = 0.33  # m/s^2, specific to the evaluated truck and mount
  FILTER_TAU = 0.5  # seconds
  MOUNT_RPY = (-0.0024, 0.1425, -0.0120)  # radians
  MOUNT_TOLERANCE = 0.005

  def __init__(self, dt: float):
    self._alpha = dt / (self.FILTER_TAU + dt)
    self._filtered: float | None = None
    self._comp = GradeCompensation(dt)

  @classmethod
  def _matches_profile(cls, calibration, source) -> bool:
    rpy = calibration.rpyCalib
    return (source == log.SensorEventData.SensorSource.lsm6ds3trc and
            calibration.calStatus == log.ExtrinsicsCalibration.Status.calibrated and len(rpy) == 3 and
            all(abs(x - anchor) <= cls.MOUNT_TOLERANCE for x, anchor in zip(rpy, cls.MOUNT_RPY, strict=True)))

  def publish(self, out: ShadowSample, estimate: GradeEstimate, *, speed: float, active: bool, calibration, source) -> None:
    """Fill one fresh diagnostic sample for the IMU comparison."""
    out.shadowProfileValid = self._matches_profile(calibration, source)
    comp = self._comp
    if comp.epoch != estimate.epoch:
      self._filtered = None
      comp.reset()

    available = estimate.valid and estimate.ready and speed >= comp.MIN_SPEED
    if (not active or not out.shadowProfileValid or not math.isfinite(speed) or
        not math.isfinite(estimate.accel) or abs(estimate.accel) > comp.MAX_OBSERVATION or
        (not available and not estimate.retain_on_loss)):
      self._filtered = None
      comp.reset()
      return

    if available:
      if self._filtered is None:
        self._filtered = estimate.accel
      else:
        self._filtered += self._alpha * (estimate.accel - self._filtered)
      # Never capture the first hill as the reference in this comparison.
      comp.reference = self.REFERENCE
    else:
      self._filtered = None

    # Keep the private limiter running through trusted gaps. Its integral
    # bookkeeping assumes an unclipped transfer and never accesses the PID.
    cmd = comp.update(enabled=True, available=available, accel=self._filtered or 0.0,
                      speed=speed, epoch=estimate.epoch, retain_on_loss=estimate.retain_on_loss)
    comp.feedback_integral(cmd.integral_transfer)
    if self._filtered is not None:
      out.shadowReferenceAccel = self.REFERENCE
      out.shadowFilteredAccel = float(self._filtered)
      out.shadowAccel = float(cmd.accel)
      out.shadowValid = True
