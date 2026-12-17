import math
from dataclasses import dataclass


@dataclass(frozen=True)
class GradeCommand:
  accel: float = 0.0
  integral_transfer: float = 0.0


class GradeCompensation:
  """Compensate hill load relative to the fixed Sierra sensor/mount offset."""
  REFERENCE = 0.32  # m/s^2
  FILTER_TAU = 0.5  # seconds, applied to the qualified estimator output
  MIN_SPEED = 25.0
  MAX_ACCEL = 0.5
  MAX_OBSERVATION = 2.0
  SLEW_RATE = 0.1
  BLEND_TIME = 5.0

  def __init__(self, dt: float, *, reference: float = REFERENCE):
    self.dt = dt
    self._reference = reference
    self._alpha = dt / (self.FILTER_TAU + dt)
    self.reset()

  @property
  def reference(self) -> float:
    return self._reference

  def reset(self):
    self.epoch: int | None = None
    self.filtered_accel: float | None = None
    self.relative_accel = 0.0
    self.weight = 0.0
    self.estimate = 0.0
    self.applied = 0.0
    self.integral_credit = 0.0
    self._requested_transfer = 0.0
    self._resetting = False

  @staticmethod
  def _limit(value: float, step: float) -> float:
    return max(-step, min(value, step))

  def _command(self, accel: float, transfer: float) -> GradeCommand:
    self.applied = accel
    self.integral_credit -= transfer
    self._requested_transfer = transfer
    return GradeCommand(accel, transfer)

  def feedback_integral(self, actual_transfer: float, integrator_delta: float = 0.0):
    """Reconcile clipping and feedback which already removed transferred force."""
    self.integral_credit += self._requested_transfer - actual_transfer
    self._requested_transfer = 0.0
    if self.integral_credit * integrator_delta < 0:
      self.integral_credit += self._limit(integrator_delta, abs(self.integral_credit))

  def _reject_estimate(self):
    self.filtered_accel = None
    self.relative_accel = 0.0
    self.estimate = 0.0
    self.weight = 0.0
    self._resetting = abs(self.applied) > 1e-12 or abs(self.integral_credit) > 1e-12

  def update(self, *, enabled: bool, available: bool, accel: float, speed: float,
             epoch: int = 0, engaging: bool = False, retain_on_loss: bool = False) -> GradeCommand:
    if engaging:
      self.reset()
    budget = self.SLEW_RATE * self.dt
    if self.epoch is not None and epoch != self.epoch:
      # Withdraw only the rejected force. A new epoch never re-zeros the hill.
      self._reject_estimate()
    self.epoch = epoch
    # A later trusted gap must not preserve credit rejected by an earlier fault,
    # including while the hard speed gate prevents feedforward from running.
    retain_on_loss = retain_on_loss and not self._resetting

    allowed = enabled and math.isfinite(speed) and speed >= self.MIN_SPEED
    if not allowed:
      self.filtered_accel = None
      self.weight = 0.0
      if not retain_on_loss:
        self._reject_estimate()
      # Match the actuator's hard speed/enable gate on this exact frame.
      transfer = -self.applied if retain_on_loss else self._limit(self.integral_credit, budget)
      return self._command(0.0, transfer)

    observation_valid = math.isfinite(accel) and abs(accel) <= self.MAX_OBSERVATION
    if available and not observation_valid:
      retain_on_loss = False
      self._reject_estimate()
    available = available and observation_valid
    if self._resetting:
      # Drain rejected force before blending in a new estimate.
      if abs(self.applied) <= 1e-12 and abs(self.integral_credit) <= 1e-12:
        self.applied = self.integral_credit = 0.0
        self._resetting = False
      else:
        available = False
        retain_on_loss = False
    if available:
      # Seed the filter from the observation, never the reference from the hill.
      if self.filtered_accel is None:
        self.filtered_accel = accel
      else:
        self.filtered_accel += self._alpha * (accel - self.filtered_accel)
      self.relative_accel = self._limit(self.filtered_accel - self.reference, self.MAX_ACCEL)
    else:
      self.filtered_accel = None

    previous_weight = self.weight
    if available:
      self.estimate += self._limit(self.relative_accel - self.estimate, budget)
      self.weight = min(1.0, self.weight + self.dt / self.BLEND_TIME)
    else:
      self.weight = max(0.0, self.weight - self.dt / self.BLEND_TIME)

    change = self._limit(self.weight * self.estimate - self.applied, budget)
    if not available and retain_on_loss:
      transfer = change
    else:
      fraction = ((self.weight - previous_weight) / (1.0 - previous_weight)
                  if available and previous_weight < 1.0 else 1.0)
      transfer = self._limit(self.integral_credit * fraction, budget)
      # Bound the net force change, including rejection after a partial handoff.
      transfer = max(change - budget, min(transfer, change + budget))
    return self._command(self.applied + change, transfer)
