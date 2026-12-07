import math
from dataclasses import dataclass


@dataclass(frozen=True)
class GradeCommand:
  accel: float = 0.0
  integral_transfer: float = 0.0


class GradeCompensation:
  """Compensate changes in gravity load, with an explicit per-epoch reference.

  The observation includes an unknown constant sensor/body offset. Capturing it
  at acquisition makes the initial correction zero: existing baseline and hill
  load in the integral are preserved. The reference never follows later hills.
  """
  MIN_SPEED = 25.0
  MAX_ACCEL = 0.5
  MAX_OBSERVATION = 2.0
  SLEW_RATE = 0.1
  BLEND_TIME = 5.0

  def __init__(self, dt: float):
    self.dt = dt
    self.reset()

  def reset(self):
    self.epoch: int | None = None
    self.reference: float | None = None
    self.relative_accel = 0.0
    self.weight = 0.0
    self.estimate = 0.0
    self.applied = 0.0
    self.integral_credit = 0.0
    self._requested_transfer = 0.0
    self._track_transfer = True
    self._resetting = False

  @staticmethod
  def _limit(value: float, step: float) -> float:
    return max(-step, min(value, step))

  def _command(self, accel: float, transfer: float, *, track_transfer: bool = True) -> GradeCommand:
    self.applied = accel
    if track_transfer:
      self.integral_credit -= transfer
    self._requested_transfer = transfer
    self._track_transfer = track_transfer
    return GradeCommand(accel, transfer)

  def feedback_integral(self, actual_transfer: float, integrator_delta: float = 0.0):
    """Reconcile clipping and feedback which already removed transferred force."""
    if self._track_transfer:
      self.integral_credit += self._requested_transfer - actual_transfer
    self._requested_transfer = 0.0
    if self.integral_credit * integrator_delta < 0:
      self.integral_credit += self._limit(integrator_delta, abs(self.integral_credit))

  def _reject_reference(self):
    self.reference = None
    self.relative_accel = 0.0
    self.weight = 0.0
    self._resetting = abs(self.applied) > 1e-12 or abs(self.integral_credit) > 1e-12

  def update(self, *, enabled: bool, available: bool, accel: float, speed: float,
             epoch: int = 0, engaging: bool = False, retain_on_loss: bool = False) -> GradeCommand:
    if engaging:
      self.reset()
    budget = self.SLEW_RATE * self.dt
    if self.epoch is not None and epoch != self.epoch:
      self._reject_reference()
      self.epoch = epoch
      if retain_on_loss:
        # A long trusted outage establishes a new observation baseline. Preserve
        # known prior force in I; it must NOT be repaid against the new zero delta.
        # Transfer clipping is a real actuator limit, not a recoverable credit.
        self.integral_credit = 0.0
        self._resetting = False
        return self._command(0.0, -self.applied, track_transfer=False)
    self.epoch = epoch

    allowed = enabled and math.isfinite(speed) and speed >= self.MIN_SPEED
    if not allowed:
      self.weight = 0.0
      if not retain_on_loss:
        self._reject_reference()
      # Match the actuator's hard speed/enable gate on this exact frame.
      transfer = -self.applied if retain_on_loss else self._limit(self.integral_credit, budget)
      return self._command(0.0, transfer)

    observation_valid = math.isfinite(accel) and abs(accel) <= self.MAX_OBSERVATION
    if available and not observation_valid:
      retain_on_loss = False
      self._reject_reference()
    available = available and observation_valid
    if self._resetting:
      # Rejected force is withdrawn before a new baseline can make it look valid.
      if abs(self.applied) <= 1e-12 and abs(self.integral_credit) <= 1e-12:
        self.applied = self.integral_credit = 0.0
        self._resetting = False
      else:
        available = False
        retain_on_loss = False
    if available and self.reference is None:
      self.reference = accel
      self.estimate = 0.0
      self.weight = 0.0
    if available:
      # Bound only the change after reference subtraction, not the biased input.
      self.relative_accel = self._limit(accel - self.reference, self.MAX_ACCEL)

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
