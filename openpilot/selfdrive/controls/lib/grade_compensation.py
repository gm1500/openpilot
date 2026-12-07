import math
from dataclasses import dataclass


@dataclass(frozen=True)
class GradeCommand:
  accel: float = 0.0
  integral_transfer: float = 0.0


class GradeCompensation:
  """Blend grade force; preserve only load actually handed to the integral.

  Initial I cannot be partitioned into baseline and hill load, so initial grade
  availability ramps in without modifying it. A trusted outage can temporarily
  move known grade force into I; recovery repays that old credit, not the new
  terrain estimate. Rejected estimates withdraw both feedforward and credit.
  """
  MIN_SPEED = 25.0
  MAX_ACCEL = 0.5
  SLEW_RATE = 0.1
  BLEND_TIME = 5.0

  def __init__(self, dt: float):
    self.dt = dt
    self.reset()

  def reset(self):
    self.weight = 0.0
    self.estimate = 0.0
    self.applied = 0.0
    self.integral_credit = 0.0
    self._requested_transfer = 0.0

  @staticmethod
  def _limit(value: float, step: float) -> float:
    return max(-step, min(value, step))

  def _command(self, accel: float, transfer: float) -> GradeCommand:
    self.applied = accel
    self.integral_credit -= transfer
    self._requested_transfer = transfer
    return GradeCommand(accel, transfer)

  def feedback_integral(self, actual_transfer: float, integrator_delta: float = 0.0):
    """Reconcile clipped I transfers and ordinary feedback that paid off credit."""
    self.integral_credit += self._requested_transfer - actual_transfer
    self._requested_transfer = 0.0
    if self.integral_credit * integrator_delta < 0:
      self.integral_credit += self._limit(integrator_delta, abs(self.integral_credit))

  def update(self, *, enabled: bool, available: bool, accel: float, speed: float,
             engaging: bool = False, retain_on_loss: bool = True) -> GradeCommand:
    if engaging:
      self.reset()
    budget = self.SLEW_RATE * self.dt
    allowed = enabled and math.isfinite(speed) and speed >= self.MIN_SPEED
    if not allowed:
      # Match the actuator's hard speed/enable gate on this exact frame.
      # Keep known credit until recovery or LoC reset; do not erase its history.
      self.weight = 0.0
      transfer = -self.applied if retain_on_loss else self._limit(self.integral_credit, budget)
      return self._command(0.0, transfer)

    if available and (not math.isfinite(accel) or abs(accel) > self.MAX_ACCEL):
      retain_on_loss = False
    available = available and math.isfinite(accel) and abs(accel) <= self.MAX_ACCEL
    previous_weight = self.weight
    if available:
      # Limit terrain-driven changes independently of availability blending.
      if previous_weight == 0.0:
        self.estimate = accel
      else:
        self.estimate += self._limit(accel - self.estimate, budget)
      self.weight = min(1.0, self.weight + self.dt / self.BLEND_TIME)
    else:
      # Freeze the last trusted estimate while its contribution is withdrawn.
      self.weight = max(0.0, self.weight - self.dt / self.BLEND_TIME)

    change = self._limit(self.weight * self.estimate - self.applied, budget)
    if not available and retain_on_loss:
      # Transfer exactly the force being removed, subject to actual I clipping.
      transfer = change
    else:
      # Repay only the old transferred load. For unchanged terrain, proportional
      # repayment preserves total force; changed terrain reaches the actuator.
      fraction = ((self.weight - previous_weight) / (1.0 - previous_weight)
                  if available and previous_weight < 1.0 else 1.0)
      requested = self.integral_credit * fraction
      transfer = self._limit(requested, budget)
      # Bound the total force change (FF minus transfer), including hard rejection
      # following a partial trusted fade. Hard speed/enable gates are handled above.
      transfer = max(change - budget, min(transfer, change + budget))
    return self._command(self.applied + change, transfer)
