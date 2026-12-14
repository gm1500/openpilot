import math
from dataclasses import dataclass


@dataclass(frozen=True)
class GradeCommand:
  accel: float = 0.0
  integral_transfer: float = 0.0


class GradeCompensation:
  """Compensate changes in gravity load, with an explicit per-epoch reference.

  By default the observation's unknown sensor/body offset is captured at
  acquisition, making the initial correction zero. An offline-calibrated caller
  may instead supply a fixed reference. Neither reference follows later hills.
  Both modes retain the same qualification, slew and integral handoff rules.
  """
  MIN_SPEED = 25.0
  MAX_ACCEL = 0.5
  MAX_OBSERVATION = 2.0
  SLEW_RATE = 0.1
  BLEND_TIME = 5.0

  def __init__(self, dt: float, reference_accel: float | None = None):
    if reference_accel is not None and not math.isfinite(reference_accel):
      raise ValueError("fixed grade reference must be finite")
    self.dt = dt
    self.reference_accel = reference_accel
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
      # Epoch changes invalidate the observation reference. Withdraw the
      # feature-owned force before recapturing; never adopt it as baseline I.
      self._reject_reference()
    self.epoch = epoch
    # A later trusted gap must not preserve credit rejected by an earlier fault,
    # including while the hard speed gate prevents feedforward from running.
    retain_on_loss = retain_on_loss and not self._resetting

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
      self.reference = accel if self.reference_accel is None else self.reference_accel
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

