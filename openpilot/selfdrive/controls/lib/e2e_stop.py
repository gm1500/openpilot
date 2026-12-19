"""Constrain a qualified model stop without changing real-lead following policy."""
import math
from collections import deque

from openpilot.selfdrive.controls.lib.model_intent import model_intent
from openpilot.selfdrive.controls.lib.lead_stop import lead_covers_stop, lead_blocks_stop
from openpilot.selfdrive.controls.lib.stop_horizon import MAX_MODEL_AGE, StopHorizon
from openpilot.selfdrive.modeld.constants import ModelConstants

TARGET_FILTER_TIME = .2
MAX_STOP_DISTANCE = 150.
STOP_WITHDRAWAL_TIME = 2.
STOP_WITHDRAWAL_BRAKE = -.2
STOP_WITHDRAWAL_SPEED = 1.5
STOP_WITHDRAWAL_DISTANCE = 3.
RELOCATE_TIME = .5
RELOCATE_SPREAD = 3.
RELOCATE_TRIGGER = 3.
RELOCATE_RATE = 8.  # maximum change in the road-fixed target position, m/s
RELOCATE_MIN_SPEED = 2.


def supports_recent_stop(model, intent, v_ego, distance):
  """Require a sustained near-stop at the held position while braking."""
  acceleration = getattr(getattr(model, 'action', None), 'desiredAcceleration', math.nan)
  if not math.isfinite(acceleration) or acceleration > STOP_WITHDRAWAL_BRAKE:
    return False
  times = ModelConstants.T_IDXS
  speeds, arc = intent.speeds, intent.arc
  speed_limit = min(STOP_WITHDRAWAL_SPEED, .35 * speeds[0])
  tolerance = max(STOP_WITHDRAWAL_DISTANCE, .5 * max(0., v_ego))
  for i in range(1, len(times) - 1):
    end = next((j for j in range(i + 1, len(times)) if times[j] - times[i] >= .75), None)
    if (end is not None and max(speeds[i:end + 1]) <= speed_limit and
        distance - tolerance <= arc[i] and arc[end] <= distance + tolerance):
      return True
  return False


def departing(intent, v_ego, e2e_accel, e2e_stop):
  """A launch can start with a near-zero prefix that still satisfies model_intent."""
  if e2e_stop or v_ego >= .5 or e2e_accel <= .1:
    return False
  # Require a sustained moving trajectory, not just one positive action sample.
  speeds = [v for t, v in zip(ModelConstants.T_IDXS, intent.speeds, strict=True)
            if 2. <= t <= 4.]
  return bool(speeds) and min(speeds) > .5


class E2EStopTarget:
  def __init__(self):
    self.horizon = StopHorizon()
    self.reset()

  def reset(self):
    self.horizon.reset()
    self._clear_target()

  def _clear_target(self):
    self.requested = self.active = self.holding = False
    self.approaching = False
    self.approach_distance = -1.
    self.distance = self.model_distance = -1.
    self.filtered_distance = -1.
    self.timestamp = self.update_time = self.speed = None
    self.last_stop_observation = None
    self.travel = 0.
    self.observations = deque()
    self.relocating = False

  @property
  def virtual_distance(self) -> float | None:
    """Both stages constrain the MPC. Never reuse a UI-smoothed or held position."""
    if self.active:
      return self.distance
    return self.approach_distance if self.approaching else None

  def _drop_position(self):
    self.active = self.approaching = False
    self.distance = self.filtered_distance = self.approach_distance = -1.
    self.last_stop_observation = None
    self.observations.clear()
    self.relocating = False

  def _observe_position(self, observed, model_time, speed, e2e_stop):
    """Confirm a revised stop location, rejecting an endpoint that follows ego."""
    if speed < RELOCATE_MIN_SPEED or e2e_stop or self.holding:
      self.observations.clear()
      self.relocating = False
      return False
    self.observations.append((model_time, self.travel, self.travel + observed))
    while len(self.observations) > 1 and model_time - self.observations[1][0] >= RELOCATE_TIME:
      self.observations.popleft()
    if model_time - self.observations[0][0] < RELOCATE_TIME - 1e-6:
      return False
    positions = [p for _, _, p in self.observations]
    if max(positions) - min(positions) > RELOCATE_SPREAD:
      return False
    # A stationary road position has slope zero; a constant ego-relative
    # endpoint has slope one. The spread check alone accepts the latter when
    # driving slowly. Fit every fresh frame so one noisy endpoint cannot pass.
    travels = [x for _, x, _ in self.observations]
    mean_x, mean_p = sum(travels) / len(travels), sum(positions) / len(positions)
    variance = sum((x - mean_x)**2 for x in travels)
    covariance = sum((x - mean_x) * (p - mean_p) for x, p in zip(travels, positions, strict=True))
    return variance > .01 and abs(covariance) <= .5 * variance

  def update(self, *, eligible, model, now, model_time, v_ego, e2e_accel, e2e_stop, lead_stop_distance=None, lead_distance=None):
    if (not eligible or not all(math.isfinite(x) for x in (now, model_time, v_ego, e2e_accel)) or
        not -.1 <= v_ego <= 75 or not 0 <= now - model_time <= MAX_MODEL_AGE or
        (self.timestamp is not None and not 0 <= model_time - self.timestamp <= MAX_MODEL_AGE) or
        (self.update_time is not None and not 0 <= now - self.update_time <= MAX_MODEL_AGE)):
      self.reset()
      return
    intent = model_intent(model, v_ego)
    if not intent.valid:
      self.reset()
      return

    stop_distance = intent.stop_distance
    self.horizon.update(model, now=now, model_time=model_time, v_ego=v_ego, intent=intent)
    endpoint = self.horizon.candidate.distance
    approach = 0. <= endpoint <= MAX_STOP_DISTANCE
    # Green already constrains MPC. Only a stable endpoint or stronger stop
    # evidence can enter the filtered, road-fixed tracking stage.
    if stop_distance < 0. and 0. <= self.horizon.observation.distance <= MAX_STOP_DISTANCE:
      stop_distance = self.horizon.observation.distance

    speed = max(0., v_ego)
    dt = now - self.update_time if self.update_time is not None else 0.
    travel = .5 * (self.speed + speed) * dt if self.active else 0.
    was_active = self.active
    comparison = stop_distance if stop_distance >= 0. else endpoint if approach else None
    raw_stop = comparison - speed * (now - model_time) if comparison is not None else None
    if raw_stop is None and self.active:
      raw_stop = max(0., self.distance - travel)
    covered = (lead_covers_stop(raw_stop, lead_stop_distance, was_active) or
               lead_blocks_stop(raw_stop, lead_distance, was_active))
    if covered or stop_distance > MAX_STOP_DISTANCE:
      self._drop_position()
    if self.active:
      self.travel += travel
      self.distance = max(0., self.distance - travel)
      self.filtered_distance = max(0., self.filtered_distance - travel)
    if (self.active and stop_distance < 0. and not e2e_stop and self.last_stop_observation is not None and
        now - self.last_stop_observation > STOP_WITHDRAWAL_TIME):
      # Repeated, still-fresh continuation frames cannot extend the deadline.
      self._clear_target()
      return
    if model_time != self.timestamp:
      # A small near-zero trajectory change must not abruptly discard braking
      # for an already observed stop. Continue only with fresh braking and a
      # sustained near-stop at that same location. The deadline is anchored to
      # the last actual stop observation; continuation never renews itself.
      continued = (stop_distance < 0. and not e2e_stop and self.active and self.last_stop_observation is not None and
                   0 <= now - self.last_stop_observation <= STOP_WITHDRAWAL_TIME and intent.slowing and
                   supports_recent_stop(model, intent, speed, self.distance + speed * (now - model_time)))
      self.requested = (stop_distance >= 0. or e2e_stop or approach or continued) and not departing(intent, speed, e2e_accel, e2e_stop)
      if not self.requested:
        self._clear_target()  # retain the current horizon observation
        return
      self.model_distance = stop_distance if stop_distance >= 0. else endpoint
      if not covered and 0 <= stop_distance <= MAX_STOP_DISTANCE:
        self.last_stop_observation = model_time
        # Compensate for travel since the observation without adding an offset.
        observed = max(0., stop_distance - speed * (now - model_time))
        relocation_ready = self._observe_position(observed, model_time, speed, e2e_stop)
        if not self.active:
          self.distance = self.filtered_distance = observed
          self.active = True
        else:
          # Filter both signs of observation error before accepting an earlier
          # target. Filtering only negative errors would ratchet the target
          # closer on every noise cycle. A materially revised, road-fixed
          # position may move the target forward while still approaching.
          alpha = dt / (TARGET_FILTER_TIME + dt)
          self.filtered_distance += alpha * (observed - self.filtered_distance)
          if relocation_ready and (self.relocating or self.filtered_distance - self.distance > RELOCATE_TRIGGER):
            self.distance = min(self.filtered_distance, self.distance + RELOCATE_RATE * dt)
            self.relocating = self.filtered_distance - self.distance > .25
          else:
            self.distance = min(self.distance, self.filtered_distance)
      else:
        self.observations.clear()
        self.relocating = False
    self.approaching = self.requested and approach and not covered and not self.active and not e2e_stop
    self.approach_distance = max(0., endpoint - speed * (now - model_time)) if self.approaching else -1.
    # A filter can lag a nearer raw prediction. Check what the solver will
    # actually receive against both measured and projected real lead positions.
    distance = self.virtual_distance
    if distance is not None and (lead_covers_stop(distance, lead_stop_distance, was_active) or
                                 lead_blocks_stop(distance, lead_distance, was_active)):
      self._drop_position()
    self.holding = self.requested and (e2e_stop or (self.active and self.distance <= .5 and speed < .3))
    self.timestamp, self.update_time, self.speed = model_time, now, speed
