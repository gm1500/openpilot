"""Recognize a converging model endpoint for immediate E2E approach assistance."""
import math
from collections import deque
from dataclasses import dataclass

from openpilot.selfdrive.controls.lib.model_intent import model_intent
from openpilot.selfdrive.modeld.constants import ModelConstants

MAX_MODEL_AGE = .3
MIN_TAIL_TIME = 1.5
MAX_TAIL_TRAVEL = 4.
MAX_TAIL_SPEED = 2.5
MAX_TAIL_SPEED_RATIO = .35
MAX_STATIONARY_TRAVEL = .75
CANDIDATE_TIME = .5
CANDIDATE_SPREAD = 3.  # m in a travel-compensated frame


@dataclass(frozen=True)
class HorizonStop:
  distance: float = -1.
  remaining_time: float = 0.


def horizon_stop(model, v_ego):
  """A compact, slow suffix with time left, not the finite end of every path.

  Arc length and speed magnitude also work through turns. Use the existing
  near-zero stop location when available; otherwise use the actual endpoint.
  A looser tail must not move the target backward to the start of deceleration.
  """
  intent = model_intent(model, v_ego)
  if not intent.valid:
    return HorizonStop()
  times = ModelConstants.T_IDXS
  speeds = [math.hypot(x, y) for x, y in zip(model.velocity.x, model.velocity.y, strict=True)]
  arc = [0.]
  for i in range(1, len(times)):
    arc.append(arc[-1] + math.hypot(model.position.x[i] - model.position.x[i - 1],
                                  model.position.y[i] - model.position.y[i - 1]))
  drop = max(1., .08 * max(0., v_ego))
  stationary = v_ego < .1 and max(speeds) <= .5 and arc[-1] <= MAX_STATIONARY_TRAVEL
  for i, t in enumerate(times):
    tail_speed = max(speeds[i:])
    if (times[-1] - t >= MIN_TAIL_TIME and arc[-1] - arc[i] <= MAX_TAIL_TRAVEL and
        tail_speed <= MAX_TAIL_SPEED and
        (stationary or tail_speed <= min(speeds[0] - drop, MAX_TAIL_SPEED_RATIO * speeds[0]))):
      distance = intent.stop_distance if intent.stop_distance >= 0. else arc[-1]
      return HorizonStop(distance, float(times[-1] - t))
  return HorizonStop()


def horizon_candidate(model, v_ego):
  """Preview a converging endpoint; a finite horizon or slowing alone is insufficient."""
  intent = model_intent(model, v_ego)
  acceleration = getattr(getattr(model, 'action', None), 'desiredAcceleration', math.nan)
  if not intent.valid or not intent.slowing or not math.isfinite(acceleration) or acceleration > -.2:
    return HorizonStop()
  times = ModelConstants.T_IDXS
  speeds = [math.hypot(x, y) for x, y in zip(model.velocity.x, model.velocity.y, strict=True)]
  arc = [0.]
  for i in range(1, len(times)):
    arc.append(arc[-1] + math.hypot(model.position.x[i] - model.position.x[i - 1],
                                  model.position.y[i] - model.position.y[i - 1]))
  # Reject a stop-then-launch and a moving tail, even if forward x flattens in a turn.
  if speeds[-1] > min(3., .35 * speeds[0]) or not 0. < arc[-1] <= 150.:
    return HorizonStop()
  for i, t in enumerate(times):
    if (times[-1] - t >= MIN_TAIL_TIME and arc[-1] - arc[i] <= 8. and
        max(speeds[i:]) <= min(5., .55 * speeds[0]) and
        speeds[-1] <= min(speeds[i:]) + .25 and
        all(b <= a + .25 for a, b in zip(speeds[i:-1], speeds[i + 1:], strict=True))):
      return HorizonStop(arc[-1], float(times[-1] - t))
  return HorizonStop()


class StopHorizon:
  def __init__(self):
    self.reset()

  def reset(self):
    self.observation = HorizonStop()
    self.candidate = HorizonStop()
    self.history = deque()
    self.travel = self.speed = self.stable_time = self.spread = 0.
    self.timestamp = self.update_time = None

  def update(self, model, *, now, model_time, v_ego):
    if (not all(math.isfinite(x) for x in (now, model_time, v_ego)) or not -.1 <= v_ego <= 75 or
        not 0 <= now - model_time <= MAX_MODEL_AGE or
        (self.timestamp is not None and not 0 <= model_time - self.timestamp <= MAX_MODEL_AGE) or
        (self.update_time is not None and not 0 <= now - self.update_time <= MAX_MODEL_AGE)):
      self.reset()
      return
    self.update_time = now
    if model_time == self.timestamp:
      return  # one shape calculation per new model frame
    speed = max(0., v_ego)
    dt = model_time - self.timestamp if self.timestamp is not None else 0.
    self.travel += .5 * (self.speed + speed) * dt
    self.timestamp, self.speed = model_time, speed
    strict = horizon_stop(model, speed)
    self.candidate = strict if strict.distance >= 0. else horizon_candidate(model, speed)
    self.observation = strict
    if self.candidate.distance < 0.:
      self.history.clear()
      self.stable_time = self.spread = 0.
      return
    self.history.append((model_time, self.travel + self.candidate.distance))
    while len(self.history) > 1 and model_time - self.history[1][0] >= CANDIDATE_TIME:
      self.history.popleft()
    self.spread = max(p for _, p in self.history) - min(p for _, p in self.history)
    if self.spread > CANDIDATE_SPREAD:
      self.history.clear()
      self.history.append((model_time, self.travel + self.candidate.distance))
      self.spread = 0.
    self.stable_time = model_time - self.history[0][0]
    if self.stable_time >= CANDIDATE_TIME - 1e-6:
      self.observation = self.candidate
