"""Project the planner's virtual stop. This display never requests braking."""
import math
from dataclasses import dataclass

import numpy as np

from openpilot.selfdrive.controls.lib.lead_stop import get_lead_distance, get_lead_stop_distance, lead_blocks_stop, lead_covers_stop
from openpilot.selfdrive.modeld.constants import ModelConstants
from openpilot.selfdrive.ui.onroad.braking import fresh_ui_message

FRONT_OFFSET = 1.52  # nominal model reference to bumper, applied only to the drawing
MAX_AGE = .3


@dataclass(frozen=True)
class StopMarker:
  position: tuple[float, float, float]
  yaw: float
  distance: float
  approaching: bool
  held: bool
  driver_braking: bool = False

  @property
  def text(self):
    if self.held:
      return f'BRAKE HOLD  {self.distance:.1f} m'
    if self.driver_braking:
      return f'DRIVER BRAKING  {self.distance:.1f} m'
    return f'MODEL WANTS TO STOP IN {self.distance:.1f} m'


def project_target(model, distance, approaching, held, driver_braking=False):
  """Clip only the drawing to the current model path. Always label the planner's range."""
  arrays = (model.position.x, model.position.y, model.position.z, model.orientation.y, model.orientation.z)
  if any(len(a) != len(ModelConstants.T_IDXS) for a in arrays):
    return None
  data = np.asarray(arrays, dtype=float)
  if not np.all(np.isfinite(data)):
    return None
  path = data[:3].T
  arc = np.r_[0., np.cumsum(np.linalg.norm(np.diff(path[:, :2], axis=0), axis=1))]
  unique = np.r_[True, np.diff(arc) > 1e-6]
  # Adjacent model and planner frames can differ in length. Never extrapolate.
  point = np.array([np.interp(distance, arc[unique], axis[unique]) for axis in path.T])
  pitch, yaw = (float(np.interp(distance, arc[unique], np.unwrap(axis)[unique])) for axis in data[3:])
  point += FRONT_OFFSET * np.array([math.cos(yaw) * math.cos(pitch), math.sin(yaw) * math.cos(pitch), -math.sin(pitch)])
  return StopMarker(tuple(point), yaw, distance, approaching, held, driver_braking)


class ModelStop:
  def __init__(self):
    self.marker = None
    self._started_frame = self._time = self._speed = self._plan_time = 0

  def update(self, sm, started_frame, now):
    previous, self.marker = self.marker, None
    if not fresh_ui_message(sm, 'longitudinalPlan', started_frame, now):
      return
    target = sm['longitudinalPlan'].stopTarget
    if not (target.active or target.approaching or previous is not None):
      return

    calibration = 'extrinsicsCalibration'
    if (not sm.valid[calibration] or sm.recv_frame[calibration] < started_frame or
        str(sm[calibration].calStatus) != 'calibrated' or
        not 0 <= now - sm.recv_time[calibration] <= .8 or
        not 0 <= round(now * 1e9) - sm.logMonoTime[calibration] <= 800_000_000):
      return
    if not all(fresh_ui_message(sm, name, started_frame, now)
               for name in ('modelV2', 'carState', 'carControl', 'selfdriveState', 'radarState')):
      return
    car = sm['carState']
    if (str(car.gearShifter) not in ('drive', 'low', 'sport') or car.gasPressed or
        not math.isfinite(car.vEgo) or car.vEgo < -.1):
      return

    plan_time = sm.logMonoTime['longitudinalPlan']
    dt = now - self._time
    if started_frame != self._started_frame or plan_time < self._plan_time or not 0 <= dt <= MAX_AGE:
      previous = None
    speed = max(0., car.vEgo)
    if (sm['selfdriveState'].enabled and sm['carControl'].longActive and not car.brakePressed and
        (target.active or target.approaching)):
      approaching = target.approaching and not target.active
      distance = target.approachDistance if approaching else target.distance
      held = target.holding and not approaching and speed < .3
    elif previous is not None and not previous.approaching and (car.brakePressed or (car.brakeHoldActive and speed < .3)):
      # Only a confirmed bar can remain during brake takeover. Mark it explicitly
      # so a retained drawing is never presented as a current planner request.
      approaching, held = False, speed < .3
      distance = max(0., previous.distance - .5 * (speed + self._speed) * dt)
    else:
      return

    if not math.isfinite(distance) or not 0. <= distance <= 150.:
      return
    radar = sm['radarState']
    if (lead_blocks_stop(distance, get_lead_distance(radar), previous is not None) or
        lead_covers_stop(distance, get_lead_stop_distance(radar), previous is not None)):
      return
    self.marker = project_target(sm['modelV2'], distance, approaching, held, car.brakePressed)
    self._started_frame, self._time, self._speed, self._plan_time = started_frame, now, speed, plan_time
