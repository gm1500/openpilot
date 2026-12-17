"""Bound the native planner's cruise input without changing the driving mode.

Automatic adjustments follow the map up to the driver's request. An explicit
higher SET takes priority for this limit, including brief losses of map data.
A new limit restores automatic control. Previews never raise the applied speed.
"""
import math
from dataclasses import dataclass

from openpilot.common.constants import CV
from openpilot.selfdrive.car.slc_settings import SLCSettings

MAP_MESSAGE_MAX_AGE = 0.8
MAP_GPS_MAX_AGE = 3.0


@dataclass(frozen=True)
class MapPreview:
  speed: float
  distance: float
  way_id: int
  advisory: bool = False
  merge: bool = False


def read_map_preview(sm, now: float, replay: bool = False) -> MapPreview | None:
  msg = sm['mapSpeedLimit']
  stamp = (msg.positionMonoTime if msg.positionEstimated else msg.gpsMonoTime) * 1e-9
  if (not sm.valid['mapSpeedLimit'] or not msg.nextSpeedLimitValid or not msg.headingValid or
      msg.nextSpeedLimitWayId == 0 or not 0 < stamp <= now or
      not 0 <= now - sm.logMonoTime['mapSpeedLimit'] * 1e-9 <= MAP_MESSAGE_MAX_AGE or
      (not replay and not 0 <= now - sm.recv_time['mapSpeedLimit'] <= MAP_MESSAGE_MAX_AGE) or
      now - stamp > (MAP_MESSAGE_MAX_AGE if msg.positionEstimated else MAP_GPS_MAX_AGE) or
      not 0 < msg.gpsMonoTime * 1e-9 <= now or now - msg.gpsMonoTime * 1e-9 > MAP_GPS_MAX_AGE or
      not math.isfinite(msg.nextSpeedLimit) or not 8 <= round(msg.nextSpeedLimit * CV.MS_TO_KPH, 3) <= 145 or
      not math.isfinite(msg.nextSpeedLimitDistance) or not 0 <= msg.nextSpeedLimitDistance <= 1000):
    return None
  return MapPreview(msg.nextSpeedLimit, msg.nextSpeedLimitDistance, msg.nextSpeedLimitWayId,
                    msg.nextSpeedLimitAdvisory, msg.nextSpeedLimitMerge)


def map_cruise_supported(CP) -> bool:
  return CP is not None and CP.openpilotLongitudinalControl and not (CP.pcmCruise or CP.notCar or CP.passive)


def read_map_speed(sm, now: float, replay: bool = False) -> tuple[float | None, float]:
  """Reject stale publishers even if a receiver has only just seen their packet."""
  msg = sm['mapSpeedLimit']
  stamp = (msg.positionMonoTime if msg.positionEstimated else msg.gpsMonoTime) * 1e-9
  # Only the fresh, matched advisory can replace an absent legal limit. Legacy
  # display fields are never targets, and malformed legal values cannot fall back.
  speed = msg.advisorySpeed if msg.speedLimit == 0 else msg.speedLimit
  # A nonzero distanceAhead is a legacy ramp prediction, not a current-road
  # match. Never let it release an existing cap before entering the new road.
  valid = (sm.valid['mapSpeedLimit'] and msg.distanceAhead == 0. and 0 < stamp <= now and
           0 <= now - sm.logMonoTime['mapSpeedLimit'] * 1e-9 <= MAP_MESSAGE_MAX_AGE and
           # Replay compares recorded CAN/GPS/publisher times, not host receive time.
           (replay or 0 <= now - sm.recv_time['mapSpeedLimit'] <= MAP_MESSAGE_MAX_AGE) and
           now - stamp <= (MAP_MESSAGE_MAX_AGE if msg.positionEstimated else MAP_GPS_MAX_AGE) and msg.headingValid and
           math.isfinite(speed) and 0 < speed <= 300 / 3.6)
  return (speed if valid else None), stamp


def read_map_display(sm, now: float) -> float | None:
  """Display the fresh speed before applying a personal offset."""
  speed, _ = read_map_speed(sm, now)
  return speed if speed is not None and 8 <= round(speed * CV.MS_TO_KPH, 3) <= 145 else None


def real_lead_present(sm, started_frame: int, now: float) -> bool:
  """Hide adjustment feedback whenever fresh radar data contains a real lead."""
  service = 'radarState'
  if (not sm.valid[service] or sm.recv_frame[service] < started_frame or
      not 0 <= now - sm.logMonoTime[service] * 1e-9 <= 0.3 or
      not 0 <= now - sm.recv_time[service] <= 0.3):
    return False
  radar = sm[service]
  return radar.leadOne.present or radar.leadTwo.present


def _posted_kph(speed_ms: float | None) -> float | None:
  if speed_ms is None or not math.isfinite(speed_ms):
    return None
  kph = round(speed_ms * CV.MS_TO_KPH, 3)
  return kph if 8 <= kph <= 145 else None


class MapCruise:
  """Track the map ceiling separately from the driver's requested speed."""

  def __init__(self, CP):
    self.supported = map_cruise_supported(CP)
    self.enabled = False
    self.target_kph: float | None = None
    self.preview_speed_ms: float | None = None
    self.preview_advisory = False
    self.adjusting_kph: float | None = None
    self._settled_since: float | None = None
    self._driver_set: float | None = None
    self._last_target_kph: float | None = None
    self._above_limit = False
    self._last_fix = 0.
    self._now = 0.

  def update(self, enabled: bool, speed_ms: float | None, gps_time: float, now: float,
             settings: SLCSettings, metric: bool, preview: MapPreview | None, v_ego: float):
    self.enabled = enabled and self.supported
    self._now = now
    self.target_kph = self.preview_speed_ms = None
    self.preview_advisory = False
    if not self.enabled or not (0 < gps_time <= now and now - gps_time <= MAP_GPS_MAX_AGE and gps_time >= self._last_fix):
      return

    posted = _posted_kph(speed_ms)
    if settings.advance and preview is not None and preview.way_id > 0 and 0 <= preview.distance <= 1000 and 2 <= v_ego <= 75:
      upcoming = _posted_kph(preview.speed)
      # mapd qualifies the approach. A future increase cannot release a current restriction.
      if upcoming is not None and (posted is None or upcoming < posted):
        posted = upcoming
        self.preview_speed_ms = preview.speed
        self.preview_advisory = preview.advisory
    if posted is not None:
      self._last_fix = gps_time
      self.target_kph = settings.target(posted, metric)

  def reset(self):
    self._driver_set = self.adjusting_kph = self._settled_since = None
    self._last_target_kph = None
    self._above_limit = False

  def limit(self, set_kph: float, CS, *, adjusted: bool = False, held: bool = False) -> float:
    """Apply a fresh limit unless the driver selected a higher speed for it."""
    if not self.enabled:
      self.reset()
      return set_kph
    target = self.target_kph
    # A dropout is not a speed-zone change. Keep the most recent target so
    # button presses during the gap survive the return of that same limit.
    changed = target is not None and self._last_target_kph is not None and target != self._last_target_kph
    if changed:
      self._above_limit = False
    if target is not None:
      self._last_target_kph = target
    if adjusted or self._driver_set is None:
      self._driver_set = float(set_kph)
    # A button edge computed against the previous SET must not override
    # a new restriction appearing on that same frame.
    if adjusted and not changed:
      limit = self._last_target_kph
      self._above_limit = limit is not None and self._driver_set > limit

    # A missing/stale limit leaves SET exactly where the driver last saw it.
    # Only a fresh current match may restore a previously limited driver SET.
    intervention = CS.gasPressed or CS.brakePressed or held or bool(CS.buttonEvents)
    result = set_kph if target is None or self._above_limit else min(self._driver_set, target)
    if self.preview_speed_ms is not None or intervention:
      result = min(result, set_kph)

    # Feedback is strictly read-only. A settled speed or pedal/button input
    # ends the pulse until the map next changes the applied speed.
    if intervention or target is None or result != target:
      self.adjusting_kph = self._settled_since = None
    elif result != set_kph:
      self.adjusting_kph = result
      self._settled_since = None
    if self.adjusting_kph is not None:
      if not math.isfinite(CS.vEgo) or abs(CS.vEgo * CV.MS_TO_KPH - result) > 1.:
        self._settled_since = None
      elif self._settled_since is None or self._now < self._settled_since:
        self._settled_since = self._now
      elif self._now - self._settled_since >= 1.:
        self.adjusting_kph = self._settled_since = None
    return result

  @property
  def driver_speed_override(self) -> bool:
    return bool(self._above_limit or
                (self._driver_set is not None and self.target_kph is not None and self._driver_set < self.target_kph))

  def state(self, engaged: bool) -> str:
    if not self.supported:
      return 'unsupported'
    if not self.enabled:
      return 'off'
    if self.target_kph is None:
      return 'waiting'
    if engaged and self._above_limit:
      return 'paused'
    return 'active' if engaged else 'armed'
