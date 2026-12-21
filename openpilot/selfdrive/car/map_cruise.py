"""Select a cruise speed at engagement and follow changes in the mapped speed."""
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


@dataclass(frozen=True)
class MapRoad:
  way_id: int = 0
  limit_start: int = 0
  advisory: bool = False
  no_limit: bool = False


UNKNOWN_ROAD = MapRoad()


def read_map_match(sm, now: float, replay: bool = False) -> tuple[float | None, float, MapRoad]:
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
           now - stamp <= (MAP_MESSAGE_MAX_AGE if msg.positionEstimated else MAP_GPS_MAX_AGE) and msg.headingValid)
  if not valid:
    return None, stamp, UNKNOWN_ROAD
  way_id = getattr(msg, 'matchedWayId', 0)
  if math.isfinite(speed) and 0 < speed <= 300 / 3.6:
    return speed, stamp, MapRoad(way_id, getattr(msg, 'limitStartMonoTime', 0), msg.speedLimit == 0.)
  # Distinguish a fresh untagged road from an unresolved or stale match.
  no_limit = (way_id > 0 and msg.speedLimit == speed == 0. and not msg.positionEstimated and
              getattr(msg, 'noSpeedLimit', False) and not msg.nextSpeedLimitValid)
  return None, stamp, MapRoad(way_id, no_limit=no_limit)


def read_map_speed(sm, now: float, replay: bool = False) -> tuple[float | None, float]:
  return read_map_match(sm, now, replay)[:2]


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


@dataclass(frozen=True)
class _SpeedZone:
  # Keep raw speeds distinct even when the offset clips both targets to 145.
  reference_kph: float | None
  preview_kph: float | None
  target_kph: float


class MapCruise:
  """Remember the last valid speed across road boundaries and missing data."""

  def __init__(self, CP):
    self.supported = map_cruise_supported(CP)
    self.enabled = False
    self._zone: _SpeedZone | None = None
    self._current_target_kph: float | None = None
    self.preview_speed_ms: float | None = None
    self.preview_advisory = False
    self.adjusting_kph: float | None = None
    self._settled_since: float | None = None
    self.reset()
    self._last_fix = 0.
    self._now = 0.

  @property
  def target_kph(self) -> float | None:
    return self._zone.target_kph if self._zone is not None else None

  def update(self, enabled: bool, speed_ms: float | None, gps_time: float, now: float,
             settings: SLCSettings, metric: bool, preview: MapPreview | None, v_ego: float, road: MapRoad = UNKNOWN_ROAD):
    self.enabled = enabled and self.supported
    self._now = now
    self._zone = None
    self._current_target_kph = self.preview_speed_ms = None
    self.preview_advisory = False
    if not self.enabled or not (0 < gps_time <= now and now - gps_time <= MAP_GPS_MAX_AGE and gps_time >= self._last_fix):
      return

    posted = _posted_kph(speed_ms)
    # An untagged ramp can preview the very limit we just left. Use the last
    # known speed for comparison only, never as a fresh map observation.
    reference = posted
    if reference is None and self._last_zone is not None:
      reference = self._last_zone.reference_kph
    upcoming = None
    if settings.advance and preview is not None and preview.way_id > 0 and 0 <= preview.distance <= 1000 and 2 <= v_ego <= 75:
      candidate = _posted_kph(preview.speed)
      if candidate is not None and (reference is None or candidate < reference):
        upcoming = candidate
        self.preview_speed_ms = preview.speed
        self.preview_advisory = preview.advisory
    if posted is not None:
      self._current_target_kph = settings.target(posted, metric)
    target = settings.target(upcoming, metric) if upcoming is not None else self._current_target_kph
    if target is not None or road.no_limit:
      self._last_fix = gps_time
    if target is not None:
      self._zone = _SpeedZone(reference, upcoming, target)

  def reset(self):
    self.adjusting_kph = self._settled_since = None
    self._last_zone: _SpeedZone | None = None
    self._override = self._above_limit = False
    self._menu_selection: float | None = None

  def _record_selection(self, selected: float):
    target = self._last_zone.target_kph if self._last_zone is not None else None
    self._override = bool(target is not None and selected != target)
    self._above_limit = bool(target is not None and selected > target)

  def select(self, speed_kph: float, fallback_kph: float, resume_kph: float | None = None) -> float:
    """Compare SET with the preview-adjusted target. RES always recalls the saved speed."""
    target = self.target_kph
    if self._zone is not None:
      self._last_zone = self._zone
    if resume_kph is not None:
      selected = resume_kph
    else:
      base = self._current_target_kph if self._current_target_kph is not None else fallback_kph
      # An existing preview can lower the map or menu choice, but never
      # the speed captured on SET. Later changes still go through limit().
      if self.preview_speed_ms is not None and target is not None:
        base = min(base, target)
      selected = max(speed_kph, base)
    self._menu_selection = fallback_kph if resume_kph is None and target is None and selected == fallback_kph else None
    self._record_selection(selected)
    return selected

  def limit(self, set_kph: float, CS, *, adjusted: bool = False, held: bool = False) -> float:
    if not self.enabled:
      self.reset()
      return set_kph
    target = self.target_kph
    if self._zone is not None and self._zone != self._last_zone:
      # The first real match, changed limit or new preview wins over a button
      # adjustment computed against the previous speed on this same frame.
      self._last_zone = self._zone
      self._override = self._above_limit = False
      self._menu_selection = None
    elif adjusted:
      if set_kph != self._menu_selection:
        self._menu_selection = None
      self._record_selection(set_kph)

    intervention = CS.gasPressed or CS.brakePressed or held or bool(CS.buttonEvents)
    result = set_kph if target is None or self._override else target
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
    return self._override

  def state(self, engaged: bool) -> str:
    if not self.supported:
      return 'unsupported'
    if not self.enabled:
      return 'off'
    if self.target_kph is None:
      return 'fallback' if engaged and self._menu_selection is not None else 'waiting'
    if engaged and self._above_limit:
      return 'paused'
    return 'active' if engaged else 'armed'
