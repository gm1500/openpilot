"""OSM road matching with fresh legal/advisory speeds shared by display and SET."""
import json
import math
import threading
import time
from dataclasses import dataclass, field, replace
from collections import Counter
from datetime import datetime
from email.utils import parsedate_to_datetime
from itertools import pairwise

import requests

from openpilot.common.upload_priority import map_download_priority
from openpilot.selfdrive.mapd.offline_maps import OfflineWorker
from openpilot.selfdrive.mapd.speed_rules import parse_speed as parse_speed, road_speed, road_zone
from openpilot.selfdrive.mapd.zone_time import ZoneClock
from openpilot.selfdrive.mapd.municipal_zones import fetch_zones, zone_limit, ZONE_TTL, ZONE_RADIUS

OVERPASS_URL = "https://overpass-api.de/api/interpreter"
# The operator documents direct hosts as a workaround for a broken pool member:
# https://dev.overpass-api.de/overpass-doc/en/preface/commons.html
OVERPASS_ENDPOINTS = (OVERPASS_URL, "https://gall.openstreetmap.de/api/interpreter", "https://lambert.openstreetmap.de/api/interpreter")
QUERY_RADIUS = 1500.0  # metres; prefetch again after travelling 700 m
QUERY_INTERVAL = 30.0
MAX_RETRY_INTERVAL = 60.0
NETWORK_RETRY_INTERVAL = 5.0
OVERPASS_READ_TIMEOUT = 45.0  # allow server queueing plus query execution
OVERPASS_RESPONSE_DEADLINE = 60.0  # checked after each chunk; a blocked read also has the timeout above
CACHE_TTL = 600.0
GPS_MAX_AGE = 3.0
ACQUIRE_RADIUS = 25.0
TRACK_RADIUS = 45.0
QCOM_UNKNOWN_ACCURACY = 15.0  # Matching allowance, not a measured GPS uncertainty
MAX_RESPONSE_BYTES = 2 * 1024 * 1024
ROAD_TYPES = ("motorway", "trunk", "primary", "secondary", "tertiary", "unclassified", "residential", "living_street", "service", "road",
              "motorway_link", "trunk_link", "primary_link", "secondary_link", "tertiary_link")
EARTH_RADIUS = 6371000.0
NodeKey = int | tuple[int, int]


@dataclass(frozen=True)
class GpsFix:
  latitude: float
  longitude: float
  bearing: float | None
  accuracy: float
  timestamp: float
  stationary: bool = False
  motion_bearing: float | None = None
  speed: float = 0.
  odometer: float | None = None
  motion_epoch: float | None = None
  estimated: bool = False
  gps_timestamp: float = 0.
  utc_timestamp: float | None = None


@dataclass(frozen=True)
class Road:
  geometry: tuple[tuple[float, float], ...]
  tags: dict[str, str]
  way_id: int = 0
  node_ids: tuple[int, ...] = ()
  bounds: tuple[float, float, float, float] = field(init=False, repr=False)

  def __post_init__(self):
    latitudes, longitudes = zip(*self.geometry, strict=True)
    object.__setattr__(self, "bounds", (min(latitudes), max(latitudes), min(longitudes), max(longitudes)))


@dataclass(frozen=True)
class RoadMatch:
  road: Road
  distance: float
  speed: float | None
  heading_error: float | None
  along: float
  forward: bool | None
  position: tuple[float, float]
  bearing: float | None = None
  local_time: datetime | None = None

  @property
  def advisory_speed(self) -> float | None:
    return road_speed(self.road.tags, self.forward, advisory=True, local_time=self.local_time)


def gps_fix(sm, now: float) -> GpsFix | None:
  fixes = []
  for source in ("gpsLocationExternal", "gpsLocation"):
    gps = sm[source]
    timestamp = min(sm.recv_time[source], sm.logMonoTime[source] * 1e-9)
    if not sm.valid[source] or sm.recv_frame[source] < 1 or not gps.hasFix or not 0 <= now - timestamp <= GPS_MAX_AGE:
      continue
    if not (math.isfinite(gps.latitude) and math.isfinite(gps.longitude) and -85 < gps.latitude < 85 and -180 <= gps.longitude <= 180):
      continue
    accuracy = gps.horizontalAccuracy
    # qcomgpsd does not populate horizontalAccuracy. Zero means unavailable for
    # this source, not an invalid fix (or perfect accuracy). Keep the workaround
    # local to this map matcher and use a conservative ambiguity allowance.
    if accuracy == 0 and source == "gpsLocation" and str(gps.source) == "qcomdiag":
      accuracy = QCOM_UNKNOWN_ACCURACY
    if not math.isfinite(accuracy) or not 0 < accuracy <= 15:
      continue
    bearing = None
    if gps.speed >= 2 and math.isfinite(gps.bearingDeg) and 0 <= gps.bearingDeg < 360 and 0 <= gps.bearingAccuracyDeg <= 30:
      bearing = gps.bearingDeg
    speed = gps.speed if math.isfinite(gps.speed) and 0 <= gps.speed <= 75 else 0.
    utc = getattr(gps, 'unixTimestampMillis', 0) / 1000.
    fixes.append(GpsFix(gps.latitude, gps.longitude, bearing, accuracy, timestamp, speed=speed, utc_timestamp=utc or None))
  return min(fixes, key=lambda fix: fix.accuracy) if fixes else None


def offset_metres(latitude: float, longitude: float, origin: GpsFix) -> tuple[float, float]:
  longitude_delta = (longitude - origin.longitude + 180) % 360 - 180
  return (math.radians(longitude_delta) * EARTH_RADIUS * math.cos(math.radians(origin.latitude)),
          math.radians(latitude - origin.latitude) * EARTH_RADIUS)


def road_candidates(roads: tuple[Road, ...], fix: GpsFix, radius: float = ACQUIRE_RADIUS,
                    local_time: datetime | None = None) -> list[RoadMatch]:
  candidates = []
  latitude_margin = math.degrees(radius / EARTH_RADIUS)
  longitude_margin = latitude_margin / math.cos(math.radians(fix.latitude))
  for road in roads:
    south, north, west, east = road.bounds
    if not south - latitude_margin <= fix.latitude <= north + latitude_margin:
      continue
    # Skip the longitude shortcut across the date line; local offsets wrap below.
    if east - west < 180 and abs(fix.longitude) + longitude_margin < 180 and not west - longitude_margin <= fix.longitude <= east + longitude_margin:
      continue
    nearest = None
    along = 0.
    points = [offset_metres(lat, lon, fix) for lat, lon in road.geometry]
    for (ax, ay), (bx, by) in pairwise(points):
      dx, dy = bx - ax, by - ay
      length_sq = dx * dx + dy * dy
      length = math.sqrt(length_sq)
      segment_start = along
      along += length
      if length_sq < 1:
        continue
      projection = max(0., min(1., -(ax * dx + ay * dy) / length_sq))
      distance = math.hypot(ax + projection * dx, ay + projection * dy)
      if distance > radius:
        continue
      forward = None
      heading_error = None
      if fix.bearing is not None:
        heading = math.degrees(math.atan2(dx, dy)) % 360
        delta = abs((heading - fix.bearing + 180) % 360 - 180)
        heading_error = min(delta, 180 - delta)
        forward = delta <= 90
        if heading_error > 40 or forward not in allowed_directions(road):
          continue
      if nearest is None or distance < nearest.distance:
        x, y = ax + projection * dx, ay + projection * dy
        position = (fix.latitude + math.degrees(y / EARTH_RADIUS),
                    (fix.longitude + math.degrees(x / (EARTH_RADIUS * math.cos(math.radians(fix.latitude)))) + 180) % 360 - 180)
        nearest = RoadMatch(road, distance, road_speed(road.tags, forward, local_time=local_time), heading_error,
                            segment_start + projection * length, forward, position,
                            (heading if forward else (heading + 180) % 360) if forward is not None else None, local_time)
    if nearest is not None:
      candidates.append(nearest)
  return sorted(candidates, key=lambda candidate: candidate.distance)


def road_nodes(road: Road) -> list[tuple[NodeKey, float]]:
  origin = GpsFix(*road.geometry[0], None, 0., 0.)
  points = [offset_metres(*point, origin) for point in road.geometry]
  distances = [0.]
  for (ax, ay), (bx, by) in pairwise(points):
    distances.append(distances[-1] + math.hypot(bx - ax, by - ay))
  # Coordinate coincidence is not a junction: bridges can cross at the same
  # location. Missing node references permit same-way tracking only.
  keys = road.node_ids if len(road.node_ids) == len(road.geometry) else tuple((id(road), i) for i in range(len(points)))
  return list(zip(keys, distances, strict=True))


def allowed_directions(road: Road) -> tuple[bool, ...]:
  oneway = road.tags.get('oneway', 'yes' if road.tags.get('junction') == 'roundabout' else 'no')
  return (True,) if oneway in ('yes', '1', 'true') else (False,) if oneway == '-1' else (True, False)


def same_directed_way(first: Road, second: Road) -> bool:
  # Packing adds floating-point noise, but cannot change road identity,
  # geometry or direction. OSM coordinates have seven decimal places.
  return (first.way_id > 0 and first.way_id == second.way_id and
          allowed_directions(first) == allowed_directions(second) and
          len(first.geometry) == len(second.geometry) and
          all(round(a, 7) == round(b, 7) for p, q in zip(first.geometry, second.geometry, strict=True)
              for a, b in zip(p, q, strict=True)))


def endpoint_overlap(first: Road, second: Road) -> Road | None:
  """Prove a shared finite span when only collinear end nodes were edited."""
  if (first.way_id <= 0 or first.way_id != second.way_id or
      allowed_directions(first) != allowed_directions(second) or
      len(first.geometry) < 3 or len(first.geometry) != len(second.geometry) or
      any(round(a, 7) != round(b, 7) for p, q in zip(first.geometry[1:-1], second.geometry[1:-1], strict=True)
          for a, b in zip(p, q, strict=True))):
    return None

  def shared_end(a, b, anchor):
    origin = GpsFix(*anchor, None, 0., 0.)
    u, v = offset_metres(*a, origin), offset_metres(*b, origin)
    if math.hypot(*u) > math.hypot(*v):
      a, b, u, v = b, a, v, u
    length_sq = v[0]**2 + v[1]**2
    if length_sq < 1 or math.hypot(*u) < 1:
      return None
    fraction = (u[0]*v[0] + u[1]*v[1]) / length_sq
    # Both endpoints must be on the same ray from the unchanged neighbour.
    # 10 cm accommodates packed coordinate noise, not a nearby parallel road.
    if not 0 < fraction <= 1.000000001 or math.hypot(u[0]-fraction*v[0], u[1]-fraction*v[1]) > .1:
      return None
    return a

  start = shared_end(first.geometry[0], second.geometry[0], first.geometry[1])
  end = shared_end(first.geometry[-1], second.geometry[-1], first.geometry[-2])
  if start is None or end is None:
    return None
  return replace(first, geometry=(start, *first.geometry[1:-1], end), node_ids=())


class RoadTracker:
  """Compare bounded connected paths across fresh fixes before selecting a limit."""
  def __init__(self, *, offline_continuity: bool = False):
    self._offline_continuity = offline_continuity
    self.reset()

  def reset(self):
    self._local_time: datetime | None = None
    self.match: RoadMatch | None = None
    self.fix: GpsFix | None = None
    self._roads: tuple[Road, ...] = ()
    self._connections: dict[NodeKey, list[tuple[Road, bool, float]]] = {}
    self._nodes: dict[int, list[tuple[NodeKey, float]]] = {}
    self._continuations: dict[tuple[int, bool], tuple[Road, bool]] = {}
    self._processed: GpsFix | None = None
    self._result: RoadMatch | None = None
    self._stop_anchor: GpsFix | None = None
    self._paths: list[tuple[RoadMatch, float, float, float]] = []
    self._path_fix: GpsFix | None = None
    self._winner: Road | None = None
    self._winner_since = self._winner_travel = 0.
    self._branch_recovery: tuple[RoadMatch, GpsFix, float, float, int] | None = None

  def inherit(self, previous: 'RoadTracker', roads: tuple[Road, ...], fix: GpsFix, local_time: datetime | None):
    """Revalidate motion history against a new source, never copy its topology."""
    self.reset()
    if (previous._path_fix is None or not previous._paths or
        not 0 <= fix.timestamp - previous._path_fix.timestamp <= GPS_MAX_AGE):
      return
    self._local_time = local_time
    self._set_roads(roads)
    by_id: dict[int, list[Road]] = {}
    for road in roads:
      by_id.setdefault(road.way_id, []).append(road)

    def reproject(match: RoadMatch | None, observation: GpsFix | None) -> RoadMatch | None:
      if match is None or observation is None:
        return None
      options = by_id.get(match.road.way_id, ())
      if len(options) != 1 or not same_directed_way(match.road, options[0]):
        return None
      candidates = road_candidates((options[0],), observation, TRACK_RADIUS, local_time)
      return next((c for c in candidates if c.forward == match.forward), None)

    paths = []
    for match, score, since, travelled in previous._paths:
      projected = reproject(match, previous._path_fix)
      if projected is None:
        return  # incomplete history must qualify again through ordinary acquisition
      paths.append((projected, score, since, travelled))
    self._paths = paths
    self._path_fix = previous._path_fix
    self.match = reproject(previous.match, previous.fix)
    self.fix = previous.fix if self.match is not None else None
    self._stop_anchor = previous._stop_anchor if self.match is not None else None
    self._processed = previous._processed
    self._result = reproject(previous._result, previous._path_fix)
    # New speed tags can introduce a conflict without any new motion evidence.
    if self._result is not None and any(
        (old.speed, old.advisory_speed) == (previous._result.speed, previous._result.advisory_speed) and
        (new.speed, new.advisory_speed) != (self._result.speed, self._result.advisory_speed)
        for (old, *_), (new, *_) in zip(previous._paths, paths, strict=True)):
      self._result = None
    if previous._winner is not None:
      self._winner = next((match.road for match, _, _, _ in paths
                           if same_directed_way(match.road, previous._winner)), None)
      if self._winner is not None:
        self._winner_since, self._winner_travel = previous._winner_since, previous._winner_travel

  def _set_roads(self, roads: tuple[Road, ...]):
    self._roads = roads
    self._connections = {}
    self._nodes = {}
    for road in roads:
      self._nodes[id(road)] = road_nodes(road)
      # Junctions can be interior nodes of a way, not just its endpoints.
      for node, along in self._nodes[id(road)]:
        for forward in allowed_directions(road):
          self._connections.setdefault(node, []).append((road, forward, along))

    self._set_continuations(roads)

    def refresh(previous: RoadMatch, fix: GpsFix) -> RoadMatch | None:
      old = previous.road
      same = next((road for road in roads if (road.way_id == old.way_id if old.way_id else road == old)
                   and road.geometry == old.geometry), None)
      projected = road_candidates((same,), fix, radius=TRACK_RADIUS, local_time=self._local_time) if same is not None else []
      return projected[0] if projected and projected[0].forward == previous.forward else None

    # Cached ways are replaced atomically. Retain only unchanged geometry and
    # direction, reprojecting both the accepted road and competing paths so new
    # speed tags apply immediately.
    if self.match is not None and self.fix is not None:
      self.match = refresh(self.match, self.fix)
      if self.match is None:
        self.fix = self._stop_anchor = None
    refreshed = []
    if self._path_fix is not None:
      for previous, score, since, travelled in self._paths:
        projected = refresh(previous, self._path_fix)
        if projected is not None:
          refreshed.append((projected, score, since, travelled))
    self._paths = refreshed
    self._branch_recovery = None

  def _set_continuations(self, roads: tuple[Road, ...]):
    """Offline speed continuity only; never manufacture intersection topology.

    The packed maps omit node IDs. Follow a unique end-to-start continuation
    with the same road identity/class and a shallow tangent change. Interior
    crossings, nearby parallel roads, ramps and ambiguous main-road forks do
    not qualify. Real node IDs always take precedence over this inference.
    """
    self._continuations = {}
    if not self._offline_continuity:
      return
    entries = {}
    ends = []
    for road in roads:
      highway = road.tags.get('highway', '')
      # Route references survive cosmetic name changes between packed ways
      # (e.g. Anthony Henday Drive NW -> Anthony Henday Drive, both ref 216).
      # Identity only groups candidates: shared endpoints, class, direction,
      # shallow tangents and a unique continuation are still required below.
      ref = road.tags.get('ref', '').strip().casefold()
      identity = ('', ref) if ref else (road.tags.get('name', '').strip().casefold(), '')
      if road.node_ids or highway not in ROAD_TYPES or highway.endswith('_link') or not any(identity):
        continue
      for forward in allowed_directions(road):
        points = road.geometry if forward else road.geometry[::-1]
        # OSM coordinates have seven decimal places; packing can add tiny noise.
        start, end = (tuple(round(v, 7) for v in p) for p in (points[0], points[-1]))
        headings = []
        for origin, neighbours in ((points[0], points[1:]), (points[-1], points[-2::-1])):
          for point in neighbours:
            x, y = offset_metres(*point, GpsFix(*origin, None, 0., 0.))
            if math.hypot(x, y) >= 1.:
              headings.append(math.degrees(math.atan2(x, y)))
              break
        if len(headings) != 2:
          continue
        entries.setdefault((start, highway, identity), []).append((road, forward, headings[0]))
        ends.append((road, forward, (end, highway, identity), (headings[1] + 180) % 360))
    for road, forward, key, heading in ends:
      options = [(other, direction) for other, direction, bearing in entries.get(key, ())
                 if other != road and abs((bearing - heading + 180) % 360 - 180) <= 15.]
      if len(options) == 1:
        self._continuations[id(road), forward] = options[0]

  def joined(self, previous: RoadMatch, current: RoadMatch) -> bool:
    """Only carry a speed selection along the same directed way or a direct continuation."""
    if previous.forward is None or current.forward is None:
      return False
    before, after = previous.road, current.road
    if before.way_id == after.way_id:
      return previous.forward == current.forward and (before is after or same_directed_way(before, after))
    if before.node_ids and after.node_ids:
      # A turn at a shared junction is not a continuation of the same stretch.
      return (before.node_ids[-1 if previous.forward else 0] == after.node_ids[0 if current.forward else -1] and
              previous.bearing is not None and current.bearing is not None and
              abs((current.bearing - previous.bearing + 180) % 360 - 180) <= 15.)
    return self._continuations.get((id(before), previous.forward)) == (after, current.forward)

  def _offline_progress(self, previous: RoadMatch, current: RoadMatch, maximum: float) -> float | None:
    if current.distance > 15 or current.heading_error is None or current.heading_error > 12:
      return None
    road, forward = previous.road, previous.forward
    distance = self._nodes[id(road)][-1][1] - previous.along if forward else previous.along
    visited = {id(road)}
    for _ in range(4):
      continuation = self._continuations.get((id(road), forward))
      if continuation is None or distance > maximum:
        return None
      road, forward = continuation
      if id(road) in visited:
        return None
      visited.add(id(road))
      length = self._nodes[id(road)][-1][1]
      if road == current.road and forward == current.forward:
        progress = distance + (current.along if forward else length - current.along)
        return progress if progress <= maximum else None
      distance += length
    return None

  @staticmethod
  def _lateral_offset(match: RoadMatch, fix: GpsFix) -> float:
    x, y = offset_metres(*match.position, fix)
    angle = math.radians(match.bearing)
    return -x * math.cos(angle) + y * math.sin(angle)

  @staticmethod
  def _heading_cost(match: RoadMatch, fix: GpsFix) -> float:
    cost = (match.heading_error / 8.) ** 2
    if fix.motion_bearing is not None:
      error = abs((match.bearing - fix.motion_bearing + 180) % 360 - 180)
      cost += .5 * (error / 8.) ** 2
    return cost

  def _observation(self, match: RoadMatch, fix: GpsFix) -> float:
    return .4 * (match.distance / max(5., fix.accuracy)) ** 2 + self._heading_cost(match, fix)

  def _recover_branch(self, best: RoadMatch, candidates: list[RoadMatch], fix: GpsFix, moved: float) -> RoadMatch | None:
    """Reconsider a recently passed fork only with sustained measured departure.

    Committing a path can discard a shallow exit before the lanes separate.
    Ordinary forward walking cannot return to that fork. A closer parallel
    road alone is not evidence: require shared topology, GPS AND motion heading
    agreement, and multiple advancing fixes along one outgoing branch.
    """
    alternatives = []
    if not fix.estimated and not fix.stationary and fix.motion_bearing is not None and best.distance > 20:
      maximum = min(400., max(40., fix.speed * 12.))
      best_motion_error = abs((best.bearing - fix.motion_bearing + 180) % 360 - 180)
      for current in candidates:
        if (current.road == best.road or current.distance > 8 or current.heading_error is None or
            current.heading_error > 5 or current.heading_error + 1 > best.heading_error):
          continue
        motion_error = abs((current.bearing - fix.motion_bearing + 180) % 360 - 180)
        if motion_error > 5 or motion_error + 1 > best_motion_error:
          continue
        # Both projections must be downstream of the SAME shared fork. Never
        # connect parallel roads by proximity or cross an incoming merge.
        behind = {node: (best.along - along) * (1 if best.forward else -1)
                  for node, along in self._nodes[id(best.road)]}
        for node, along in self._nodes[id(current.road)]:
          distance = (current.along - along) * (1 if current.forward else -1)
          if (node in behind and 0 <= behind[node] <= maximum and 0 <= distance <= maximum and
              abs(distance - behind[node]) <= max(15., fix.accuracy * 2)):
            alternatives.append(current)
            break
    previous = self._branch_recovery
    self._branch_recovery = None
    if len(alternatives) != 1:
      return None
    current = alternatives[0]
    since, travelled, count = fix.timestamp, 0., 1
    if previous is not None:
      match, last_fix, since, travelled, count = previous
      progress = self._progress(match, current, max(15., moved * 1.6 + 8.))
      if (current.road == match.road and current.forward == match.forward and progress is not None and progress > 0 and
          abs(progress - moved) <= max(6., moved * .3) and 0 < fix.timestamp - last_fix.timestamp <= GPS_MAX_AGE):
        travelled, count = travelled + moved, count + 1
      else:
        since, travelled, count = fix.timestamp, 0., 1
    self._branch_recovery = current, fix, since, travelled, count
    if count >= 3 and fix.timestamp - since >= 1. and travelled >= 30.:
      self._branch_recovery = None
      return current
    return None

  def _walk(self, candidates: list[RoadMatch], fix: GpsFix) -> RoadMatch | None:
    """Keep competing continuations; a nearer parallel ramp is not a shortcut.

    Score changes in cross-track offset, directed progress and heading. Absolute
    centreline distance has less weight: GPS bias and lane position can persist
    across a fork. Scores forget old evidence over three seconds.
    """
    previous_fix = self._path_fix
    dt = fix.timestamp - previous_fix.timestamp if previous_fix is not None else 0.
    moved = math.hypot(*offset_metres(fix.latitude, fix.longitude, previous_fix)) if previous_fix is not None else 0.
    if not 0 < dt <= GPS_MAX_AGE or moved > 75 * dt + 10:
      self._paths = []
      self._winner = None
      self._branch_recovery = None
    if (previous_fix is not None and fix.motion_epoch is not None and fix.motion_epoch == previous_fix.motion_epoch and
        fix.odometer is not None and previous_fix.odometer is not None):
      distance = fix.odometer - previous_fix.odometer
      if 0 <= distance <= 75 * dt + 10:
        moved = distance
    ranked = []
    plausible_motion = not self._paths
    minimum = min((p[1] for p in self._paths), default=0.)
    for current in candidates[:8]:
      if current.bearing is None or current.heading_error is None:
        continue
      x, y = offset_metres(*current.position, fix)
      angle = math.radians(current.bearing)
      if abs(x * math.sin(angle) + y * math.cos(angle)) > 3:
        continue  # do not walk beyond an endpoint by clamping to its last node
      observation = self._observation(current, fix)
      best = None
      for previous, score, since, travelled in self._paths:
        maximum = max(15., moved * 1.6 + 8.)
        if fix.motion_bearing is not None and previous.road != current.road:
          maximum = max(maximum, moved + 2 * fix.accuracy)
        progress = self._progress(previous, current, maximum)
        if progress is None or not -3 <= progress <= maximum:
          continue
        lateral_change = self._lateral_offset(current, fix) - self._lateral_offset(previous, previous_fix)
        allowance = max(4., moved * .25)
        if fix.motion_bearing is not None and previous_fix.motion_bearing is not None:
          allowance = max(allowance, min(15., fix.accuracy))
        plausible_motion |= abs(lateral_change) <= allowance
        history = min(3., score - minimum)
        cost = (math.exp(-dt / 3.) * history + observation + (lateral_change / 3.) ** 2 +
                ((progress - moved) / max(6., moved * .3)) ** 2)
        option = (current, cost, since, travelled + moved)
        if best is None or cost < best[1]:
          best = option
      if best is None and not self._paths:
        best = (current, observation, fix.timestamp, 0.)
      if best is not None:
        ranked.append(best)
    ranked.sort(key=lambda path: path[1])
    if not plausible_motion:
      ranked = []
    self._paths = ranked[:6]
    self._path_fix = fix
    if not ranked:
      self._winner = None
      self._branch_recovery = None
      return None
    best, score, since, travelled = ranked[0]
    recovered = self._recover_branch(best, candidates, fix, moved)
    if recovered is not None:
      self._paths = [(recovered, self._observation(recovered, fix), fix.timestamp, 0.)]
      self._winner = None
      return recovered
    walked = {(id(p[0].road), p[0].forward) for p in ranked}
    if any((id(c.road), c.forward) not in walked and c.bearing is not None and
           self._heading_cost(c, fix) + 1 < self._heading_cost(best, fix) for c in candidates):
      return None  # motion contradicts the connected paths; never force a match
    # Immediately before an ordinary packed-way boundary, the next way can
    # project to its first node beside the established current road. It is an
    # upcoming limit, not a competing branch. Exempt only that unique directed
    # continuation while it has zero progress, with no third candidate. Keep
    # the selected current road and its speed until the next way is entered.
    upcoming = None
    if (len(candidates) == 2 and self.match is not None and
        (best.road, best.forward) == (self.match.road, self.match.forward)):
      continuation = self._continuations.get((id(best.road), best.forward))
      for current in candidates:
        if (current.road, current.forward) == continuation:
          progress = current.along if current.forward else self._nodes[id(current.road)][-1][1] - current.along
          if progress <= .001:
            upcoming = current
    conflicts = [c for c in candidates if c is not upcoming and (c.speed, c.advisory_speed) != (best.speed, best.advisory_speed)]
    for other in conflicts:
      # An incoming ramp is not an alternative forward path at a merge.
      if ((id(other.road), other.forward) in walked and
          math.hypot(*offset_metres(*other.position, GpsFix(*best.position, None, 0., 0.))) < 1.5):
        return None  # still at the shared fork, before either branch is established
    if conflicts and moved < 3 and (best != candidates[0] or best.distance > 8 or best.heading_error > 15 or
                                    any(c.distance < best.distance + 3 for c in conflicts)):
      return None
    rivals = [p for p in ranked[1:] if p[0] is not upcoming and (p[0].speed, p[0].advisory_speed) != (best.speed, best.advisory_speed)]
    if rivals and (fix.timestamp - since < .5 or travelled < 5 or rivals[0][1] - score < .25):
      return None
    # Commit a branch after sustained separated evidence. Keeping defeated
    # branches indefinitely lets a later GPS offset jump back across a fork.
    if self._winner == best.road:
      self._winner_travel += moved
    else:
      self._winner, self._winner_since, self._winner_travel = best.road, fix.timestamp, 0.
    if (fix.timestamp - self._winner_since >= 1 and self._winner_travel >= 20 and
        (len(ranked) == 1 or ranked[1][1] - score >= 2.)):
      self._paths = [ranked[0]]
    return best

  def _progress(self, previous: RoadMatch, current: RoadMatch, maximum: float) -> float | None:
    if previous.forward is None or current.forward is None:
      return None
    if current.road == previous.road:
      return (current.along - previous.along) * (1 if previous.forward else -1) if current.forward == previous.forward else None
    if self._offline_continuity and not previous.road.node_ids and not current.road.node_ids:
      return self._offline_progress(previous, current, maximum)
    # A mapped ramp endpoint can lie beyond the physical merge. A lane change
    # may reach the incoming mainline before crossing that node. Allow only a
    # nearby, same-direction approach to ONE shared continuation with the same
    # legal limit; never bypass a ramp advisory, fork or unrelated parallel road.
    if (previous.road.tags.get('highway', '').endswith('_link') and
        not any(k == 'maxspeed' or k.startswith('maxspeed:') for k in previous.road.tags) and
        not current.road.tags.get('highway', '').endswith('_link') and current.speed is not None and
        current.distance <= 15 and current.heading_error is not None and current.heading_error <= 15):
      node, end = self._nodes[id(previous.road)][-1 if previous.forward else 0]
      remaining = (end - previous.along) * (1 if previous.forward else -1)
      entries = [(along - current.along) * (1 if current.forward else -1)
                 for key, along in self._nodes[id(current.road)] if key == node]
      exits = [(road, forward) for road, forward, along in self._connections[node]
               if (self._nodes[id(road)][-1][1] - along if forward else along) > .1]
      if (0 <= remaining <= 60 and len(exits) == 1 and
          road_speed(exits[0][0].tags, exits[0][1], local_time=self._local_time) == current.speed):
        for approach in entries:
          progress = remaining - approach
          if 0 <= approach <= 25 and -3 <= progress <= maximum:
            return progress
    # Connected short ways may be crossed between 1 Hz GPS fixes. Bound both
    # distance and hops; do not traverse an arbitrary route through a junction.
    pending = [(node, max(0., (along - previous.along) * (1 if previous.forward else -1)), 0)
               for node, along in self._nodes[id(previous.road)]
               if -0.1 <= (along - previous.along) * (1 if previous.forward else -1) <= maximum]
    visited = {}
    while pending:
      node, distance, hops = pending.pop()
      if distance > maximum or hops >= 4 or distance >= visited.get(node, math.inf):
        continue
      visited[node] = distance
      for road, forward, entry_along in self._connections.get(node, ()):
        if road == previous.road:
          continue
        if road == current.road and forward == current.forward:
          remaining = (current.along - entry_along) * (1 if forward else -1)
          progress = distance + remaining
          if remaining >= -0.1 and progress <= maximum:
            return progress
        for exit_node, exit_along in self._nodes[id(road)]:
          step = (exit_along - entry_along) * (1 if forward else -1)
          if 0 < step <= maximum - distance:
            pending.append((exit_node, distance + step, hops + 1))
    return None

  def merge_limit(self, match: RoadMatch, fix: GpsFix) -> tuple[float | None, float]:
    """Look ahead from an untagged ramp along one directed continuation only."""
    road, forward, along = match.road, match.forward, match.along
    maximum = min(250., max(40., fix.speed * 8.))
    distance = 0.
    visited = set()
    for _ in range(8):
      if (forward is None or not road.tags.get('highway', '').endswith('_link') or
          any(k == 'maxspeed' or k.startswith('maxspeed:') for k in road.tags) or id(road) in visited):
        return None, 0.
      visited.add(id(road))
      nodes = self._nodes[id(road)]
      length = nodes[-1][1]
      next_road = None
      for node, position in (nodes if forward else reversed(nodes)):
        step = (position - along) * (1 if forward else -1)
        if step < -.1:
          continue
        continuations = []
        if (length - position if forward else position) > .1:
          continuations.append((road, forward, position))
        for other, direction, entry in self._connections.get(node, ()):
          remaining = self._nodes[id(other)][-1][1] - entry if direction else entry
          if other != road and remaining > .1:
            continuations.append((other, direction, entry))
        if len(continuations) > 1:
          return None, 0.  # an interior junction is a fork too
        if continuations and continuations[0][0] != road:
          distance += max(0., step)
          next_road = continuations[0]
          break
      if next_road is None or distance > maximum:
        return None, 0.
      road, forward, along = next_road
      limit = road_speed(road.tags, forward, local_time=self._local_time)
      if limit is not None:
        return limit, distance
    return None, 0.

  def update(self, roads: tuple[Road, ...], fix: GpsFix, local_time: datetime | None = None) -> RoadMatch | None:
    # Aware datetime equality compares UTC instants. Crossing a timezone can
    # change a schedule at the same instant, so compare civil time and offset.
    retimed = ((local_time.isoformat() if local_time is not None else None) !=
               (self._local_time.isoformat() if self._local_time is not None else None))
    if retimed:
      self._local_time = local_time

      def retime(match):
        return (replace(match, speed=road_speed(match.road.tags, match.forward, local_time=local_time), local_time=local_time)
                if match is not None else None)

      # A clock boundary isn't new motion evidence. Refresh speeds in place,
      # including stationary/repeated fixes, preserving the established road.
      self.match, self._result = retime(self.match), retime(self._result)
      self._paths = [(retime(match), score, since, distance) for match, score, since, distance in self._paths]
      if self._branch_recovery is not None:
        previous, *rest = self._branch_recovery
        self._branch_recovery = (retime(previous), *rest)
    refreshed = roads is not self._roads
    if refreshed:
      self._set_roads(roads)
    if fix == self._processed:
      if refreshed and self._result is not None:
        old = self._result.road
        self._result = next((p[0] for p in self._paths if p[0].road.way_id == old.way_id and
                             p[0].road.geometry == old.geometry), None)
      if retimed and self._result is not None:
        # Previously equal limits can diverge at a school-zone boundary. A
        # repeated fix must not qualify a newly conflicting nearby road.
        candidates = road_candidates(roads, fix, radius=TRACK_RADIUS, local_time=local_time)
        best = self._result
        if any((c.speed, c.advisory_speed) != (best.speed, best.advisory_speed) and
               c.distance <= best.distance + 3 for c in candidates):
          self._result = None
      return self._result  # repeated polling is not new motion evidence
    self._processed = fix
    if self.fix is not None:
      dt = fix.timestamp - self.fix.timestamp
      travelled = math.hypot(*offset_metres(fix.latitude, fix.longitude, self.fix))
      if not 0 <= dt <= GPS_MAX_AGE or travelled > 75 * dt + 10:
        self.match = self.fix = None
        self._stop_anchor = None
    candidates = road_candidates(roads, fix, radius=TRACK_RADIUS, local_time=local_time)
    # An established connected path can survive a bounded lateral GPS offset.
    # Unconnected roads still need normal acquisition within 25 metres.
    maximum = max(15., fix.speed * GPS_MAX_AGE * 1.6 + 8.)
    candidates = [c for c in candidates if c.distance <= ACQUIRE_RADIUS or
                  (self.match is not None and c.heading_error is not None and c.heading_error <= 12 and
                   (fix.motion_bearing is not None or (fix.stationary and c.road == self.match.road)) and
                   self._progress(self.match, c, maximum) is not None)]
    if not fix.stationary:
      self._stop_anchor = None
    elif self.match is not None and fix.bearing is not None:
      # A fresh CAN standstill and bounded GPS drift preserve the established
      # road/direction through a stop. Never walk the anchor along noisy fixes.
      if self._stop_anchor is None:
        self._stop_anchor = self.fix
      stopped = next((c for c in candidates if c.road == self.match.road and c.forward == self.match.forward), None)
      drift = math.hypot(*offset_metres(fix.latitude, fix.longitude, self._stop_anchor))
      if stopped is not None and drift <= 12:
        self.match, self.fix, self._result = stopped, fix, stopped
        self._paths = [(stopped, 0., fix.timestamp, 0.)]
        self._path_fix = fix
        return stopped
      self.match = self.fix = self._stop_anchor = None
      self._result = self._path_fix = None
      self._paths = []
      return None
    result = self._walk(candidates, fix)
    if result is not None:
      self.match, self.fix = result, fix
    else:
      self._winner = None
    self._result = result
    return result


def fetch_roads(fix: GpsFix, *, endpoint: str = OVERPASS_URL) -> tuple[Road, ...]:
  query = f'[out:json][timeout:30][maxsize:16777216];way(around:{QUERY_RADIUS:.0f},{fix.latitude:.6f},{fix.longitude:.6f})'
  query += f'["highway"~"^({"|".join(ROAD_TYPES)})$"]->.roads;.roads out body geom;'
  started = time.monotonic()
  deadline = started + OVERPASS_RESPONSE_DEADLINE
  # One request at a time, bounded response size, no identifiers or route history.
  with requests.post(endpoint, data={"data": query}, timeout=(5., OVERPASS_READ_TIMEOUT), stream=True,
                     headers={"User-Agent": "boat-anchor-speed-limit/1.0 (https://github.com/gm1500/openpilot)"}) as response:
    headers_at = time.monotonic()
    response.raise_for_status()
    body = bytearray()
    for chunk in response.iter_content(65536):
      body.extend(chunk)
      if time.monotonic() > deadline:
        raise ValueError("OSM response deadline exceeded")
      if len(body) > MAX_RESPONSE_BYTES:
        raise ValueError("OSM response too large")
  from openpilot.common.swaglog import cloudlog
  cloudlog.event('mapd.road_response', endpoint=endpoint, bytes=len(body),
                 header_wait=round(headers_at - started, 2), body_time=round(time.monotonic() - headers_at, 2))
  data = json.loads(body)
  if not isinstance(data, dict) or "remark" in data or not isinstance(data.get("elements"), list):
    raise ValueError("Incomplete OSM response")
  roads = []
  for element in data["elements"]:
    tags = element.get("tags", {})
    if element.get("type") != "way" or tags.get("highway") not in ROAD_TYPES:
      continue
    geometry = tuple((float(point["lat"]), float(point["lon"])) for point in element.get("geometry", []))
    if len(geometry) < 2 or not all(math.isfinite(lat) and math.isfinite(lon) and -90 <= lat <= 90 and -180 <= lon <= 180 for lat, lon in geometry):
      continue
    if not all(isinstance(key, str) and isinstance(value, str) for key, value in tags.items()):
      continue
    nodes = element.get('nodes', [])
    node_ids = tuple(nodes) if len(nodes) == len(geometry) and all(isinstance(node, int) and node > 0 for node in nodes) else ()
    roads.append(Road(geometry, tags, int(element.get('id', 0)), node_ids))
  return tuple(roads)


def retry_after_seconds(error: Exception) -> float:
  response = getattr(error, 'response', None)
  value = response.headers.get('Retry-After') if response is not None else None
  if not isinstance(value, str):
    return 0.
  try:
    delay = float(value) if value.strip().isdigit() else parsedate_to_datetime(value).timestamp() - time.time()  # noqa: TID251
    return max(0., delay) if math.isfinite(delay) else 0.
  except (ValueError, TypeError, OverflowError):
    return 0.


class OSMSpeedLimit:
  """Match cached roads on the map thread; only downloads run in the background."""
  def __init__(self):
    from openpilot.selfdrive.mapd.speed_preview import SpeedPreviewer
    self._lock = threading.Lock()
    self._fix: GpsFix | None = None
    self._cache: tuple[tuple[Road, ...], GpsFix | None, float] = ((), None, -math.inf)
    self._zone_cache = ((), None, -math.inf)
    self._timed_roads = None
    self._has_timed_roads = False
    self._tracker = RoadTracker()
    self._offline_tracker = RoadTracker(offline_continuity=True)
    self._active_tracker: RoadTracker | None = None
    self._offline = OfflineWorker()
    self._offline_speed_inputs = (None, None)
    self._offline_speed_roads = ()
    self._offline_speed_candidates = ()
    self._offline_speed_selection = None
    self._offline_live_ids: set[int] = set()
    self.clock = ZoneClock()
    self._thread: threading.Thread | None = None
    self._wake = threading.Event()
    self._network_type: str | None = None
    self._network_generation = 0
    self.speed_match: RoadMatch | None = None
    self.no_speed_limit = False
    self.limit_start_ns = 0
    self._last_limit = None
    self.speed_source = 'none'
    self.zone_type = 'none'
    self.zone_source = ''
    self.preview = None
    self._previewer = SpeedPreviewer()

  def _offline_with_live_speeds(self, offline_roads: tuple[Road, ...], live_roads: tuple[Road, ...], fix: GpsFix) -> tuple[Road, ...]:
    if offline_roads is not self._offline_speed_inputs[0] or live_roads is not self._offline_speed_inputs[1]:
      live_counts, offline_counts = Counter(r.way_id for r in live_roads), Counter(r.way_id for r in offline_roads)
      live_by_id = {r.way_id: r for r in live_roads if r.way_id > 0 and live_counts[r.way_id] == offline_counts[r.way_id] == 1}
      candidates = []
      for road in offline_roads:
        live = live_by_id.get(road.way_id)
        overlap = None
        corrected = road
        if live is not None:
          identical = same_directed_way(live, road)
          if identical or (overlap := endpoint_overlap(road, live)) is not None:
            keys = {key for key in road.tags.keys() | live.tags.keys()
                    if key == 'maxspeed' or key.startswith('maxspeed:') or key in ('school_zone', 'hazard')}
            tags = {key: value for key, value in road.tags.items() if key not in keys}
            tags.update((key, live.tags[key]) for key in keys if key in live.tags)
            if tags != road.tags or not identical:
              # Keep raw conditions/removals. A verified endpoint edit uses the
              # fresh shape, so preview cannot follow the discarded old tail.
              # No live node IDs are grafted onto the offline junction graph.
              corrected = replace(road, tags=tags, geometry=road.geometry if identical else live.geometry, node_ids=road.node_ids if identical else ())
        lower, upper = -math.inf, math.inf
        if overlap is not None:
          if any(round(a, 7) != round(b, 7) for a, b in zip(road.geometry[0], live.geometry[0], strict=True)):
            lower = 3.
          if any(round(a, 7) != round(b, 7) for a, b in zip(road.geometry[-1], live.geometry[-1], strict=True)):
            upper = road_nodes(overlap)[-1][1] - 3.
        candidates.append((corrected, overlap, lower, upper))
      self._offline_speed_inputs = offline_roads, live_roads
      self._offline_speed_candidates = tuple(candidates)
      self._offline_speed_selection = None

    selected = []
    for _corrected, overlap, lower, upper in self._offline_speed_candidates:
      matches = road_candidates((overlap,), fix) if overlap is not None and fix.bearing is not None else []
      # A clamped edited endpoint is not evidence of shared coverage. Recheck
      # every fix in either direction; unchanged endpoints keep normal matching.
      selected.append(overlap is None or bool(matches and lower < matches[0].along < upper))
    selection = tuple(selected)
    if selection != self._offline_speed_selection:
      self._offline_speed_roads = tuple(candidate[0] if use else road
                                       for road, candidate, use in zip(offline_roads, self._offline_speed_candidates, selection, strict=True))
      self._offline_live_ids = {road.way_id for road, combined in zip(offline_roads, self._offline_speed_roads, strict=True) if combined is not road}
      self._offline_speed_selection = selection
    return self._offline_speed_roads

  def update_network(self, network_type: str):
    # Signal-strength changes are not a new connection. A Wi-Fi/cellular
    # handoff can recover a failed request without waiting out the old backoff.
    with self._lock:
      changed = network_type != self._network_type
      self._network_type = network_type
      if changed and network_type != 'none':
        self._network_generation += 1
    if changed:
      self._wake.set()

  def update(self, fix: GpsFix | None, now: float, *, advance=False, prediction=None) -> tuple[GpsFix, float | None, float | None, float] | None:
    previous = self.speed_match
    self.speed_match = None
    self.no_speed_limit = False
    self.speed_source = 'none'
    self.zone_type = 'none'
    self.zone_source = ''
    self.preview = None
    if fix is not None and (fix.speed < 0 or not 0 <= now - fix.timestamp <= GPS_MAX_AGE):
      fix = None  # reverse heading is retained by MapPosition, not walked as a forward road path
    with self._lock:
      changed = fix != self._fix
      self._fix = fix
      roads, centre, fetched_at = self._cache
      zones, zone_centre, zones_at = self._zone_cache
    if changed:
      self._wake.set()
    if fix is None:
      self._tracker.reset()
      self._offline_tracker.reset()
      self._active_tracker = None
      return None
    # Start only after the process has forked, on-road with a valid fix.
    if self._thread is None or not self._thread.is_alive():
      self._thread = threading.Thread(target=self._run, name="osm-fetch", daemon=True)
      self._thread.start()
    distance = math.hypot(*offset_metres(fix.latitude, fix.longitude, centre)) if centre is not None else math.inf
    offline_roads = self._offline.update(fix, now)
    using_offline = now - fetched_at >= CACHE_TTL or distance >= QUERY_RADIUS - 50
    tracker = self._offline_tracker if using_offline else self._tracker
    # A fetch may complete just after the caller sampled `now`, before this
    # snapshot was read. Its internal completion timestamp is still fresh.
    if using_offline:
      if offline_roads is None:
        self._tracker.reset()
        self._offline_tracker.reset()
        self._active_tracker = None
        return None
      # The live coverage circle can expire before the fetched way's geometry
      # ends. Reconcile raw speed tags and verified endpoint edits; offline
      # coverage and the live ten-minute TTL still apply. Never add node IDs.
      roads = self._offline_with_live_speeds(offline_roads, roads if now - fetched_at < CACHE_TTL else (), fix)
    # Publish the current match in this mapd cycle. No asynchronous grace period
    # or previous-limit hold is needed when GPS heading changes through a turn.
    # Ordinary roads don't need timezone work. Timed roads anywhere in the
    # world use the same evaluator; no city-specific hours or UTC offset.
    if roads is not self._timed_roads:
      self._timed_roads = roads
      self._has_timed_roads = any(key.startswith('maxspeed:') and key.endswith(':conditional') for road in roads for key in road.tags)
    local_time = self.clock.local_time(fix, now) if self._has_timed_roads else None
    if local_time is not None:
      local_time = local_time.replace(second=0, microsecond=0)
    if tracker is not self._active_tracker:
      if self._active_tracker is not None:
        tracker.inherit(self._active_tracker, roads, fix, local_time)
        self._active_tracker.reset()
      else:
        tracker.reset()
      self._active_tracker = tracker
    match = tracker.update(roads, fix, local_time)
    gps_time = fix.gps_timestamp if fix.estimated else fix.timestamp
    self.speed_match = match
    if match is not None:
      self.speed_source = 'offline' if using_offline else 'live'
      if using_offline and match.road.way_id in self._offline_live_ids:
        self.speed_source = 'offline+live'
    speed = match.speed if match is not None else None
    advisory = match.advisory_speed if match is not None else None
    unresolved = match is not None and speed is None and any(k.startswith('maxspeed:') and k.endswith(':conditional') and
                                                             not k.startswith('maxspeed:advisory:') for k in match.road.tags)
    if unresolved:
      advisory = None  # an unresolved legal restriction must not become advisory cruise
    restriction = None
    if match is not None and zone_centre is not None:
      in_coverage = math.hypot(*offset_metres(fix.latitude, fix.longitude, zone_centre)) < ZONE_RADIUS - 50
      if in_coverage:
        restriction = zone_limit(zones, match, self.clock.utc(now), now - zones_at < ZONE_TTL)
    ahead = 0.
    if not advance and match is not None and speed is None and advisory is None and restriction is None:
      speed, ahead = tracker.merge_limit(match, fix)
    if advance and restriction is None and not unresolved and 0 <= now - gps_time <= GPS_MAX_AGE:
      self.preview = self._previewer.update(tracker, match, fix, prediction)
    if match is not None and speed is not None and ahead == 0.:
      self.zone_type = road_zone(match.road.tags, match.forward, match.local_time)
    if restriction is not None:
      self.zone_source = restriction.source
      # Municipal restrictions may lower the resolved legal limit, never relax
      # a lower OSM restriction. Unknown OSM conditions remain unresolved.
      if restriction.speed is None or unresolved:
        speed = advisory = None
        self.zone_type = 'none'
      elif speed is None or restriction.speed <= speed:
        speed, advisory, ahead = restriction.speed, None, 0.
        self.zone_type = restriction.kind
    # A failed lookup, unsupported speed tags and unresolved restrictions are
    # all unknown. Only a positive current-road match can select the menu speed.
    if match is not None and match.road.way_id > 0 and match.forward is not None:
      tags = match.road.tags
      self.no_speed_limit = (speed is None and advisory is None and restriction is None and
                             tags.get('maxspeed', 'none') == 'none' and not any(k.startswith('maxspeed:') for k in tags) and
                             tags.get('school_zone') != 'yes' and tags.get('hazard') != 'school_zone')
    # Keep a run identifier across publisher cycles so a missed intermediate
    # way cannot carry an override over a different or unknown limit.
    if speed is None or ahead or match is None or not match.road.way_id:
      self.limit_start_ns = 0
    elif (not self.limit_start_ns or previous is None or speed != self._last_limit or
          not tracker.joined(previous, match)):
      self.limit_start_ns = int(now * 1e9)
    self._last_limit = speed
    return fix, speed, advisory, ahead

  def _run(self):
    from openpilot.common.realtime import drop_realtime
    from openpilot.common.swaglog import cloudlog
    drop_realtime()
    next_query = next_zone_query = 0.
    zone_retry = QUERY_INTERVAL
    retry_interval = QUERY_INTERVAL
    network_generation = 0
    last_query = last_zone_query = -math.inf
    query_failed = zone_failed = False
    road_retry_not_before = zone_retry_not_before = 0.
    endpoint_index = 0
    while True:
      now = time.monotonic()
      with self._lock:
        fix = self._fix
        _, centre, fetched_at = self._cache
        _, zone_centre, zones_at = self._zone_cache
        network_changed = network_generation != self._network_generation
        network_generation = self._network_generation
      if network_changed:
        if query_failed:
          next_query = max(road_retry_not_before, min(next_query, last_query + NETWORK_RETRY_INTERVAL))
          retry_interval = QUERY_INTERVAL
        if zone_failed:
          next_zone_query = max(zone_retry_not_before, min(next_zone_query, last_zone_query + NETWORK_RETRY_INTERVAL))
          zone_retry = QUERY_INTERVAL
      if fix is not None and 0 <= now - fix.timestamp <= GPS_MAX_AGE:
        distance = math.hypot(*offset_metres(fix.latitude, fix.longitude, centre)) if centre is not None else math.inf
        if now >= next_query and (distance >= 700 or now - fetched_at >= CACHE_TTL):
          query_started = time.monotonic()
          endpoint = OVERPASS_ENDPOINTS[endpoint_index]
          cloudlog.event('mapd.road_request', endpoint=endpoint, network=self._network_type)
          try:
            with map_download_priority():
              roads = fetch_roads(fix, endpoint=endpoint)
          except (requests.RequestException, ValueError, KeyError, TypeError, AttributeError) as error:
            # Keep the previous bounded cache; log no coordinates or response bodies.
            failed_at = time.monotonic()
            road_retry_not_before = failed_at + retry_after_seconds(error)
            next_query = max(road_retry_not_before, failed_at + retry_interval)
            status = getattr(getattr(error, 'response', None), 'status_code', None)
            cloudlog.event('mapd.road_request_failed', endpoint=endpoint, error=type(error).__name__,
                           status_code=status, duration=round(failed_at - query_started, 2), retry_in=round(next_query - failed_at, 2))
            # Change host only for the next scheduled attempt. Keep one bounded
            # request per cycle, the existing backoff and any Retry-After, and
            # never route around rate limits, access errors or invalid data.
            if isinstance(error, requests.Timeout) or status in (502, 503, 504):
              endpoint_index = (endpoint_index + 1) % len(OVERPASS_ENDPOINTS)
            query_failed = True
            retry_interval = min(MAX_RETRY_INTERVAL, retry_interval * 2)
          else:
            fetched_at = time.monotonic()
            with self._lock:
              self._cache = roads, fix, fetched_at
            retry_interval = QUERY_INTERVAL
            query_failed = False
            # A slow response already used the refresh interval. If the car
            # has moved 700 m, fetch at its new position without another 30 s wait.
            next_query = max(fetched_at, query_started + QUERY_INTERVAL)
            cloudlog.event('mapd.roads_fetched', endpoint=endpoint, roads=len(roads), duration=round(fetched_at - query_started, 2))
          last_query = time.monotonic()
        # Road I/O may take tens of seconds. Use a fresh fix for municipal data.
        with self._lock:
          fix = self._fix
        now = time.monotonic()
        if fix is None or not 0 <= now - fix.timestamp <= GPS_MAX_AGE:
          self._wake.wait(0.2)
          self._wake.clear()
          continue
        zone_distance = math.hypot(*offset_metres(fix.latitude, fix.longitude, zone_centre)) if zone_centre is not None else math.inf
        if now >= next_zone_query and (zone_distance >= 700 or now - zones_at >= ZONE_TTL):
          try:
            with map_download_priority():
              zones = fetch_zones(fix)
          except (requests.RequestException, ValueError, KeyError, TypeError, AttributeError) as error:
            cloudlog.warning(f"Municipal speed zones unavailable: {type(error).__name__}")
            zone_failed = True
            failed_at = time.monotonic()
            zone_retry_not_before = failed_at + retry_after_seconds(error)
            next_zone_query = max(zone_retry_not_before, failed_at + zone_retry)
            zone_retry = min(MAX_RETRY_INTERVAL, zone_retry * 2)
          else:
            zones_at = time.monotonic()
            with self._lock:
              self._zone_cache = zones, fix, zones_at
            zone_retry = QUERY_INTERVAL
            zone_failed = False
            next_zone_query = zones_at + QUERY_INTERVAL
          last_zone_query = time.monotonic()
      self._wake.wait(0.2)
      self._wake.clear()
