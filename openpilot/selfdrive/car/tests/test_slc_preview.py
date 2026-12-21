from dataclasses import replace

import pytest

from opendbc.car.structs import car
from openpilot.cereal import log
from openpilot.selfdrive.car.cruise import VCruiseHelper
from openpilot.selfdrive.car.map_cruise import MapPreview, read_map_preview, read_map_speed
from openpilot.selfdrive.car.slc_settings import SLCSettings


class Drive:
  def __init__(self, **settings):
    self.helper = VCruiseHelper(car.CarParams(openpilotLongitudinalControl=True))
    self.cs = car.CarState(vEgo=20., cruiseState={'available': True})
    self.helper.initialize_v_cruise(self.cs, 120)
    self.now = 100.
    self.settings = SLCSettings(advance=True, **settings)
    self.speed = 100.
    self.preview = None
    self.enabled = True
    self.map_enabled = True
    self.gps = None
    self.tick()

  def tick(self, count=1):
    for _ in range(count):
      self.now += .01
      self.helper.update_v_cruise(self.cs, self.enabled, True, map_enabled=self.map_enabled,
        map_speed=self.speed / 3.6 if self.speed is not None else None,
        map_gps_time=self.now if self.gps is None else self.gps, now=self.now,
        slc_settings=self.settings,
        map_preview=self.preview)

  def approach(self, speed=70.):
    self.preview = MapPreview(speed / 3.6, 100., 2)
    self.tick()

  @property
  def target(self):
    return self.helper.v_cruise_kph


@pytest.mark.parametrize('distance', [0., 50., 100., 800., 1000.])
def test_visible_lower_limit_applies_immediately_at_any_qualified_distance(distance):
  d = Drive()
  d.preview = MapPreview(70 / 3.6, distance, 2)
  d.tick()
  assert d.target == 70
  assert d.speed == 100  # The current road and upcoming limit stay distinct.
  assert d.helper.map_cruise.preview_speed_ms is not None
  d.speed, d.preview = 70., None
  d.tick()
  assert d.target == 70
  assert d.helper.map_cruise.preview_speed_ms is None


def test_higher_limit_above_menu_waits_for_road_entry():
  d = Drive()
  d.approach(130.)
  assert d.target == 100
  assert d.helper.map_cruise.preview_speed_ms is None
  d.speed, d.preview = 130., None
  d.tick()
  assert d.target == 130


def test_preview_alone_never_raises_set_on_unmatched_road():
  d = Drive()
  d.speed = None
  d.approach(110.)
  assert d.target == 100
  d.approach(80.)
  assert d.target == 80
  d.preview = None
  d.tick()
  assert d.target == 80
  d.speed = 120.
  d.tick()
  assert d.target == 120


def test_advance_offset_and_advisory_use_one_ceiling():
  d = Drive(offset_value=5)
  assert d.target == 105
  d.preview = MapPreview(70/3.6, 75., 12, advisory=True)
  d.tick()
  assert d.target == 75
  assert d.helper.map_cruise.preview_speed_ms == pytest.approx(70/3.6)
  assert d.helper.map_cruise.preview_advisory
  d.settings = replace(d.settings, offset_type=1, offset_value=-10)
  d.tick()
  assert d.target == 63


def test_preview_does_not_initialize_cruise():
  d = Drive()
  d.helper = VCruiseHelper(car.CarParams(openpilotLongitudinalControl=True))
  d.approach(60.)
  assert d.helper.map_cruise.target_kph == 60
  assert not d.helper.v_cruise_initialized


@pytest.mark.parametrize('issue', ['off', 'invalid_way', 'stale', 'reversed', 'missing'])
def test_unusable_preview_does_not_apply_an_early_lower_limit(issue):
  d = Drive()
  d.preview = MapPreview(70 / 3.6, 20., 2)
  if issue == 'off':
    d.settings = replace(d.settings, advance=False)
  elif issue == 'invalid_way':
    d.preview = replace(d.preview, way_id=0)
  elif issue == 'stale':
    d.gps = d.now - 3.1
  elif issue == 'reversed':
    d.gps = d.now - .1
  else:
    d.preview = None
  d.tick()
  assert d.target == 100
  assert d.helper.map_cruise.preview_speed_ms is None
  # A fresh current-road match does not depend on earlier preview history.
  d.speed, d.preview, d.gps = 70., None, None
  d.tick()
  assert d.target == 70


def test_fresh_preview_applies_on_first_frame_with_unchanged_gps():
  d = Drive()
  d.gps = d.now
  d.preview = MapPreview(70 / 3.6, 800., 2)
  d.tick()
  assert d.target == 70
  assert d.helper.map_cruise.preview_speed_ms is not None


@pytest.mark.parametrize('speed', [8., 70., 145.])
def test_wire_fields_can_preview_unknown_current_road_without_changing_display(speed):
  packet = log.Event.new_message(valid=True, logMonoTime=int(100e9))
  msg = packet.init('mapSpeedLimit')
  msg.gpsMonoTime = int(100e9)
  msg.headingValid = True
  msg.nextSpeedLimitValid = True
  msg.nextSpeedLimit = speed / 3.6
  msg.nextSpeedLimitDistance = 80
  msg.nextSpeedLimitWayId = 2
  msg.matchedWayId = 1
  class SM(dict):
    pass
  with log.Event.from_bytes(packet.to_bytes()) as decoded:
    sm = SM(mapSpeedLimit=decoded.mapSpeedLimit)
    sm.valid = {'mapSpeedLimit': True}
    sm.logMonoTime = {'mapSpeedLimit': int(100e9)}
    sm.recv_time = {'mapSpeedLimit': 100.}
    assert read_map_speed(sm, 100.)[0] is None
    assert read_map_preview(sm, 100.).way_id == 2
    assert read_map_preview(sm, 101.) is None
    sm.valid['mapSpeedLimit'] = False
    assert read_map_preview(sm, 100.) is None


@pytest.mark.parametrize('issue', ['default_fields', 'wrong_heading', 'unknown_way', 'nan_speed', 'nan_distance',
                                   'far_distance', 'stale_gps', 'future_gps'])
def test_preview_reader_rejects_unusable_inputs(issue):
  packet = log.Event.new_message(valid=True, logMonoTime=int(100e9))
  m = packet.init('mapSpeedLimit')
  m.gpsMonoTime = m.positionMonoTime = int(100e9)
  m.headingValid = m.positionEstimated = m.nextSpeedLimitValid = True
  m.nextSpeedLimit = 70 / 3.6
  m.nextSpeedLimitDistance, m.nextSpeedLimitWayId = 40., 2
  field, value = {
    'default_fields': ('nextSpeedLimitValid', False),
    'wrong_heading': ('headingValid', False),
    'unknown_way': ('nextSpeedLimitWayId', 0),
    'nan_speed': ('nextSpeedLimit', float('nan')),
    'nan_distance': ('nextSpeedLimitDistance', float('nan')),
    'far_distance': ('nextSpeedLimitDistance', 1001.),
    'stale_gps': ('gpsMonoTime', int(96e9)),
    'future_gps': ('gpsMonoTime', int(101e9)),
  }[issue]
  setattr(m, field, value)
  class SM(dict):
    pass
  sm = SM(mapSpeedLimit=m)
  sm.valid = {'mapSpeedLimit': True}
  sm.logMonoTime = {'mapSpeedLimit': int(100e9)}
  sm.recv_time = {'mapSpeedLimit': 100.}
  assert read_map_preview(sm, 100.) is None


@pytest.mark.parametrize('interruption', ['preview', 'full-gap', 'low-speed'])
def test_preview_does_not_revert_to_old_sign_during_brief_interruption(interruption):
  d = Drive()
  d.approach(70.)
  d.cs.vEgo = 90 / 3.6
  d.helper.initialize_v_cruise(d.cs, 120)
  preview = d.preview
  if interruption == 'full-gap':
    d.speed = d.preview = None
    d.tick(20)
    assert d.helper.map_cruise.preview_speed_ms is None
    assert d.helper.map_cruise.target_kph is None
    assert d.target == 90
  d.speed = 100.
  if interruption == 'low-speed':
    d.cs.vEgo = 1.9
  else:
    d.preview = None
  d.tick(20)
  assert d.target == 90
  assert d.helper.map_cruise.preview_speed_ms == pytest.approx(70 / 3.6)
  d.cs.vEgo, d.preview = 90 / 3.6, preview
  d.tick()
  d.speed, d.preview = 70., None
  d.tick()
  assert d.target == 90
  assert d.helper.map_cruise.preview_speed_ms is None


@pytest.mark.parametrize('reason,expected', [('expired', 100), ('disabled', 100), ('different road speed', 60),
                                              ('new preview', 50), ('SLC off', 70)])
def test_preview_hold_expires_and_never_masks_a_different_limit(reason, expected):
  d = Drive()
  d.approach()
  d.preview = None
  d.tick(20)
  assert d.target == 70
  if reason == 'expired':
    d.tick(40)
  elif reason == 'disabled':
    d.settings = replace(d.settings, advance=False)
  elif reason == 'different road speed':
    d.speed = 60.
  elif reason == 'new preview':
    d.preview = MapPreview(50 / 3.6, 30., 3)
  else:
    d.map_enabled = False
  d.tick()
  assert d.target == expected
  assert (d.helper.map_cruise.preview_speed_ms is not None) == (reason == 'new preview')
