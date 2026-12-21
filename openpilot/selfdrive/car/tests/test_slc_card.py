from types import SimpleNamespace
from unittest.mock import patch

import pytest

from opendbc.car.structs import car
from openpilot.cereal import messaging
from openpilot.selfdrive.car import card
from openpilot.selfdrive.car.cruise import VCruiseHelper
from openpilot.selfdrive.car.slc_settings import SLCSettings


class ReplayInputs(dict):
  def update(self, timeout):
    self.frame += 1


@pytest.fixture
def card_replay():
  """Exercise the actual card publishers, replacing only CAN, sockets and vehicle interfaces."""
  packet = messaging.new_message('mapSpeedLimit', valid=True, logMonoTime=int(100e9))
  msg = packet.mapSpeedLimit
  msg.headingValid, msg.gpsMonoTime, msg.speedLimit = True, packet.logMonoTime, 110/3.6
  msg.nextSpeedLimitValid, msg.nextSpeedLimitWayId = True, 12
  msg.nextSpeedLimit, msg.nextSpeedLimitDistance, msg.nextSpeedLimitAdvisory = 70/3.6, 80., True
  cs = car.CarState(canValid=True, vEgo=105/3.6, cruiseState={'available': True})
  service = card.Car.__new__(card.Car)
  service.sm = ReplayInputs(mapSpeedLimit=msg, carControl=car.CarControl(enabled=True))
  service.sm.all_checks = lambda services: True
  service.sm.seen = {'mapSpeedLimit': True}
  service.sm.valid = service.sm.seen.copy()
  service.sm.logMonoTime, service.sm.frame = {'mapSpeedLimit': packet.logMonoTime}, 0
  published = {}
  service.pm = SimpleNamespace(send=lambda name, event: published.update({name: messaging.log_from_bytes(event.to_bytes())}))
  service.CI, service.RI = SimpleNamespace(update=lambda data: cs), SimpleNamespace(update=lambda data: None)
  service.can_sock, service.can_rcv_cum_timeout_counter, service.rk = None, 0, SimpleNamespace(remaining=0.)
  service.CS_prev, service.CC_prev = cs, car.CarControl()
  service.last_actuators_output = car.CarControl.Actuators()
  service.is_metric, service.map_cruise_enabled, service.initial_cruise_speed = True, True, 120
  service.slc_settings, service._last_map_status = SLCSettings(offset_value=5, advance=True), None
  service.v_cruise_helper = VCruiseHelper(car.CarParams(openpilotLongitudinalControl=True))

  def step(now):
    can = messaging.new_message('can', 0, logMonoTime=int(now*1e9))
    with patch.object(card, 'REPLAY', True), patch.object(messaging, 'drain_sock_raw', return_value=[can.to_bytes()]):
      service.state_publish(*service.state_update())
    service.CC_prev = service.sm['carControl']
    state = published['mapCruiseState'].mapCruiseState
    output = published['carState'].carState
    assert output.vCruise == output.vCruiseCluster == pytest.approx(state.setSpeed * 3.6)
    return state, output.vCruise

  return service, cs, msg, step


def test_first_engagement_and_map_loss_publish_matching_cruise_and_ui_state(card_replay):
  service, cs, msg, step = card_replay
  cs.vEgo = 65 / 3.6
  state, applied = step(100.)
  assert applied == 75 and state.state == 'active'
  assert state.previewValid and state.previewAdvisory
  assert state.targetSpeed * 3.6 == pytest.approx(75)
  assert state.previewSpeed * 3.6 == pytest.approx(70)
  state, applied = step(101.)
  assert applied == 75 and state.state == 'waiting'
  assert not state.previewValid and state.targetSpeed == 0.
  msg.nextSpeedLimitValid = False
  msg.gpsMonoTime = service.sm.logMonoTime['mapSpeedLimit'] = int(102e9)
  # mapd also publishes a legacy projected highway limit for untagged ramps.
  # That prediction must not release a lower cap before the merge.
  msg.distanceAhead = 120.
  state, applied = step(102.)
  assert applied == 75 and state.state == 'waiting'
  msg.distanceAhead = 0.
  state, applied = step(102.1)
  assert applied == 115 and state.state == 'active'


@pytest.mark.parametrize('speed,expected', [(60, 75), (75, 75), (90, 90), (125, 125), (150, 145)])
def test_set_compares_speed_with_existing_preview_then_obeys_new_reduction(card_replay, speed, expected):
  _, cs, msg, step = card_replay
  cs.vEgo = speed / 3.6
  cs.buttonEvents = [car.CarState.ButtonEvent(type='decelCruise', pressed=False)]
  state, applied = step(100.)
  assert applied == expected and state.driverSpeedOverride == (expected > 75)
  assert state.targetSpeed * 3.6 == pytest.approx(75)
  assert state.previewValid and state.previewSpeed * 3.6 == pytest.approx(70)
  cs.buttonEvents = []
  cs.vEgo = 95 / 3.6
  msg.nextSpeedLimitDistance = 50.
  state, applied = step(100.1)
  assert applied == expected and state.state == ('paused' if expected > 75 else 'active')
  msg.nextSpeedLimit = 60 / 3.6
  state, applied = step(100.2)
  assert applied == 65 and state.state == 'active' and not state.driverSpeedOverride


@pytest.mark.parametrize('menu,speed,expected', [(120, 60, 70), (120, 90, 90), (60, 55, 60), (60, 90, 90)])
def test_set_with_preview_only_uses_lower_of_menu_and_preview_before_speed_comparison(card_replay, menu, speed, expected):
  service, cs, msg, step = card_replay
  service.slc_settings = SLCSettings(advance=True)
  service.initial_cruise_speed = menu
  msg.speedLimit = 0.
  cs.vEgo = speed / 3.6
  assert step(100.)[1] == expected
  assert step(100.1)[1] == expected
  msg.speedLimit, msg.nextSpeedLimitValid = 70 / 3.6, False
  assert step(100.2)[1] == 70


def test_held_increase_during_map_loss_survives_recovery_and_serializes(card_replay):
  # The 100 km/h limit vanished during a + hold. Publishing driverSpeedOverride
  # on recovery used to crash card because np.clip leaked a NumPy boolean.
  service, cs, msg, step = card_replay
  cs.vEgo = 90 / 3.6
  service.slc_settings = SLCSettings(advance=True)
  msg.speedLimit, msg.nextSpeedLimitValid = 100 / 3.6, False
  state, applied = step(100.)
  assert applied == 100 and not state.driverSpeedOverride

  for tick in range(1, 146):
    now = 100. + tick / 100
    msg.gpsMonoTime = service.sm.logMonoTime['mapSpeedLimit'] = int(now * 1e9)
    service.sm.valid['mapSpeedLimit'] = not 14 <= tick < 134
    cs.buttonEvents = [car.CarState.ButtonEvent(type='accelCruise', pressed=tick == 1)] if tick in (1, 121) else []
    state, applied = step(now)
    assert applied == (100 if tick < 51 else 105 if tick < 101 else 110)
    if 14 <= tick < 134:
      assert state.state == 'waiting'
  assert state.driverSpeedOverride and state.state == 'paused'
  assert state.targetSpeed * 3.6 == pytest.approx(100)
  assert state.adjustingSpeed == 0.

  msg.speedLimit = 80 / 3.6
  state, applied = step(101.5)
  assert applied == 80 and not state.driverSpeedOverride and state.state == 'active'


@pytest.mark.parametrize('button,expected', [('accelCruise', 101), ('decelCruise', 99)])
def test_live_map_taps_publish_native_override_in_both_directions(card_replay, button, expected):
  service, cs, msg, step = card_replay
  cs.vEgo = 85 / 3.6
  service.slc_settings = SLCSettings()
  msg.speedLimit = 100 / 3.6
  step(100.)
  for i, pressed in enumerate((True, False), 1):
    cs.buttonEvents = [car.CarState.ButtonEvent(type=button, pressed=pressed)]
    step(100. + i / 100)
  cs.buttonEvents = []
  state, applied = step(100.03)
  assert applied == expected and state.driverSpeedOverride
  assert type(service.v_cruise_helper.map_cruise.driver_speed_override) is bool


def tap(cs, step, button, now):
  for pressed in (True, False):
    cs.buttonEvents = [car.CarState.ButtonEvent(type=button, pressed=pressed)]
    now += .01
    step(now)
  cs.buttonEvents = []
  return step(now + .01)


@pytest.mark.parametrize('button,same_run,expected', [
  ('accelCruise', True, 101),
  ('decelCruise', True, 99),
  ('accelCruise', False, 101),
  ('decelCruise', False, 99),
])
def test_same_limit_preserves_adjustments_across_way_and_match_changes(card_replay, button, same_run, expected):
  service, cs, msg, step = card_replay
  service.slc_settings = SLCSettings()
  msg.speedLimit, msg.nextSpeedLimitValid = 100 / 3.6, False
  cs.vEgo = 90 / 3.6
  msg.matchedWayId, msg.limitStartMonoTime = 30, int(99e9)
  assert step(100.)[1] == 100
  state, applied = tap(cs, step, button, 100.)
  assert state.driverSpeedOverride and applied == (101 if button == 'accelCruise' else 99)
  msg.matchedWayId = 31
  if not same_run:
    msg.limitStartMonoTime = int(100e9)
  state, applied = step(100.1)
  assert applied == expected and state.driverSpeedOverride
  msg.speedLimit = 120 / 3.6
  state, applied = step(100.2)
  assert applied == 120 and not state.driverSpeedOverride


def test_menu_changes_do_not_move_set_during_untagged_or_invalid_gaps(card_replay):
  service, cs, msg, step = card_replay
  service.slc_settings = SLCSettings(offset_value=5)
  cs.vEgo = 60 / 3.6
  msg.speedLimit, msg.nextSpeedLimitValid, msg.matchedWayId = 70 / 3.6, False, 30
  assert step(100.)[1] == 75
  msg.speedLimit = 0.
  assert step(100.1)[1] == 75  # unresolved restriction
  msg.noSpeedLimit = True
  msg.positionEstimated, msg.positionMonoTime = True, int(100.1e9)
  assert step(100.2)[1] == 75
  msg.positionEstimated, msg.matchedWayId = False, 0
  assert step(100.3)[1] == 75
  msg.matchedWayId = 31
  state, applied = step(100.4)
  assert applied == 75 and state.state == 'waiting' and state.targetSpeed == 0. and not state.driverSpeedOverride
  service.sm.valid['mapSpeedLimit'] = False
  state, applied = step(100.45)
  assert state.state == 'waiting' and applied == 75
  service.sm.valid['mapSpeedLimit'] = True
  service.initial_cruise_speed = 95
  assert step(100.5)[1] == 75
  assert tap(cs, step, 'accelCruise', 100.5)[1] == 76
  msg.speedLimit, msg.noSpeedLimit = 100 / 3.6, False
  state, applied = step(100.6)
  assert applied == 105 and not state.driverSpeedOverride


def test_fresh_limit_after_advisory_engagement_replaces_set(card_replay):
  service, cs, msg, step = card_replay
  service.slc_settings = SLCSettings()
  cs.vEgo = 77 / 3.6
  msg.speedLimit, msg.advisorySpeed, msg.nextSpeedLimitValid = 0., 50 / 3.6, False
  assert step(100.)[1] == 77
  assert tap(cs, step, 'accelCruise', 100.)[1] == 78
  msg.speedLimit = 100 / 3.6
  cs.gasPressed = True
  assert step(100.1)[1] == 78
  cs.gasPressed = False
  state, applied = step(100.2)
  assert applied == 100 and not state.driverSpeedOverride


def test_override_of_lower_preview_expires_on_entry(card_replay):
  _, cs, msg, step = card_replay
  cs.vEgo = 65 / 3.6
  assert step(100.)[1] == 75
  assert tap(cs, step, 'accelCruise', 100.)[1] == 76
  msg.nextSpeedLimitValid, msg.speedLimit = False, msg.nextSpeedLimit
  state, applied = step(100.1)
  assert applied == 75 and not state.driverSpeedOverride


def test_clipped_offset_does_not_hide_a_new_posted_limit(card_replay):
  service, cs, msg, step = card_replay
  service.slc_settings = SLCSettings(offset_value=30)
  msg.speedLimit, msg.nextSpeedLimitValid = 120 / 3.6, False
  assert step(100.)[1] == 145
  assert tap(cs, step, 'decelCruise', 100.)[1] == 144
  msg.speedLimit = 130 / 3.6
  state, applied = step(100.1)
  assert applied == 145 and not state.driverSpeedOverride


@pytest.mark.parametrize('preview', [None, 100, 120])
def test_set_at_speed_survives_same_limit_on_both_sides_of_untagged_gap(card_replay, preview):
  service, cs, msg, step = card_replay
  service.slc_settings = SLCSettings(advance=True)
  msg.speedLimit, msg.nextSpeedLimitValid, msg.matchedWayId = 100 / 3.6, False, 3
  cs.vEgo, cs.gasPressed = 110 / 3.6, True
  cs.buttonEvents = [car.CarState.ButtonEvent(type='decelCruise', pressed=False)]
  assert step(100.)[1] == 110
  cs.buttonEvents, cs.gasPressed = [], False
  msg.speedLimit, msg.noSpeedLimit, msg.matchedWayId = 0., True, 4
  if preview is not None:
    msg.nextSpeedLimitValid, msg.nextSpeedLimit, msg.nextSpeedLimitAdvisory = True, preview / 3.6, False
  state, applied = step(100.1)
  assert applied == 110 and state.state == 'waiting' and state.targetSpeed == 0.
  msg.speedLimit, msg.noSpeedLimit, msg.matchedWayId = 100 / 3.6, False, 5
  msg.limitStartMonoTime, msg.nextSpeedLimitValid = int(100.2e9), False
  state, applied = step(100.2)
  assert applied == 110 and state.driverSpeedOverride and state.adjustingSpeed == 0.
  msg.speedLimit = 80 / 3.6
  assert step(100.3)[1] == 80


@pytest.mark.parametrize('speed,expected,label', [(85, 120, 'fallback'), (125, 125, 'waiting')])
def test_unmapped_set_uses_menu_only_at_engagement(card_replay, speed, expected, label):
  service, cs, msg, step = card_replay
  msg.speedLimit, msg.nextSpeedLimitValid = 0., False
  cs.vEgo = speed / 3.6
  state, applied = step(100.)
  assert applied == expected and state.state == label and state.targetSpeed == 0.
  service.initial_cruise_speed = 95
  assert step(100.1)[1] == expected
  msg.speedLimit = 100 / 3.6
  assert step(100.2)[1] == 105  # +5 applies only to the map


@pytest.mark.parametrize('saved,limit,preview,speed', [
  (120, 100, None, 130), (90, 110, None, 130), (120, None, None, 130),
  (110, 100, 70, 90), (60, 100, 70, 130), (120, None, 70, 50),
])
def test_gm_resume_uses_last_request_through_press_and_release(card_replay, saved, limit, preview, speed):
  service, cs, msg, step = card_replay
  service.slc_settings = SLCSettings(advance=True)
  service.initial_cruise_speed = 85
  cs.vEgo = 50 / 3.6
  msg.speedLimit, msg.nextSpeedLimitValid = saved / 3.6, False
  assert step(100.)[1] == saved
  service.sm['carControl'] = car.CarControl(enabled=False)
  msg.speedLimit = (limit or 0) / 3.6
  msg.nextSpeedLimitValid, msg.nextSpeedLimit = preview is not None, (preview or 0) / 3.6
  cs.vEgo = speed / 3.6
  cs.buttonEvents = [car.CarState.ButtonEvent(type='accelCruise', pressed=True)]
  assert step(100.1)[1] == saved
  # The GM enable edge is in the previous carState. The first enabled frame
  # already has a different speed and no button event.
  service.CS_prev = cs.as_reader().as_builder()
  cs.buttonEvents = []
  service.sm['carControl'] = car.CarControl(enabled=True)
  assert step(100.11)[1] == saved
  cs.buttonEvents = [car.CarState.ButtonEvent(type='accelCruise', pressed=False)]
  assert step(100.2)[1] == saved
  cs.buttonEvents = []
  assert step(100.3)[1] == saved
  msg.speedLimit, msg.nextSpeedLimitValid = 80 / 3.6, False
  assert step(100.4)[1] == 80


def test_gas_set_can_capture_speed_above_a_preview_in_a_gap(card_replay):
  service, cs, msg, step = card_replay
  service.slc_settings = SLCSettings(advance=True)
  service.initial_cruise_speed = 60
  msg.speedLimit, msg.nextSpeedLimitValid = 120 / 3.6, False
  assert step(100.)[1] == 120
  msg.speedLimit, msg.nextSpeedLimitValid, msg.nextSpeedLimit = 0., True, 80 / 3.6
  cs.vEgo, cs.gasPressed = 70 / 3.6, True
  assert step(100.1)[1] == 80
  assert tap(cs, step, 'decelCruise', 100.2)[1] == 70
  cs.vEgo = 100 / 3.6
  assert tap(cs, step, 'decelCruise', 100.3)[1] == 100
