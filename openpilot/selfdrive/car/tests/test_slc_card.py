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
    # Use the published snapshot for the next enable edge. The mock CI reuses its builder.
    service.CS_prev = output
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
  # Older logs can carry a projected highway limit on an untagged ramp.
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


@pytest.mark.parametrize('menu,speed,preview,expected', [(120, 60, 70, 70), (120, 90, 70, 90), (80, 70, 100, 100), (60, 90, 70, 90)])
def test_set_uses_preview_as_map_speed_without_a_current_match(card_replay, menu, speed, preview, expected):
  service, cs, msg, step = card_replay
  service.slc_settings = SLCSettings(advance=True)
  service.initial_cruise_speed = menu
  msg.speedLimit, msg.nextSpeedLimit = 0., preview / 3.6
  cs.vEgo = speed / 3.6
  assert step(100.)[1] == expected
  assert step(100.1)[1] == expected
  msg.speedLimit, msg.nextSpeedLimitValid = preview / 3.6, False
  assert step(100.2)[1] == expected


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


@pytest.mark.parametrize('gap', [False, True])
@pytest.mark.parametrize('advisory', [False, True])
def test_set_above_preview_survives_entry_and_only_changes_on_new_limit(card_replay, gap, advisory):
  service, cs, msg, step = card_replay
  service.slc_settings = SLCSettings(advance=True)
  cs.vEgo = 90 / 3.6
  cs.buttonEvents = [car.CarState.ButtonEvent(type='decelCruise', pressed=False)]
  msg.speedLimit, msg.nextSpeedLimitAdvisory = 100 / 3.6, advisory
  state, applied = step(100.)
  assert applied == 90 and state.previewValid and state.state == 'paused'
  assert state.targetSpeed * 3.6 == pytest.approx(70)
  cs.buttonEvents, cs.vEgo = [], 85 / 3.6

  # The underlying road changes while the same 70 is still advertised.
  msg.matchedWayId, msg.speedLimit = 11, 90 / 3.6
  assert step(100.1)[1] == 90
  if gap:
    service.sm.valid['mapSpeedLimit'] = False
    state, applied = step(100.2)
    assert applied == 90 and state.state == 'waiting'
    service.sm.valid['mapSpeedLimit'] = True
  msg.nextSpeedLimitValid, msg.matchedWayId = False, 12
  msg.speedLimit, msg.advisorySpeed = (0., 70 / 3.6) if advisory else (70 / 3.6, 0.)
  state, applied = step(100.3)
  assert applied == 90 and state.driverSpeedOverride and state.state == 'paused'
  assert not state.previewValid and state.adjustingSpeed == 0.
  assert state.targetSpeed * 3.6 == pytest.approx(70)
  msg.speedLimit, msg.advisorySpeed = 70 / 3.6, 0.
  assert step(100.4)[1] == 90

  # Use the entered 70 for preview eligibility across the next untagged ramp.
  msg.speedLimit, msg.nextSpeedLimitValid, msg.nextSpeedLimit = 0., True, 80 / 3.6
  state, applied = step(100.5)
  assert applied == 90 and not state.previewValid
  msg.nextSpeedLimitValid, msg.speedLimit = False, 70 / 3.6
  assert step(100.6)[1] == 90
  msg.speedLimit = 60 / 3.6
  state, applied = step(100.7)
  assert applied == 60 and not state.driverSpeedOverride


@pytest.mark.parametrize('button,expected', [('accelCruise', 76), ('decelCruise', 74)])
@pytest.mark.parametrize('release_on_entry', [False, True])
def test_adjustment_to_offset_preview_carries_into_same_limit(card_replay, button, expected, release_on_entry):
  _, cs, msg, step = card_replay
  cs.vEgo = 65 / 3.6
  assert step(100.)[1] == 75
  cs.buttonEvents = [car.CarState.ButtonEvent(type=button, pressed=True)]
  step(100.01)
  cs.buttonEvents = [car.CarState.ButtonEvent(type=button, pressed=False)]
  if not release_on_entry:
    assert step(100.02)[1] == expected
    cs.buttonEvents = []
  msg.nextSpeedLimitValid, msg.speedLimit = False, msg.nextSpeedLimit
  state, applied = step(100.03)
  assert applied == expected and state.driverSpeedOverride and not state.previewValid
  assert state.targetSpeed * 3.6 == pytest.approx(75)
  cs.buttonEvents = []
  assert step(100.04)[1] == expected


def test_different_lower_preview_at_entry_replaces_previous_override(card_replay):
  _, cs, msg, step = card_replay
  cs.vEgo = 90 / 3.6
  assert step(100.)[1] == 90
  msg.speedLimit, msg.nextSpeedLimit = 70 / 3.6, 50 / 3.6
  state, applied = step(100.1)
  assert applied == 55 and state.previewValid and not state.driverSpeedOverride
  assert state.adjustingSpeed * 3.6 == pytest.approx(55)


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
  cs.buttonEvents = []
  service.sm['carControl'] = car.CarControl(enabled=True)
  assert step(100.11)[1] == saved
  cs.buttonEvents = [car.CarState.ButtonEvent(type='accelCruise', pressed=False)]
  assert step(100.2)[1] == saved
  cs.buttonEvents = []
  assert step(100.3)[1] == saved
  if preview is not None:
    msg.nextSpeedLimitValid, msg.speedLimit = False, preview / 3.6
    state, applied = step(100.35)
    assert applied == saved and state.driverSpeedOverride and not state.previewValid
  msg.speedLimit, msg.nextSpeedLimitValid = 80 / 3.6, False
  assert step(100.4)[1] == 80


@pytest.mark.parametrize('loss_at_enable', [True, False], ids=['map-lost-on-enable', 'preview-lost-while-engaged'])
def test_gm_set_above_preview_survives_one_missing_map_update(card_replay, loss_at_enable):
  service, cs, msg, step = card_replay
  service.slc_settings = SLCSettings(advance=True)
  service.sm['carControl'] = car.CarControl(enabled=False)
  msg.matchedWayId, msg.speedLimit, msg.nextSpeedLimitAdvisory = 11, 100 / 3.6, False
  cs.vEgo = 90 / 3.6
  cs.buttonEvents = [car.CarState.ButtonEvent(type='decelCruise', pressed=True)]
  step(100.)
  # GM enables the frame after SET release. The next 5 Hz map update can
  # arrive on that frame or after the driver has already been engaged.
  cs.buttonEvents = [car.CarState.ButtonEvent(type='decelCruise', pressed=False)]
  state, _ = step(100.19 if loss_at_enable else 100.09)
  assert state.previewValid and state.previewSpeed * 3.6 == pytest.approx(70)
  cs.buttonEvents = []
  service.sm['carControl'] = car.CarControl(enabled=True)
  if not loss_at_enable:
    assert step(100.1)[1] == 90

  msg.gpsMonoTime = service.sm.logMonoTime['mapSpeedLimit'] = int(100.2e9)
  service.sm.valid['mapSpeedLimit'] = not loss_at_enable
  msg.nextSpeedLimitValid = False
  for tick in range(20, 40):
    assert step(100. + tick / 100)[1] == 90

  service.sm.valid['mapSpeedLimit'] = msg.nextSpeedLimitValid = True
  msg.gpsMonoTime = service.sm.logMonoTime['mapSpeedLimit'] = int(100.4e9)
  state, applied = step(100.4)
  assert state.previewValid and state.driverSpeedOverride and applied == 90
  msg.matchedWayId, msg.speedLimit, msg.nextSpeedLimitValid = 12, 70 / 3.6, False
  msg.gpsMonoTime = service.sm.logMonoTime['mapSpeedLimit'] = int(100.6e9)
  state, applied = step(100.6)
  assert not state.previewValid and state.driverSpeedOverride and applied == 90
  msg.speedLimit = 60 / 3.6
  msg.gpsMonoTime = service.sm.logMonoTime['mapSpeedLimit'] = int(100.8e9)
  state, applied = step(100.8)
  assert not state.driverSpeedOverride and applied == 60


def test_short_set_captures_press_speed_if_accelerator_and_set_are_released_together(card_replay):
  service, cs, msg, step = card_replay
  service.slc_settings = SLCSettings(advance=True)
  msg.speedLimit, msg.nextSpeedLimitValid = 100 / 3.6, False
  cs.vEgo = 100 / 3.6
  assert step(100.)[1] == 100
  msg.gpsMonoTime = service.sm.logMonoTime['mapSpeedLimit'] = int(105e9)
  cs.vEgo, cs.gasPressed = 115 / 3.6, True
  cs.buttonEvents = [car.CarState.ButtonEvent(type='decelCruise', pressed=True)]
  step(105.)
  cs.buttonEvents = []
  for tick in range(1, 10):
    step(105. + tick / 100)
  cs.vEgo, cs.gasPressed = 114.8 / 3.6, False
  cs.buttonEvents = [car.CarState.ButtonEvent(type='decelCruise', pressed=False)]
  state, applied = step(105.1)
  assert applied == 115 and state.driverSpeedOverride
  cs.buttonEvents = []
  assert step(105.11)[1] == 115
  assert tap(cs, step, 'decelCruise', 105.2)[1] == 114


def test_gas_set_can_capture_speed_above_a_preview_in_a_gap(card_replay):
  service, cs, msg, step = card_replay
  service.slc_settings = SLCSettings(advance=True)
  service.initial_cruise_speed = 60
  msg.speedLimit, msg.nextSpeedLimitValid = 120 / 3.6, False
  assert step(100.)[1] == 120
  msg.speedLimit, msg.nextSpeedLimitValid, msg.nextSpeedLimit = 0., True, 80 / 3.6
  cs.vEgo, cs.gasPressed = 70 / 3.6, True
  assert step(100.1)[1] == 80
  assert tap(cs, step, 'decelCruise', 100.2)[1] == 80
  cs.vEgo = 100 / 3.6
  assert tap(cs, step, 'decelCruise', 100.3)[1] == 100
  cs.gasPressed = False
  msg.nextSpeedLimitValid, msg.speedLimit = False, 80 / 3.6
  assert step(100.4)[1] == 100


def test_preview_above_menu_requires_explicit_set_before_entry(card_replay):
  service, cs, msg, step = card_replay
  service.slc_settings = SLCSettings(advance=True)
  service.initial_cruise_speed = 80
  cs.vEgo = 70 / 3.6
  msg.speedLimit, msg.nextSpeedLimitValid = 0., False
  assert step(100.)[1] == 80
  msg.nextSpeedLimitValid, msg.nextSpeedLimit = True, 100 / 3.6
  state, applied = step(100.1)
  assert applied == 80 and state.previewValid and state.targetSpeed * 3.6 == pytest.approx(100)
  cs.gasPressed = True
  assert tap(cs, step, 'decelCruise', 100.2)[1] == 100
  cs.gasPressed = False
  msg.speedLimit, msg.nextSpeedLimitValid = 100 / 3.6, False
  assert step(100.3)[1] == 100


@pytest.mark.parametrize('mapped_at_press', [True, False])
@pytest.mark.parametrize('gap_at_release', [True, False])
@pytest.mark.parametrize('gas_at_release', [True, False])
def test_new_limit_during_gas_set_cancels_pending_selection(card_replay, mapped_at_press, gap_at_release, gas_at_release):
  service, cs, msg, step = card_replay
  service.slc_settings = SLCSettings()
  msg.speedLimit, msg.nextSpeedLimitValid = 100 / 3.6, False
  cs.vEgo = 90 / 3.6
  assert step(100.)[1] == 100
  cs.vEgo, cs.gasPressed = 115 / 3.6, True
  cs.buttonEvents = [car.CarState.ButtonEvent(type='decelCruise', pressed=True)]
  service.sm.valid['mapSpeedLimit'] = mapped_at_press
  assert step(100.1)[1] == 100
  cs.buttonEvents = []
  service.sm.valid['mapSpeedLimit'] = True
  msg.speedLimit = 70 / 3.6
  assert step(100.2)[1] == 70
  service.sm.valid['mapSpeedLimit'] = not gap_at_release
  cs.buttonEvents = [car.CarState.ButtonEvent(type='decelCruise', pressed=False)]
  cs.gasPressed = gas_at_release
  assert step(100.3)[1] == 70
  service.sm.valid['mapSpeedLimit'] = True
  cs.buttonEvents, cs.gasPressed = [], False
  state, applied = step(100.4)
  assert applied == 70 and not state.driverSpeedOverride


def test_preview_hold_is_bounded_by_map_publication_not_can_frames(card_replay):
  service, cs, msg, step = card_replay
  service.slc_settings = SLCSettings(advance=True)
  cs.vEgo = 90 / 3.6
  msg.speedLimit = 100 / 3.6
  for tick in range(20):
    assert step(100. + tick / 100)[1] == 90
  msg.nextSpeedLimitValid = False
  for tick in range(20, 50):
    if tick % 20 == 0:
      msg.gpsMonoTime = service.sm.logMonoTime['mapSpeedLimit'] = int((100. + tick / 100) * 1e9)
    state, applied = step(100. + tick / 100)
    assert state.previewValid and applied == 90
  state, applied = step(100.51)
  assert not state.previewValid and applied == 100


@pytest.mark.parametrize('resume,expected', [(False, 90), (True, 110)])
def test_delayed_engagement_uses_button_sign_during_map_loss(card_replay, resume, expected):
  service, cs, msg, step = card_replay
  service.slc_settings = SLCSettings(advance=True)
  cs.vEgo, msg.nextSpeedLimitValid = 90 / 3.6, False
  assert step(100.)[1] == 110
  service.sm['carControl'] = car.CarControl(enabled=False)
  msg.nextSpeedLimitValid = True
  cs.buttonEvents = [car.CarState.ButtonEvent(type='accelCruise' if resume else 'decelCruise', pressed=resume)]
  step(100.1)
  cs.buttonEvents = []
  cs.vEgo = 89 / 3.6
  service.sm.valid['mapSpeedLimit'] = False
  for tick in range(11, 15):
    step(100. + tick / 100)
  service.sm['carControl'] = car.CarControl(enabled=True)
  state, applied = step(100.15)
  assert applied == expected and state.state == 'waiting' and not state.previewValid
  service.sm.valid['mapSpeedLimit'] = True
  msg.speedLimit, msg.nextSpeedLimitValid = 70 / 3.6, False
  assert step(100.2)[1] == expected
  msg.speedLimit = 60 / 3.6
  assert step(100.3)[1] == 60


def test_different_limit_on_enable_replaces_set_without_waiting(card_replay):
  service, cs, msg, step = card_replay
  service.slc_settings = SLCSettings(advance=True)
  service.sm['carControl'] = car.CarControl(enabled=False)
  cs.vEgo = 90 / 3.6
  cs.buttonEvents = [car.CarState.ButtonEvent(type='decelCruise', pressed=False)]
  step(100.)
  cs.buttonEvents = []
  service.sm['carControl'] = car.CarControl(enabled=True)
  msg.speedLimit, msg.nextSpeedLimitValid = 60 / 3.6, False
  state, applied = step(100.01)
  assert applied == 60 and not state.driverSpeedOverride
