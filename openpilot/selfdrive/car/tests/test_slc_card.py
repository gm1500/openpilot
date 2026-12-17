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
  service, _, msg, step = card_replay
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


def test_explicit_set_above_initial_max_and_existing_preview_then_new_reduction(card_replay):
  _, cs, msg, step = card_replay
  cs.vEgo = 125 / 3.6
  cs.buttonEvents = [car.CarState.ButtonEvent(type='decelCruise', pressed=False)]
  state, applied = step(100.)
  assert applied == 125 and state.state == 'paused' and state.driverSpeedOverride
  cs.buttonEvents = []
  state, applied = step(100.1)
  assert applied == 125
  msg.nextSpeedLimit = 60 / 3.6
  state, applied = step(100.2)
  assert applied == 65 and state.state == 'active' and not state.driverSpeedOverride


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
  assert state.adjustingSpeed == 0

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
