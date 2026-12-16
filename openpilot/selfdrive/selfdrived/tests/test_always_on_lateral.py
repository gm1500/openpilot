from types import SimpleNamespace
from unittest.mock import Mock

import pytest

from openpilot.cereal import log
from openpilot.common.constants import CV
from opendbc.car.structs import car
from opendbc.car.gm.values import CAR, GMSafetyFlags
from openpilot.selfdrive.selfdrived.always_on_lateral import (
  AlwaysOnLateralState, RECOVERY_DELAY, lateral_events_clear, lateral_safety_supported,
)
from openpilot.selfdrive.selfdrived.events import Events, ET, EVENTS, EVENT_NAME
from openpilot.selfdrive.selfdrived.lateral_panda_health import LateralPandaHealth
from openpilot.selfdrive.monitoring.policy import DriverMonitoring

EventName = log.OnroadEvent.EventName


def step(state, **kwargs):
  inputs = {'enabled': True, 'onroad': True, 'supported': True, 'ready': True, 'firmware_allowed': True,
            'firmware_suspended': False, 'rearm': False, 'now': 10.}
  state.update(**(inputs | kwargs))
  return state


def test_boot_arms_only_after_readiness_and_firmware_acknowledgement():
  state = AlwaysOnLateralState()
  step(state, ready=False, firmware_allowed=False)
  assert not state.requested and not state.active and not state.suspended
  step(state, firmware_allowed=False)
  assert state.requested and not state.active
  step(state)
  assert state.requested and state.active


@pytest.mark.parametrize('gate', ['enabled', 'onroad', 'supported', 'ready', 'firmware_allowed'])
def test_each_startup_gate_prevents_steering(gate):
  state = step(AlwaysOnLateralState(), **{gate: False})
  assert not state.active


def test_fault_latches_across_readiness_changes_until_explicit_rearm():
  state = step(AlwaysOnLateralState())
  step(state, ready=False)
  assert state.suspended and not state.active and not state.requested and state.just_stopped
  step(state, ready=False)
  step(state, now=20.)
  assert state.suspended and not state.active
  step(state, rearm=True, now=20., firmware_suspended=True, firmware_allowed=False)
  assert state.requested and not state.active
  step(state, now=20.1)
  assert state.active and not state.suspended


def test_brake_or_non_drive_pauses_without_cancelling_saved_intent():
  state = step(AlwaysOnLateralState())
  step(state, paused=True)
  assert state.paused and not state.active and not state.requested and not state.suspended
  step(state, paused=True, now=20.)
  assert not state.suspended
  step(state, now=21.)
  assert state.active


def test_fault_during_temporary_pause_remains_latched_after_release():
  state = step(AlwaysOnLateralState())
  step(state, paused=True)
  step(state, paused=True, ready=False)
  assert state.suspended
  step(state, paused=True, ready=True)
  step(state, now=20.)
  assert state.suspended and not state.requested
  step(state, now=21., rearm=True)
  assert state.active


@pytest.mark.parametrize('event', [EventName.wrongGear, EventName.reverseGear, EventName.parkBrake])
def test_temporary_gear_and_brake_pause_is_separate_from_fault_latch(event):
  events = Events()
  events.add(event)
  assert not lateral_events_clear(events)
  assert lateral_events_clear(events, paused=True)
  events.add(EventName.commIssue)
  assert not lateral_events_clear(events, paused=True)


@pytest.mark.parametrize('gate', ['ready', 'supported'])
def test_fault_loss_does_not_silently_resume(gate):
  state = step(AlwaysOnLateralState())
  step(state, **{gate: False})
  assert state.suspended and not state.active
  step(state, now=20.)
  assert not state.requested
  step(state, enabled=False)
  step(state)
  assert state.active


def test_firmware_fault_requires_driver_action():
  state = step(AlwaysOnLateralState())
  step(state, firmware_suspended=True, firmware_allowed=False, now=11.)
  assert state.suspended and not state.requested
  step(state, firmware_suspended=False, now=12.)
  assert state.suspended and not state.requested


def test_rearm_grace_cannot_ignore_a_firmware_latch_indefinitely():
  state = step(AlwaysOnLateralState(), rearm=True, firmware_suspended=True, firmware_allowed=False)
  assert state.requested and not state.active
  step(state, now=10.5, firmware_suspended=True, firmware_allowed=False)
  assert state.suspended and not state.requested


def test_invalid_clock_never_requests_permission():
  state = step(AlwaysOnLateralState(), now=float('nan'))
  assert not state.requested and not state.active


@pytest.mark.parametrize('event', [EventName.buttonCancel, EventName.pedalPressed, EventName.preEnableStandstill, EventName.pcmDisable,
                                   EventName.resumeBlocked, EventName.belowEngageSpeed])
def test_longitudinal_disengagement_does_not_block_lateral(event):
  events = Events()
  events.add(event)
  assert lateral_events_clear(events)


@pytest.mark.parametrize('event', [EventName.wrongGear, EventName.reverseGear,
                                   EventName.parkBrake, EventName.steerUnavailable, EventName.calibrationIncomplete,
                                   EventName.commIssue, EventName.controlsMismatch, EventName.tooDistracted,
                                   EventName.doorOpen, EventName.seatbeltNotLatched, EventName.wrongCarMode])
def test_existing_entry_and_fault_guards_are_retained(event):
  events = Events()
  events.add(event)
  assert not lateral_events_clear(events)


def safety_messages():
  CP = car.CarParams.new_message()
  CP.brand = 'gm'
  CP.carFingerprint = CAR.CHEVROLET_SILVERADO
  CP.minSteerSpeed = -1
  CP.openpilotLongitudinalControl = True
  CP.safetyConfigs = [{'safetyModel': 'gm', 'safetyParam': int(GMSafetyFlags.LATERAL_ONLY | GMSafetyFlags.HW_CAM |
                                                            GMSafetyFlags.HW_CAM_LONG | GMSafetyFlags.SILVERADO_TORQUE)}]
  ps = log.PandaState.new_message()
  ps.safetyModel = 'gm'
  ps.safetyParam = CP.safetyConfigs[0].safetyParam
  ps.lateralSupported = True
  return CP, [ps]


def test_legacy_firmware_and_safety_mismatch_are_unsupported():
  CP, pandas = safety_messages()
  assert lateral_safety_supported(CP, pandas)
  pandas[0].lateralSupported = False
  assert not lateral_safety_supported(CP, pandas)
  pandas[0].lateralSupported = True
  pandas[0].safetyParam = 0
  assert not lateral_safety_supported(CP, pandas)
  assert not lateral_safety_supported(CP, [])


@pytest.mark.parametrize('field', ['passive', 'notCar', 'pcmCruise'])
def test_unsupported_control_modes_never_request_lateral_permission(field):
  CP, pandas = safety_messages()
  setattr(CP, field, True)
  assert not lateral_safety_supported(CP, pandas)


@pytest.mark.parametrize('requested,active,expected', [(False, False, False), (True, False, True), (True, True, True)])
def test_lateral_only_uses_full_driver_monitoring(requested, active, expected):
  sm = {'carState': SimpleNamespace(vEgo=25., gearShifter=car.CarState.GearShifter.drive,
                                   steeringPressed=False, gasPressed=False, steeringAngleDeg=0.),
        'selfdriveState': SimpleNamespace(enabled=False, alwaysOnLateralRequested=requested, alwaysOnLateralActive=active),
        'modelV2': SimpleNamespace(meta=SimpleNamespace(disengagePredictions=SimpleNamespace(brakeDisengageProbs=[0.]))),
        'extrinsicsCalibration': SimpleNamespace(rpyCalib=[0., 0., 0.]), 'driverStateV2': SimpleNamespace()}
  dm = DriverMonitoring.__new__(DriverMonitoring)
  dm.settings = SimpleNamespace(_ALERT_MIN_SPEED=5.)
  dm._set_pose_strictness = Mock()
  dm._update_states = Mock()
  dm._update_events = Mock()
  dm.run_step(sm)
  assert dm._update_states.call_args.kwargs['op_engaged'] is expected
  assert dm._update_events.call_args.kwargs['op_engaged'] is expected


def ready_selfdrived(monkeypatch):
  from openpilot.selfdrive.selfdrived.selfdrived import SelfdriveD
  from openpilot.selfdrive.selfdrived.state import StateMachine

  class SubMaster(dict):
    def all_checks(self):
      return all(self.valid.values())

  monkeypatch.setattr('openpilot.selfdrive.selfdrived.selfdrived.time.monotonic', lambda: 100.)
  monkeypatch.setattr('openpilot.selfdrive.selfdrived.selfdrived.REPLAY', False)
  CP, pandas = safety_messages()
  pandas[0].ignitionLine = True
  pandas[0].lateralAllowed = True
  sm = SubMaster(pandaStates=pandas, deviceState=log.DeviceState.new_message(started=True),
                 modelV2=log.ModelDataV2.new_message(), driverMonitoringState=log.DriverMonitoringState.new_message(),
                 extrinsicsCalibration=log.ExtrinsicsCalibration.new_message(calStatus='calibrated'),
                 deviceMotion=SimpleNamespace(), vehicleParameters=SimpleNamespace())
  sm.valid = dict.fromkeys(sm, True)
  sm.logMonoTime = {service: int(100e9) for service in sm}
  sm.recv_time = dict.fromkeys(sm, 100.0)
  sd = SelfdriveD.__new__(SelfdriveD)
  sd.CP, sd.sm = CP, sm
  sd.initialized, sd.enabled, sd.active = True, False, False
  sd.events = Events()
  sd.state_machine = StateMachine()
  sd.always_on_lateral = AlwaysOnLateralState()
  sd._retained_aol_fault_warnings = set()
  sd._aol_pause_alerts = set()
  sd.lateral_panda_health = LateralPandaHealth()
  sd.always_on_lateral_enabled = True
  from openpilot.selfdrive.car.aol_settings import AOLSettings
  sd.aol_settings = AOLSettings()
  sd.car_state_mono_time, sd.car_state_received, sd.car_state_valid = 100., True, True
  CS = car.CarState.new_message(canValid=True, gearShifter='drive', vEgo=20.)
  CS.cruiseState.available = True
  return sd, CS


def test_selfdrived_steering_only_does_not_engage_cruise(monkeypatch):
  sd, CS = ready_selfdrived(monkeypatch)
  sd.update_always_on_lateral(CS)
  assert sd.always_on_lateral.active and sd.always_on_lateral.requested
  assert not sd.enabled and not sd.active


@pytest.mark.parametrize('service', ['carState', 'modelV2', 'driverMonitoringState', 'pandaStates', 'extrinsicsCalibration',
                                    'deviceMotion', 'vehicleParameters', 'deviceState'])
def test_selfdrived_stale_inputs_stop_and_latch(monkeypatch, service):
  sd, CS = ready_selfdrived(monkeypatch)
  sd.update_always_on_lateral(CS)
  if service == 'carState':
    sd.car_state_mono_time = 98.
  else:
    sd.sm.logMonoTime[service] = int(98e9)
  sd.update_always_on_lateral(CS)
  assert not sd.always_on_lateral.requested and sd.always_on_lateral.suspended
  sd.car_state_mono_time = 100.
  sd.sm.logMonoTime = {name: int(100e9) for name in sd.sm}
  sd.update_always_on_lateral(CS)
  assert not sd.always_on_lateral.active


@pytest.mark.parametrize('pause', ['brake', 'regen', 'parking', 'reverse', 'park', 'neutral'])
def test_selfdrived_brakes_and_gears_pause_then_resume(monkeypatch, pause):
  sd, CS = ready_selfdrived(monkeypatch)
  sd.update_always_on_lateral(CS)
  if pause in ('brake', 'regen', 'parking'):
    setattr(CS, {'brake': 'brakePressed', 'regen': 'regenBraking', 'parking': 'parkingBrake'}[pause], True)
    sd.events.add(EventName.parkBrake if pause == 'parking' else EventName.pedalPressed)
  else:
    CS.gearShifter = pause
    sd.events.add(EventName.reverseGear if pause == 'reverse' else EventName.wrongGear)
  sd.update_always_on_lateral(CS)
  assert sd.always_on_lateral.paused and not sd.always_on_lateral.requested and not sd.always_on_lateral.suspended
  CS.gearShifter = 'drive'
  CS.brakePressed = CS.regenBraking = CS.parkingBrake = False
  sd.events.clear()
  sd.update_always_on_lateral(CS)
  assert sd.always_on_lateral.active


def test_selfdrived_stationary_park_door_pause_resumes_without_cruise(monkeypatch):
  sd, CS = ready_selfdrived(monkeypatch)
  sd.update_always_on_lateral(CS)
  CS.gearShifter, CS.standstill, CS.vEgo, CS.doorOpen = 'park', True, 0., True
  sd.events.add(EventName.wrongGear)
  sd.events.add(EventName.doorOpen)
  sd.update_always_on_lateral(CS)
  assert sd.always_on_lateral.paused and not sd.always_on_lateral.requested and not sd.always_on_lateral.suspended
  CS.doorOpen = False
  sd.events.clear()
  sd.events.add(EventName.wrongGear)
  sd.update_always_on_lateral(CS)
  assert sd.always_on_lateral.paused and not sd.always_on_lateral.suspended
  CS.gearShifter, CS.standstill, CS.vEgo = 'drive', False, 20.
  sd.events.clear()
  sd.update_always_on_lateral(CS)
  assert sd.always_on_lateral.active and sd.always_on_lateral.requested
  assert not sd.enabled and not CS.buttonEnable


@pytest.mark.parametrize('field,value', [
  (None, None), ('vEgo', .001), ('car_state_age', .16), ('car_state_age', -.01), ('car_state_valid', False),
  ('canValid', False), ('canTimeout', True), ('standstill', False), ('brakePressed', False),
  ('parking_brake_only', True), ('regen_only', True),
  ('gearShifter', 'reverse'), ('gearShifter', 'neutral'), ('gearShifter', 'unknown'),
  ('vEgoRaw', .001), ('vEgoRaw', -.001), ('vEgoRaw', float('nan')), ('vEgoRaw', float('inf')),
])
def test_selfdrived_rx_warmup_shift_requires_verified_braked_stationary_drive(monkeypatch, field, value):
  sd, CS = ready_selfdrived(monkeypatch)
  sd.CP.networkLocation = 'fwdCamera'
  ps = sd.sm['pandaStates'][0]
  ps.pandaType, ps.harnessStatus, ps.faultStatus = 'tres', 'normal', 'faultTemp'
  ps.faults = ['interruptRateCan2']
  ps.lateralAllowed = False
  ps.safetyModel, ps.safetyParam = 'elm327', 1
  ps.canState2.totalRxLostCnt = 2
  CS.gearShifter, CS.standstill, CS.vEgo, CS.vEgoRaw, CS.brakePressed = 'park', True, 0., 0., True

  def update(now):
    mono_time = int(now * 1e9)
    now = mono_time * 1e-9
    monkeypatch.setattr('openpilot.selfdrive.selfdrived.selfdrived.time.monotonic', lambda: now)
    sd.car_state_mono_time = now
    sd.sm.logMonoTime = dict.fromkeys(sd.sm, mono_time)
    sd.sm.recv_time = dict.fromkeys(sd.sm, now)
    for bus in (ps.canState0, ps.canState2):
      bus.totalRxCnt += 100
    sd.update_always_on_lateral(CS)

  update(99.8)
  update(99.9)
  ps.safetyModel, ps.safetyParam = 'gm', sd.CP.safetyConfigs[0].safetyParam
  ps.safetyRxChecksInvalid = True
  update(100.)
  assert sd.lateral_panda_health._startup_history is not None
  CS.gearShifter = 'drive'
  if field == 'car_state_valid':
    sd.car_state_valid = value
  elif field in ('parking_brake_only', 'regen_only'):
    CS.brakePressed = False
    setattr(CS, 'parkingBrake' if field == 'parking_brake_only' else 'regenBraking', value)
  elif field not in (None, 'car_state_age'):
    setattr(CS, field, value)
  if field == 'car_state_age':
    # Reuse a fresh Panda report while only the carState evidence goes stale
    # or is timestamped in the future.
    sd.car_state_mono_time = 100. - value
    sd.update_always_on_lateral(CS)
  else:
    update(100.1)
  accepted = field in (None, 'vEgo')
  assert (sd.lateral_panda_health._startup_history is not None) is accepted
  assert not sd.always_on_lateral.requested and not sd.always_on_lateral.active


@pytest.mark.parametrize('field,value', [
  (None, None), ('vEgo', .001), ('car_state_age', .16), ('car_state_age', -.01), ('car_state_valid', False),
  ('canValid', False), ('canTimeout', True), ('standstill', False), ('brakePressed', False),
  ('parking_brake_only', True), ('regen_only', True),
  ('gearShifter', 'reverse'), ('gearShifter', 'neutral'), ('gearShifter', 'unknown'),
  ('vEgoRaw', .001), ('vEgoRaw', -.001), ('vEgoRaw', float('nan')), ('vEgoRaw', float('inf')), ('vEgoRaw', -float('inf')),
])
def test_selfdrived_11b_initial_elm_witness_requires_verified_braked_stationary_drive(monkeypatch, field, value):
  sd, CS = ready_selfdrived(monkeypatch)
  sd.CP.networkLocation = 'fwdCamera'
  ps = sd.sm['pandaStates'][0]
  ps.pandaType, ps.harnessStatus, ps.faultStatus = 'tres', 'normal', 'faultTemp'
  ps.faults = ['interruptRateCan2']
  ps.lateralAllowed = False
  ps.safetyModel, ps.safetyParam = 'elm327', 1
  ps.canState0.totalErrorCnt = ps.canState0.totalRxLostCnt = ps.canState2.totalRxLostCnt = 1
  CS.gearShifter, CS.standstill, CS.vEgo, CS.vEgoRaw, CS.brakePressed = 'park', True, 0., 0., True
  CS.canValid = False

  def update(now, car_state_age=0.):
    mono_time = int(now * 1e9)
    now = mono_time * 1e-9
    monkeypatch.setattr('openpilot.selfdrive.selfdrived.selfdrived.time.monotonic', lambda: now)
    sd.car_state_mono_time = now - car_state_age
    sd.sm.logMonoTime = dict.fromkeys(sd.sm, mono_time)
    sd.sm.recv_time = dict.fromkeys(sd.sm, now)
    for bus in (ps.canState0, ps.canState2):
      bus.totalRxCnt += 100
    sd.update_always_on_lateral(CS)

  # Route 11b: every observed Park sample had incomplete vehicle CAN data.
  update(99.7)
  update(99.8)
  CS.canValid, CS.gearShifter = True, 'drive'
  if field == 'car_state_valid':
    sd.car_state_valid = value
  elif field in ('parking_brake_only', 'regen_only'):
    CS.brakePressed = False
    setattr(CS, 'parkingBrake' if field == 'parking_brake_only' else 'regenBraking', value)
  elif field not in (None, 'car_state_age'):
    setattr(CS, field, value)
  update(99.9, value if field == 'car_state_age' else 0.)

  # Restore healthy car data only after ELM has ended: it cannot create a late witness.
  ps.safetyModel, ps.safetyParam = 'gm', sd.CP.safetyConfigs[0].safetyParam
  sd.car_state_valid = CS.canValid = True
  CS.canTimeout = CS.parkingBrake = CS.regenBraking = False
  CS.gearShifter, CS.standstill, CS.vEgo, CS.vEgoRaw, CS.brakePressed = 'drive', True, 0., 0., True
  accepted = field in (None, 'vEgo')
  for i in range(22):
    update(100. + i / 10)
    assert sd.lateral_panda_health._qualified is (accepted and i >= 20)
    assert not sd.always_on_lateral.active and not sd.always_on_lateral.requested

  if accepted:
    CS.standstill, CS.brakePressed, CS.vEgo, CS.vEgoRaw = False, False, 20., 20.
    update(102.2)
    assert sd.always_on_lateral.requested and not sd.always_on_lateral.active
    ps.lateralAllowed = True
    update(102.3)
    assert sd.always_on_lateral.active and not sd.enabled


@pytest.mark.parametrize('condition', ['drive', 'drive_brake', 'drive_parking_brake', 'reverse', 'neutral',
                                     'moving', 'stale', 'invalid', 'can_invalid', 'can_timeout'])
def test_selfdrived_park_door_exception_requires_verified_stationary_park(monkeypatch, condition):
  sd, CS = ready_selfdrived(monkeypatch)
  sd.update_always_on_lateral(CS)
  CS.gearShifter, CS.standstill, CS.vEgo, CS.doorOpen = 'park', True, 0., True
  if condition in ('drive', 'reverse', 'neutral'):
    CS.gearShifter = condition
  elif condition in ('drive_brake', 'drive_parking_brake'):
    CS.gearShifter = 'drive'
    CS.brakePressed, CS.parkingBrake = condition == 'drive_brake', condition == 'drive_parking_brake'
  elif condition == 'moving':
    CS.standstill, CS.vEgo = False, 2.
  elif condition == 'stale':
    sd.car_state_mono_time = 98.
  elif condition == 'invalid':
    sd.car_state_valid = False
  elif condition == 'can_invalid':
    CS.canValid = False
  elif condition == 'can_timeout':
    CS.canTimeout = True
  sd.events.add(EventName.doorOpen)
  sd.update_always_on_lateral(CS)
  assert sd.always_on_lateral.suspended and not sd.always_on_lateral.requested


@pytest.mark.parametrize('fault', ['comm_issue', 'seatbelt', 'steering', 'firmware'])
def test_selfdrived_park_door_does_not_exempt_simultaneous_fault(monkeypatch, fault):
  sd, CS = ready_selfdrived(monkeypatch)
  sd.update_always_on_lateral(CS)
  sd.always_on_lateral._rearm_until = 0.  # evaluate an established AOL session
  CS.gearShifter, CS.standstill, CS.vEgo, CS.doorOpen = 'park', True, 0., True
  sd.events.add(EventName.wrongGear)
  sd.events.add(EventName.doorOpen)
  if fault == 'firmware':
    sd.sm['pandaStates'][0].lateralSuspended = True
  elif fault == 'steering':
    CS.steerFaultTemporary = True
    sd.events.add(EventName.steerTempUnavailableSilent)
  else:
    sd.events.add(EventName.commIssue if fault == 'comm_issue' else EventName.seatbeltNotLatched)
  sd.update_always_on_lateral(CS)
  assert sd.always_on_lateral.suspended and not sd.always_on_lateral.requested
  CS.gearShifter, CS.standstill, CS.vEgo, CS.doorOpen, CS.steerFaultTemporary = 'drive', False, 20., False, False
  sd.sm['pandaStates'][0].lateralSuspended = False
  sd.events.clear()
  sd.update_always_on_lateral(CS)
  assert sd.always_on_lateral.suspended and not sd.always_on_lateral.requested


def test_selfdrived_open_door_cannot_resume_when_leaving_park(monkeypatch):
  sd, CS = ready_selfdrived(monkeypatch)
  sd.update_always_on_lateral(CS)
  CS.gearShifter, CS.standstill, CS.vEgo, CS.doorOpen = 'park', True, 0., True
  sd.events.add(EventName.doorOpen)
  sd.update_always_on_lateral(CS)
  assert not sd.always_on_lateral.suspended
  CS.gearShifter, CS.standstill, CS.vEgo = 'drive', False, 20.
  sd.update_always_on_lateral(CS)
  assert sd.always_on_lateral.suspended and not sd.always_on_lateral.requested
  CS.doorOpen = False
  sd.events.clear()
  sd.update_always_on_lateral(CS)
  assert sd.always_on_lateral.suspended and not sd.always_on_lateral.active


def test_selfdrived_existing_fault_survives_park_door_cycle(monkeypatch):
  sd, CS = ready_selfdrived(monkeypatch)
  sd.update_always_on_lateral(CS)
  sd.events.add(EventName.commIssue)
  sd.update_always_on_lateral(CS)
  assert sd.always_on_lateral.suspended
  CS.gearShifter, CS.standstill, CS.vEgo, CS.doorOpen = 'park', True, 0., True
  sd.events.clear()
  sd.events.add(EventName.doorOpen)
  sd.update_always_on_lateral(CS)
  assert sd.always_on_lateral.suspended
  CS.gearShifter, CS.standstill, CS.vEgo, CS.doorOpen = 'drive', False, 20., False
  sd.events.clear()
  sd.update_always_on_lateral(CS)
  assert sd.always_on_lateral.suspended and not sd.always_on_lateral.requested


@pytest.mark.parametrize('fault', ['driver_lockout', 'sleep_lockout', 'driver_alert', 'calibration', 'can', 'steering', 'heartbeat', 'relay'])
def test_selfdrived_faults_never_activate_lateral_only(monkeypatch, fault):
  sd, CS = ready_selfdrived(monkeypatch)
  if fault in ('driver_lockout', 'sleep_lockout'):
    sd.sm['driverMonitoringState'].lockout = True
    sd.sm['driverMonitoringState'].lockoutUntilRestart = fault == 'sleep_lockout'
    sd.sm['driverMonitoringState'].sleepAlert1Count = 15 if fault == 'sleep_lockout' else 0
  elif fault == 'driver_alert':
    sd.sm['driverMonitoringState'].alertLevel = 'three'
  elif fault == 'calibration':
    sd.sm['extrinsicsCalibration'].calStatus = 'uncalibrated'
  elif fault == 'can':
    CS.canValid = False
  elif fault == 'steering':
    CS.steerFaultPermanent = True
  elif fault == 'heartbeat':
    sd.sm['pandaStates'][0].heartbeatLost = True
  else:
    sd.sm['pandaStates'][0].faults = ['relayMalfunction']
  sd.update_always_on_lateral(CS)
  assert not sd.always_on_lateral.requested and not sd.always_on_lateral.active


@pytest.mark.parametrize('condition,steering', [('ready', True), ('brake', False), ('brake_opt_in', True), ('custom_min_speed', False), ('reverse', False),
                                              ('stale_state', False), ('stale_car', False), ('not_acknowledged', False),
                                              ('below_aol_speed', False), ('at_aol_speed', True), ('cruise_below_aol_speed', True)])
def test_controlsd_aol_activation_gates_preserve_cruise_separation(monkeypatch, condition, steering):
  from openpilot.selfdrive.controls.controlsd import Controls

  monkeypatch.setattr('openpilot.selfdrive.controls.controlsd.time.monotonic', lambda: 100.)
  sd, CS = ready_selfdrived(monkeypatch)
  CS.vEgo, CS.vCruise = 20., 100.
  CP = sd.CP
  CP.lateralTuning.init('pid')
  ss = log.SelfdriveState.new_message(alwaysOnLateralSupported=True, alwaysOnLateralRequested=True,
                                     alwaysOnLateralActive=True)
  sd.sm.update(carState=CS, selfdriveState=ss, longitudinalPlan=log.LongitudinalPlan.new_message(), onroadEvents=[],
               lateralManeuverPlan=SimpleNamespace(desiredCurvature=0.), lateralDelay=SimpleNamespace(lateralDelay=.2),
               vehicleParameters=SimpleNamespace(stiffnessFactor=1., steerRatio=15., angleOffsetDeg=0., roll=0.))
  sd.sm.valid = dict.fromkeys(sd.sm, True)
  sd.sm.logMonoTime = {service: int(100e9) for service in sd.sm}
  sd.sm.recv_time = dict.fromkeys(sd.sm, 100.0)
  if condition in ('brake', 'brake_opt_in'):
    CS.brakePressed = True
    ss.alwaysOnLateralSteerWhenBraking = condition == 'brake_opt_in'
  elif condition == 'custom_min_speed':
    ss.alwaysOnLateralMinSpeedKph = 80.
  elif condition == 'reverse':
    CS.gearShifter = 'reverse'
  elif condition == 'stale_state':
    sd.sm.logMonoTime['selfdriveState'] = int(99e9)
  elif condition == 'stale_car':
    sd.sm.logMonoTime['carState'] = int(99e9)
  elif condition == 'not_acknowledged':
    ss.alwaysOnLateralActive = False
  elif condition in ('below_aol_speed', 'at_aol_speed', 'cruise_below_aol_speed'):
    CS.vEgo = (10. if condition == 'at_aol_speed' else 9.99) * CV.KPH_TO_MS
    ss.enabled = ss.active = condition == 'cruise_below_aol_speed'
  controls = Controls.__new__(Controls)
  controls.CP, controls.sm = CP, sd.sm
  controls.grade_enabled = controls.grade_supported = True
  controls.calibrated_pose, controls.pose_calibrator = None, SimpleNamespace(calib_valid=True)
  estimate = SimpleNamespace(valid=True, accel=0.1, epoch=1, retain_on_loss=False)
  controls.grade_control = SimpleNamespace(update=Mock(return_value=estimate))
  controls.CI = SimpleNamespace(get_pid_accel_limits=Mock(return_value=(-3., 2.)))
  controls.VM = SimpleNamespace(update_params=Mock(), calc_curvature=Mock(return_value=0.))
  controls.LoC = SimpleNamespace(long_control_state=car.CarControl.Actuators.LongControlState.pid, grade_accel=0., reset=Mock(), update=Mock(return_value=0.))
  controls.LaC = SimpleNamespace(reset=Mock(), update=Mock(return_value=(0., 0., None)))
  controls.desired_curvature, controls.steer_limited_by_safety = 0., False
  cc, _ = controls.state_control()
  assert cc.latActive is steering
  cruise = condition == 'cruise_below_aol_speed'
  assert cc.enabled is cruise and cc.longActive is cruise
  assert controls.LoC.update.call_args.args[0] is cruise
  assert cc.gradeCompensation.valid is cruise


def test_selfdrived_speed_floor_is_temporary_and_recovers_without_rearming(monkeypatch):
  sd, CS = ready_selfdrived(monkeypatch)
  for speed in (9.99, 10., 20., 9.99, 10.):
    CS.vEgo = speed * CV.KPH_TO_MS
    sd.update_always_on_lateral(CS)
    assert sd.always_on_lateral.requested is (speed >= 10.)
    assert sd.always_on_lateral.active is (speed >= 10.)
    assert not sd.always_on_lateral.suspended and not sd.always_on_lateral.paused
  assert sd.CP.minSteerSpeed == -1


def test_low_speed_does_not_clear_fault_suspension():
  state = step(AlwaysOnLateralState())
  step(state, speed_available=False)
  assert not state.requested and not state.suspended
  step(state, speed_available=False, ready=False)
  assert state.suspended
  step(state, speed_available=True, now=20.)
  assert not state.requested and not state.active and state.suspended
  step(state, speed_available=True, rearm=True, now=21.)
  assert state.active


def alert_selfdrived(monkeypatch, *, cruise=False, aol=True):
  from openpilot.selfdrive.selfdrived.alertmanager import AlertManager

  sd, CS = ready_selfdrived(monkeypatch)
  sd.AM = AlertManager()
  sd.sm.frame = 0
  sd.personality = log.LongitudinalPersonality.standard
  sd.is_metric = True
  sd.always_on_lateral_enabled = aol
  sd.enabled = cruise
  sd.state_machine.state = log.SelfdriveState.OpenpilotState.enabled if cruise else log.SelfdriveState.OpenpilotState.disabled
  sd.data_sample = Mock(return_value=CS)
  sd.publish_selfdriveState = Mock()
  return sd, CS


def alert_step(sd, CS, *events):
  def update_events(_):
    sd.events.clear()
    for event in events:
      sd.events.add(event)

  sd.update_events = Mock(side_effect=update_events)
  sd.sm.frame += 1
  sd.step()  # real cruise transition, AOL transition, alert creation and selection
  return sd.AM.current_alert


def driver_stop(CS, action):
  if action.startswith('cancel'):
    CS.buttonEvents = [{'type': 'cancel', 'pressed': action == 'cancel'}]
    return EventName.buttonCancel
  setattr(CS, {'brake': 'brakePressed', 'regen': 'regenBraking', 'parking': 'parkingBrake'}[action], True)
  return EventName.parkBrake if action == 'parking' else EventName.pedalPressed


@pytest.mark.parametrize('action', ['cancel', 'cancel_release', 'brake', 'regen', 'parking'])
def test_aol_only_cancel_keeps_steering_and_brake_pauses_are_quiet(monkeypatch, action):
  sd, CS = alert_selfdrived(monkeypatch)
  alert_step(sd, CS)
  assert sd.always_on_lateral.active and not sd.enabled
  event = driver_stop(CS, action)
  for _ in range(25):
    alert = alert_step(sd, CS, event)
    assert alert.audible_alert == log.SelfdriveState.AudibleAlert.none
    assert sd.always_on_lateral.active is action.startswith('cancel')
    assert not sd.always_on_lateral.suspended
  assert sd.always_on_lateral_enabled
  assert f'{EVENT_NAME[event]}/{ET.USER_DISABLE}' not in sd.AM.alerts
  assert EVENTS[event][ET.USER_DISABLE].audible_alert == log.SelfdriveState.AudibleAlert.disengage

  CS.buttonEvents = []
  CS.brakePressed = CS.regenBraking = CS.parkingBrake = False
  assert alert_step(sd, CS).audible_alert == log.SelfdriveState.AudibleAlert.none
  assert sd.always_on_lateral.active


@pytest.mark.parametrize('action', ['cancel', 'brake', 'regen', 'parking'])
@pytest.mark.parametrize('aol', [False, True])
def test_normal_cruise_driver_disengagement_still_chimes(monkeypatch, action, aol):
  sd, CS = alert_selfdrived(monkeypatch, cruise=True, aol=aol)
  alert_step(sd, CS)
  event = driver_stop(CS, action)
  alert = alert_step(sd, CS, event)
  assert not sd.enabled
  assert sd.always_on_lateral.active is (aol and action == 'cancel')
  assert not sd.always_on_lateral.suspended
  assert alert.alert_type == f'{EVENT_NAME[event]}/{ET.USER_DISABLE}'
  assert alert.audible_alert == log.SelfdriveState.AudibleAlert.disengage


@pytest.mark.parametrize('condition', ['active', 'off', 'brake', 'regen', 'parking', 'reverse', 'low_speed', 'fault'])
def test_cancel_press_release_and_repeats_preserve_aol_state(monkeypatch, condition):
  sd, CS = alert_selfdrived(monkeypatch, aol=condition != 'off')
  alert_step(sd, CS)
  if condition in ('brake', 'regen', 'parking'):
    driver_stop(CS, condition)
  elif condition == 'reverse':
    CS.gearShifter = 'reverse'
  elif condition == 'low_speed':
    CS.vEgo = 9.99 * CV.KPH_TO_MS
  elif condition == 'fault':
    CS.steerFaultTemporary = True
  alert_step(sd, CS)
  alert_step(sd, CS)  # settle the one-frame just_stopped transition before Cancel
  before = vars(sd.always_on_lateral).copy()
  for action in ('cancel', 'cancel_release') * 3:
    event = driver_stop(CS, action)
    assert alert_step(sd, CS, event).audible_alert == log.SelfdriveState.AudibleAlert.none
    assert vars(sd.always_on_lateral) == before
    assert sd.always_on_lateral_enabled is (condition != 'off')
    assert not sd.enabled

  # Cancel neither latches a temporary pause nor rearms a genuine fault.
  CS.buttonEvents = []
  CS.brakePressed = CS.regenBraking = CS.parkingBrake = CS.steerFaultTemporary = False
  CS.gearShifter, CS.vEgo = 'drive', 20.
  alert_step(sd, CS)
  assert sd.always_on_lateral.active is (condition not in ('off', 'fault'))
  assert sd.always_on_lateral.suspended is (condition == 'fault')


@pytest.mark.parametrize('fault_cleared', [False, True])
def test_aol_off_on_toggle_rearms_only_when_ready(monkeypatch, fault_cleared):
  sd, CS = alert_selfdrived(monkeypatch)
  alert_step(sd, CS)
  CS.steerFaultTemporary = True
  alert_step(sd, CS)
  assert sd.always_on_lateral.suspended
  sd.always_on_lateral_enabled = False
  alert_step(sd, CS)
  assert not sd.always_on_lateral.active
  CS.steerFaultTemporary = not fault_cleared
  sd.always_on_lateral_enabled = True
  from openpilot.selfdrive.car.aol_settings import AOLSettings
  sd.aol_settings = AOLSettings()
  alert_step(sd, CS)
  assert sd.always_on_lateral.active is fault_cleared
  assert sd.always_on_lateral.requested is fault_cleared
  assert not sd.enabled


def test_set_release_into_cancel_cannot_rearm_existing_aol_fault(monkeypatch):
  sd, CS = alert_selfdrived(monkeypatch)
  alert_step(sd, CS)
  CS.steerFaultTemporary = True
  alert_step(sd, CS)
  assert sd.always_on_lateral.suspended
  CS.steerFaultTemporary = False
  CS.buttonEnable = True
  CS.buttonEvents = [{'type': 'decelCruise', 'pressed': False}, {'type': 'cancel', 'pressed': True}]
  alert_step(sd, CS, EventName.buttonEnable, EventName.buttonCancel)
  assert sd.always_on_lateral.suspended and not sd.always_on_lateral.requested
  assert not sd.enabled
  # A subsequent deliberate SET/RESUME still rearms once the fault is clear.
  CS.buttonEvents = [{'type': 'decelCruise', 'pressed': False}]
  alert_step(sd, CS, EventName.buttonEnable)
  assert sd.always_on_lateral.active and not sd.always_on_lateral.suspended


@pytest.mark.parametrize('action', ['cancel', 'brake'])
@pytest.mark.parametrize('fault', [EventName.commIssue, EventName.steerUnavailable, EventName.wrongCarMode,
                                  EventName.driverDistracted3, EventName.steerTempUnavailableSilent, EventName.speedTooHigh])
def test_aol_driver_stop_never_mutes_a_simultaneous_fault(monkeypatch, action, fault):
  sd, CS = alert_selfdrived(monkeypatch)
  alert_step(sd, CS)
  event = driver_stop(CS, action)
  if fault == EventName.driverDistracted3:
    sd.sm['driverMonitoringState'].alertLevel = 'three'
  elif fault == EventName.steerTempUnavailableSilent:
    CS.steerFaultTemporary = True
  alert = alert_step(sd, CS, event, fault)
  assert not sd.always_on_lateral.active and sd.always_on_lateral.suspended
  assert alert.alert_type.startswith(f'{EVENT_NAME[fault]}/')
  assert alert.audible_alert != log.SelfdriveState.AudibleAlert.none
  assert alert_step(sd, CS, event).alert_type == alert.alert_type
  assert sd.AM.current_alert.audible_alert == alert.audible_alert


def test_aol_brake_pause_preserves_existing_normal_cruise_chime_duration(monkeypatch):
  sd, CS = alert_selfdrived(monkeypatch, cruise=True)
  alert_step(sd, CS)
  event = driver_stop(CS, 'brake')
  assert alert_step(sd, CS, event).audible_alert == log.SelfdriveState.AudibleAlert.disengage
  entry = sd.AM.alerts[f'pedalPressed/{ET.USER_DISABLE}']
  original_start, original_end = entry.start_frame, entry.end_frame

  CS.brakePressed = False
  alert_step(sd, CS)
  assert sd.always_on_lateral.active and not sd.enabled
  CS.brakePressed = True
  assert alert_step(sd, CS, event).audible_alert == log.SelfdriveState.AudibleAlert.disengage
  # This sound belongs to the earlier cruise disengagement. The AOL-only
  # brake adds no new alert and neither truncates nor extends the old one.
  assert (entry.start_frame, entry.end_frame) == (original_start, original_end)
  while sd.sm.frame <= original_end:
    alert_step(sd, CS, event)
  assert sd.AM.current_alert.audible_alert == log.SelfdriveState.AudibleAlert.none


def test_other_aol_user_disable_alerts_remain_audible(monkeypatch):
  sd, CS = alert_selfdrived(monkeypatch)
  alert_step(sd, CS)
  CS.steeringDisengage = True
  alert = alert_step(sd, CS, EventName.steerDisengage)
  assert sd.always_on_lateral.suspended and not sd.always_on_lateral.active
  assert alert.alert_type == f'steerDisengage/{ET.USER_DISABLE}'
  assert alert.audible_alert == log.SelfdriveState.AudibleAlert.disengage


@pytest.mark.parametrize('fault', [EventName.steerTempUnavailableSilent, EventName.speedTooHigh])
@pytest.mark.parametrize('action', ['cancel', 'brake'])
@pytest.mark.parametrize('persistent', [False, True])
def test_aol_warning_fault_retains_its_original_duration_without_renewal(monkeypatch, fault, action, persistent):
  sd, CS = alert_selfdrived(monkeypatch)
  alert_step(sd, CS, EventName.laneChangeBlocked)
  sd.sm.frame = 10
  event = driver_stop(CS, action)
  CS.steerFaultTemporary = fault == EventName.steerTempUnavailableSilent
  first = alert_step(sd, CS, event, fault)
  key = f'{EVENT_NAME[fault]}/{ET.WARNING}'
  assert first.alert_type == key and first.audible_alert != log.SelfdriveState.AudibleAlert.none
  entry = sd.AM.alerts[key]
  original_end = entry.end_frame
  assert original_end == sd.sm.frame + first.duration
  assert not sd.AM.alerts[f'laneChangeBlocked/{ET.WARNING}'].active(sd.sm.frame)

  # Even a fault that disappears on the next 10 ms frame must reach 20 Hz
  # soundd. A persistent fault cannot keep extending the original warning.
  while sd.sm.frame <= original_end:
    CS.steerFaultTemporary = persistent and fault == EventName.steerTempUnavailableSilent
    alert = alert_step(sd, CS, event, *((fault,) if persistent else ()))
    assert entry.end_frame == original_end
    if sd.sm.frame <= original_end:
      assert alert.alert_type == key and alert.audible_alert == first.audible_alert
    else:
      assert alert.audible_alert == log.SelfdriveState.AudibleAlert.none
  assert not sd._retained_aol_fault_warnings
  assert alert_step(sd, CS, event, fault).audible_alert == log.SelfdriveState.AudibleAlert.none


@pytest.mark.parametrize('release', ['off', 'rearm', 'offroad'])
def test_explicit_aol_release_clears_only_its_retained_fault_warning(monkeypatch, release):
  sd, CS = alert_selfdrived(monkeypatch)
  alert_step(sd, CS)
  CS.steerFaultTemporary = True
  alert_step(sd, CS, EventName.steerTempUnavailableSilent)
  key = f'steerTempUnavailableSilent/{ET.WARNING}'
  assert sd.AM.alerts[key].active(sd.sm.frame)
  CS.steerFaultTemporary = False
  events = ()
  if release == 'off':
    sd.always_on_lateral_enabled = False
  elif release == 'offroad':
    sd.sm['deviceState'].started = False
  else:
    CS.buttonEnable = True
    events = (EventName.buttonEnable,)
  alert_step(sd, CS, *events)
  assert not sd._retained_aol_fault_warnings
  assert not sd.AM.alerts[key].active(sd.sm.frame)
  assert sd.AM.current_alert.alert_type != key


@pytest.mark.parametrize('show_alerts', [False, True])
@pytest.mark.parametrize('event', [EventName.steerSaturated, EventName.laneChangeBlocked])
def test_aol_cancel_respects_routine_alert_preference_and_keeps_blindspot_warning(monkeypatch, event, show_alerts):
  from openpilot.selfdrive.car.aol_settings import AOLSettings
  sd, CS = alert_selfdrived(monkeypatch)
  sd.aol_settings = AOLSettings(show_alerts=show_alerts)
  alert_step(sd, CS)
  cancel = driver_stop(CS, 'cancel')
  for _ in range(6):
    alert = alert_step(sd, CS, cancel, event)
    assert sd.always_on_lateral.active
    if show_alerts or event == EventName.laneChangeBlocked:
      assert alert.alert_type == f'{EVENT_NAME[event]}/{ET.WARNING}'
      assert alert.audible_alert == EVENTS[event][ET.WARNING].audible_alert
    else:
      assert alert.alert_type == '' and alert.audible_alert == log.SelfdriveState.AudibleAlert.none
    assert not sd._retained_aol_fault_warnings


def recovering_state():
  state = step(AlwaysOnLateralState())
  step(state, now=10.01, ready=False, recoverable_fault=True, firmware_allowed=False)
  assert state.suspended and not state.active
  return state


RECOVERY_REQUEST_TIME = 11. + RECOVERY_DELAY


def clean_countdown(state, start=11., **kwargs):
  for i in range(round(RECOVERY_DELAY / .01) + 1):
    step(state, now=start+i*.01, firmware_suspended=True, firmware_allowed=False, **kwargs)
  return state


def test_transient_recovery_countdown_and_firmware_ack():
  state = recovering_state()
  step(state, now=11., firmware_suspended=True, firmware_allowed=False)
  assert state.rearming and state.suspended and not state.rearm_request and not state.requested
  clean_countdown(state)
  assert state.rearm_request and state.requested and not state.active
  step(state, now=RECOVERY_REQUEST_TIME + .01)
  assert state.active and not state.rearming and not state.rearm_request


def test_recovery_requires_exactly_one_continuously_clean_second():
  state = recovering_state()
  for i in range(100):
    step(state, now=11. + i * .01, firmware_suspended=True, firmware_allowed=False)
    assert state.rearming and state.suspended and not state.rearm_request and not state.requested
  step(state, now=11.999, firmware_suspended=True, firmware_allowed=False)
  assert state.suspended and not state.rearm_request and not state.requested
  step(state, now=12., firmware_suspended=True, firmware_allowed=False)
  assert state.rearming and state.rearm_request and state.requested and not state.active


def test_recovery_timeout_does_not_repeat_and_immediate_recurrence_requires_driver():
  state = clean_countdown(recovering_state())
  for i in range(1, 502):
    step(state, now=RECOVERY_REQUEST_TIME+i*.01, firmware_suspended=True, firmware_allowed=False)
  assert state.suspended and not state.rearming and not state.requested
  step(state, now=20., rearm=True)
  assert state.active
  state = clean_countdown(recovering_state())
  step(state, now=RECOVERY_REQUEST_TIME + .01)
  step(state, now=RECOVERY_REQUEST_TIME + .02, ready=False, recoverable_fault=True, firmware_allowed=False)
  clean_countdown(state, start=15.)
  assert state.suspended and not state.rearming


@pytest.mark.parametrize('gate', ['ready', 'supported'])
def test_independent_fault_cancels_transient_recovery(gate):
  state = recovering_state()
  step(state, now=10.02, **{gate: False})
  clean_countdown(state)
  assert state.suspended and not state.rearming and not state.rearm_request


@pytest.mark.parametrize('gate', ['paused', 'speed_available', 'recovery_allowed'])
def test_pause_speed_and_pedals_restart_recovery_countdown(gate):
  state = recovering_state()
  for i in range(50):
    step(state, now=11+i*.01, firmware_suspended=True, firmware_allowed=False)
  step(state, now=11.5, firmware_suspended=True, firmware_allowed=False, **{gate: gate == 'paused'})
  assert not state.rearming and not state.rearm_request
  for i in range(100):
    step(state, now=11.51+i*.01, firmware_suspended=True, firmware_allowed=False)
    assert state.suspended and not state.rearm_request and not state.requested
  step(state, now=12.51, firmware_suspended=True, firmware_allowed=False)
  assert state.rearm_request and state.requested and not state.active


@pytest.mark.parametrize('brief_quiet_sample', [False, True])
def test_driver_steering_qualifies_clean_time_but_request_waits_for_quiet(brief_quiet_sample):
  state = recovering_state()
  # Route 116's ordinary steering repeatedly ended quiet windows before one
  # second, despite the temporary EPS fault having already cleared.
  for i in range(201):
    steering_pressed = not (brief_quiet_sample and 40 <= i < 50)
    step(state, now=11. + i * .01, firmware_suspended=True, firmware_allowed=False, steering_pressed=steering_pressed)
    assert state.rearming and state.suspended and not state.rearm_request and not state.requested
    assert not state._auto_used
  # Two healthy seconds have accumulated while the driver steers. The first
  # quiet sample can request recovery without another full quiet-second wait.
  step(state, now=13.01, firmware_suspended=True, firmware_allowed=False)
  assert state.rearm_request and state.requested and not state.active and state._auto_used
  step(state, now=13.11, firmware_suspended=True, firmware_allowed=False, steering_pressed=True)
  assert state.rearm_request and state.requested and not state.suspended
  step(state, now=13.16, steering_pressed=True)
  assert state.active and not state.rearm_request and not state.rearming


@pytest.mark.parametrize('interruption', ['paused', 'speed_available', 'recovery_allowed', 'temporary_fault', 'independent_fault'])
def test_qualified_recovery_waiting_for_quiet_still_observes_fault_and_pause_gates(interruption):
  state = clean_countdown(recovering_state(), steering_pressed=True)
  assert state.rearming and state.suspended and not state.rearm_request
  if interruption in ('temporary_fault', 'independent_fault'):
    gates = {'ready': False, 'recoverable_fault': interruption == 'temporary_fault'}
  else:
    gates = {interruption: interruption == 'paused'}
  step(state, now=12.01, firmware_suspended=True, firmware_allowed=False, steering_pressed=True, **gates)
  assert state.suspended and not state.rearming and not state.rearm_request
  for i in range(100):
    step(state, now=12.02 + i * .01, firmware_suspended=True, firmware_allowed=False)
    assert state.suspended and not state.rearm_request and not state.requested
  step(state, now=13.02, firmware_suspended=True, firmware_allowed=False)
  assert state.rearm_request is (interruption != 'independent_fault')
  assert not state.active


def test_sample_gap_discards_clean_time_qualified_while_driver_was_steering():
  state = clean_countdown(recovering_state(), steering_pressed=True)
  step(state, now=30., firmware_suspended=True, firmware_allowed=False)
  assert state.rearming and state.suspended and not state.rearm_request and not state.requested
  clean_countdown(state, start=30.)
  assert state.rearm_request and state.requested and not state.active


def test_new_transient_fault_restarts_the_full_clean_second():
  state = recovering_state()
  for i in range(50):
    step(state, now=11+i*.01, firmware_suspended=True, firmware_allowed=False)
  step(state, now=11.5, ready=False, recoverable_fault=True, firmware_suspended=True, firmware_allowed=False)
  assert state.suspended and not state.rearming and not state.rearm_request
  for i in range(100):
    step(state, now=11.51+i*.01, firmware_suspended=True, firmware_allowed=False)
    assert state.suspended and not state.rearm_request and not state.requested
  step(state, now=12.51, firmware_suspended=True, firmware_allowed=False)
  assert state.rearm_request and state.requested and not state.active


def test_sample_gap_cannot_count_as_clean_recovery_time():
  state = recovering_state()
  step(state, now=11., firmware_suspended=True, firmware_allowed=False)
  step(state, now=30., firmware_suspended=True, firmware_allowed=False)
  assert state.suspended and state.rearming and not state.rearm_request


@pytest.mark.parametrize('fault', ['espActive', 'espDisabled', 'steerFaultTemporary'])
def test_selfdrived_classifies_only_isolated_transient_vehicle_faults(monkeypatch, fault):
  sd, CS = ready_selfdrived(monkeypatch)
  sd.update_always_on_lateral(CS)
  setattr(CS, fault, True)
  sd.update_always_on_lateral(CS)
  assert sd.always_on_lateral.suspended and sd.always_on_lateral._recoverable
  sd.events.add(EventName.commIssue)
  sd.update_always_on_lateral(CS)
  assert not sd.always_on_lateral._recoverable


@pytest.mark.parametrize('braking', [False, True])
def test_selfdrived_brake_preference_preserves_gear_and_fault_gates(monkeypatch, braking):
  from openpilot.selfdrive.car.aol_settings import AOLSettings
  sd, CS = ready_selfdrived(monkeypatch)
  sd.aol_settings = AOLSettings(steer_when_braking=braking)
  sd.update_always_on_lateral(CS)
  CS.brakePressed = True
  sd.events.add(EventName.pedalPressed)
  sd.update_always_on_lateral(CS)
  assert sd.always_on_lateral.active is braking
  assert not sd.enabled
  CS.gearShifter = 'reverse'
  sd.events.add(EventName.reverseGear)
  sd.update_always_on_lateral(CS)
  assert not sd.always_on_lateral.active
  assert not sd.always_on_lateral.suspended


def test_saved_speed_threshold_pauses_without_fault(monkeypatch):
  from openpilot.selfdrive.car.aol_settings import AOLSettings
  sd, CS = ready_selfdrived(monkeypatch)
  sd.aol_settings = AOLSettings(min_speed_kph=80.)
  sd.update_always_on_lateral(CS)  # 72 km/h
  assert not sd.always_on_lateral.requested and not sd.always_on_lateral.suspended
  CS.vEgo = 81 * CV.KPH_TO_MS
  sd.update_always_on_lateral(CS)
  assert sd.always_on_lateral.active


def test_steering_override_during_recovery_waits_for_panda_ack():
  state = clean_countdown(recovering_state())
  assert state.rearm_request and state.requested and not state.active
  # F1: driver torque was observed 100.115 ms after the request, and Panda's
  # acknowledgement arrived 155.483 ms after it. This used to relatch the host.
  step(state, now=RECOVERY_REQUEST_TIME + .100115, steering_pressed=True, firmware_suspended=True, firmware_allowed=False)
  assert state.rearm_request and state.rearming and state.requested and not state.suspended
  step(state, now=RECOVERY_REQUEST_TIME + .155483, steering_pressed=True)
  assert state.active and not state.suspended and not state.rearm_request and not state.rearming
  step(state, now=RECOVERY_REQUEST_TIME + .2, steering_pressed=True)
  assert state.active and not state.rearm_request
  # The successful attempt is still consumed: a new fault cannot immediately
  # start another automatic recovery, even with the driver's hands quiet.
  step(state, now=RECOVERY_REQUEST_TIME + .21, ready=False, recoverable_fault=True, firmware_allowed=False)
  clean_countdown(state, start=15.)
  assert state.suspended and not state.rearming and not state.rearm_request


@pytest.mark.parametrize('gate', ['ready', 'supported', 'paused', 'speed_available', 'recovery_allowed'])
def test_hard_gate_during_recovery_cannot_be_overridden_by_late_ack(gate):
  state = clean_countdown(recovering_state())
  step(state, now=RECOVERY_REQUEST_TIME + .1, steering_pressed=True, firmware_suspended=True, firmware_allowed=False,
       **{gate: gate == 'paused'})
  assert state.suspended and not state.requested and not state.rearm_request
  step(state, now=RECOVERY_REQUEST_TIME + .15, steering_pressed=True)
  assert state.suspended and not state.active
  clean_countdown(state, start=15.)
  assert state.suspended and not state.rearming and not state.rearm_request


def test_steering_override_cannot_extend_recovery_ack_timeout():
  state = clean_countdown(recovering_state())
  for i in range(1, 102):
    step(state, now=RECOVERY_REQUEST_TIME+i*.01, steering_pressed=True, firmware_suspended=True, firmware_allowed=False)
  assert state.suspended and not state.requested and not state.rearming and not state.rearm_request
  clean_countdown(state, start=16.)
  assert state.suspended and not state.rearm_request


@pytest.mark.parametrize('interruption', ['steering', 'brake', 'regen', 'park', 'reverse', 'temporary_fault', 'steering_disengage'])
def test_selfdrived_recovery_distinguishes_steering_override_from_hard_gates(monkeypatch, interruption):
  from openpilot.selfdrive.car.aol_settings import AOLSettings
  sd, CS = ready_selfdrived(monkeypatch)
  sd.aol_settings = AOLSettings(steer_when_braking=True)
  sd.always_on_lateral = clean_countdown(recovering_state())
  CS.steeringPressed = True
  if interruption == 'brake':
    CS.brakePressed = True
  elif interruption == 'regen':
    CS.regenBraking = True
  elif interruption in ('park', 'reverse'):
    CS.gearShifter = interruption
  elif interruption == 'temporary_fault':
    CS.steerFaultTemporary = True
  elif interruption == 'steering_disengage':
    CS.steeringDisengage = True

  def update(now, acknowledged=False):
    monkeypatch.setattr('openpilot.selfdrive.selfdrived.selfdrived.time.monotonic', lambda: now)
    sd.car_state_mono_time = now
    sd.sm.logMonoTime = {service: int(now*1e9) for service in sd.sm}
    sd.sm.recv_time = dict.fromkeys(sd.sm, now)
    sd.sm['pandaStates'][0].lateralAllowed = acknowledged
    sd.sm['pandaStates'][0].lateralSuspended = not acknowledged
    sd.update_always_on_lateral(CS)

  update(RECOVERY_REQUEST_TIME + .100115)
  if interruption == 'steering':
    assert sd.always_on_lateral.rearm_request and not sd.always_on_lateral.suspended
    update(RECOVERY_REQUEST_TIME + .155483, acknowledged=True)
    assert sd.always_on_lateral.active and not sd.always_on_lateral.rearm_request
  else:
    assert sd.always_on_lateral.suspended and not sd.always_on_lateral.rearm_request
    CS.brakePressed = CS.regenBraking = CS.steerFaultTemporary = CS.steeringDisengage = False
    CS.gearShifter = 'drive'
    update(RECOVERY_REQUEST_TIME + .155483, acknowledged=True)
    assert sd.always_on_lateral.suspended and not sd.always_on_lateral.active


@pytest.mark.parametrize('event', [EventName.steerSaturated, EventName.belowSteerSpeed, EventName.preLaneChangeLeft,
                                  EventName.preLaneChangeRight, EventName.laneChange, EventName.resumeRequired])
@pytest.mark.parametrize('show_alerts', [False, True])
def test_aol_routine_alerts_follow_live_preference(monkeypatch, event, show_alerts):
  from openpilot.selfdrive.car.aol_settings import AOLSettings
  sd, CS = alert_selfdrived(monkeypatch)
  sd.aol_settings = AOLSettings(show_alerts=show_alerts)
  alert = alert_step(sd, CS, event)
  assert sd.always_on_lateral.active
  if show_alerts:
    assert alert.alert_type == f'{EVENT_NAME[event]}/{ET.WARNING}'
  else:
    assert alert.alert_type == ''
    assert alert.alert_text_1 == alert.alert_text_2 == ''
    assert alert.audible_alert == log.SelfdriveState.AudibleAlert.none


@pytest.mark.parametrize('event_persists', [False, True])
def test_hiding_aol_alerts_immediately_clears_cached_steering_limit(monkeypatch, event_persists):
  from openpilot.selfdrive.car.aol_settings import AOLSettings
  sd, CS = alert_selfdrived(monkeypatch)
  sd.aol_settings = AOLSettings(show_alerts=True)
  first = alert_step(sd, CS, EventName.steerSaturated)
  assert first.alert_type == f'steerSaturated/{ET.WARNING}'
  assert first.audible_alert == log.SelfdriveState.AudibleAlert.promptRepeat
  sd.aol_settings = AOLSettings(show_alerts=False)
  alert = alert_step(sd, CS, *((EventName.steerSaturated,) if event_persists else ()))
  assert alert.alert_type == '' and alert.audible_alert == log.SelfdriveState.AudibleAlert.none
  assert not sd.AM.alerts[first.alert_type].active(sd.sm.frame)
  # Restoring the setting shows a current warning and leaves shared EVENTS intact.
  sd.aol_settings = AOLSettings(show_alerts=True)
  alert = alert_step(sd, CS, EventName.steerSaturated)
  assert alert.alert_type == first.alert_type and alert.audible_alert == first.audible_alert


@pytest.mark.parametrize('show_alerts', [False, True])
def test_aol_alert_preference_does_not_silence_cruise_warning(monkeypatch, show_alerts):
  from openpilot.selfdrive.car.aol_settings import AOLSettings
  sd, CS = alert_selfdrived(monkeypatch, cruise=True)
  sd.aol_settings = AOLSettings(show_alerts=show_alerts)
  alert = alert_step(sd, CS, EventName.steerSaturated)
  assert sd.enabled
  assert alert.alert_type == f'steerSaturated/{ET.WARNING}'
  assert alert.audible_alert == log.SelfdriveState.AudibleAlert.promptRepeat


@pytest.mark.parametrize('event', [EventName.laneChangeBlocked, EventName.ldw, EventName.manualRestart,
                                  EventName.driverDistracted1, EventName.driverDistracted2, EventName.driverDistracted3,
                                  EventName.driverUnresponsive1, EventName.driverUnresponsive2, EventName.driverUnresponsive3,
                                  EventName.fcw, EventName.aeb, EventName.stockAeb])
def test_aol_quiet_mode_keeps_safety_alerts(monkeypatch, event):
  sd, CS = alert_selfdrived(monkeypatch)
  alert_step(sd, CS)
  alert = alert_step(sd, CS, event)
  assert alert.alert_type.startswith(f'{EVENT_NAME[event]}/')
  expected = EVENTS[event][alert.event_type]
  assert alert.alert_text_1 == expected.alert_text_1
  assert alert.audible_alert == expected.audible_alert


@pytest.mark.parametrize('action', ['brake', 'regen', 'parking'])
def test_show_aol_alerts_restores_pause_chime_and_live_off_clears_it(monkeypatch, action):
  from openpilot.selfdrive.car.aol_settings import AOLSettings
  sd, CS = alert_selfdrived(monkeypatch)
  sd.aol_settings = AOLSettings(show_alerts=True)
  alert_step(sd, CS)
  event = driver_stop(CS, action)
  alert = alert_step(sd, CS, event)
  key = f'{EVENT_NAME[event]}/{ET.USER_DISABLE}'
  assert alert.alert_type == key and alert.audible_alert == log.SelfdriveState.AudibleAlert.disengage
  assert key in sd._aol_pause_alerts
  sd.aol_settings = AOLSettings(show_alerts=False)
  assert alert_step(sd, CS, event).audible_alert == log.SelfdriveState.AudibleAlert.none
  assert not sd.AM.alerts[key].active(sd.sm.frame)


def test_live_aol_quiet_choice_preserves_cruise_disengagement_chime(monkeypatch):
  from openpilot.selfdrive.car.aol_settings import AOLSettings
  sd, CS = alert_selfdrived(monkeypatch, cruise=True)
  sd.aol_settings = AOLSettings(show_alerts=True)
  alert_step(sd, CS)
  event = driver_stop(CS, 'brake')
  assert alert_step(sd, CS, event).audible_alert == log.SelfdriveState.AudibleAlert.disengage
  key = f'pedalPressed/{ET.USER_DISABLE}'
  end_frame = sd.AM.alerts[key].end_frame
  assert key not in sd._aol_pause_alerts
  sd.aol_settings = AOLSettings(show_alerts=False)
  assert alert_step(sd, CS, event).audible_alert == log.SelfdriveState.AudibleAlert.disengage
  assert sd.AM.alerts[key].end_frame == end_frame


@pytest.mark.parametrize('action', ['brake', 'regen', 'parking'])
def test_aol_pause_does_not_relabel_overlapping_cruise_chime(monkeypatch, action):
  from openpilot.selfdrive.car.aol_settings import AOLSettings
  sd, CS = alert_selfdrived(monkeypatch, cruise=True)
  sd.aol_settings = AOLSettings(show_alerts=True)
  alert_step(sd, CS)
  event = driver_stop(CS, action)
  assert alert_step(sd, CS, event).audible_alert == log.SelfdriveState.AudibleAlert.disengage
  key = f'{EVENT_NAME[event]}/{ET.USER_DISABLE}'
  entry = sd.AM.alerts[key]
  original_duration = (entry.start_frame, entry.end_frame)
  assert key not in sd._aol_pause_alerts

  CS.brakePressed = CS.regenBraking = CS.parkingBrake = False
  alert_step(sd, CS)
  assert sd.always_on_lateral.active and not sd.enabled
  event = driver_stop(CS, action)
  assert alert_step(sd, CS, event).audible_alert == log.SelfdriveState.AudibleAlert.disengage
  assert (entry.start_frame, entry.end_frame) == original_duration
  assert key not in sd._aol_pause_alerts
  sd.aol_settings = AOLSettings(show_alerts=False)
  assert alert_step(sd, CS, event).audible_alert == log.SelfdriveState.AudibleAlert.disengage
  assert (entry.start_frame, entry.end_frame) == original_duration
