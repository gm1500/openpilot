import math
import unittest
from types import SimpleNamespace

from opendbc.car.structs import car
from openpilot.selfdrive.car.cruise import VCruiseHelper, ButtonType, IMPERIAL_INCREMENT, ENGAGE_WINDOW
from openpilot.selfdrive.car.map_cruise import read_map_speed, read_map_display, real_lead_present


class TestMapCruise(unittest.TestCase):
  def setUp(self):
    self.helper = VCruiseHelper(car.CarParams(openpilotLongitudinalControl=True, pcmCruise=False))
    self.cs = car.CarState(vEgo=40 / 3.6, cruiseState={'available': True})
    self.helper.initialize_v_cruise(self.cs, 40)
    self.now = 100.
    self.limit = 50.
    self.enabled = True
    self.toggle = True
    self.metric = True

  def tick(self, button=None, pressed=False, ticks=1, fix_time=None):
    for _ in range(ticks):
      self.now += .01
      self.cs.buttonEvents = [] if button is None else [car.CarState.ButtonEvent(type=button, pressed=pressed)]
      self.helper.update_v_cruise(self.cs, self.enabled, self.metric, map_enabled=self.toggle,
                                 map_speed=None if self.limit is None else self.limit / 3.6,
                                 map_gps_time=self.now if fix_time is None else fix_time, now=self.now)

  def tap(self, button):
    self.tick(button, True)
    self.tick(button, False)

  def test_default_off_call_preserves_legacy(self):
    for button, expected in ((ButtonType.accelCruise, 41), (ButtonType.decelCruise, 40)):
      for pressed in (True, False):
        self.cs.buttonEvents = [car.CarState.ButtonEvent(type=button, pressed=pressed)]
        self.helper.update_v_cruise(self.cs, True, True)
      self.assertEqual(self.helper.v_cruise_kph, expected)

  def test_pcm_lateral_only_and_noncar_are_not_overridden(self):
    for kwargs in ({'pcmCruise': True, 'openpilotLongitudinalControl': True},
                   {'pcmCruise': False, 'openpilotLongitudinalControl': False},
                   {'notCar': True, 'openpilotLongitudinalControl': True},
                   {'passive': True, 'openpilotLongitudinalControl': True}):
      self.helper = VCruiseHelper(car.CarParams(**kwargs))
      self.helper.initialize_v_cruise(self.cs, 40)
      self.cs.cruiseState.speed = self.cs.cruiseState.speedCluster = 40 / 3.6
      self.tick(ticks=210)
      self.assertAlmostEqual(self.helper.v_cruise_kph, 40, places=4)
      self.assertEqual(self.helper.map_cruise.state(True), 'unsupported')
      self.assertIsNone(self.helper.map_cruise.adjusting_kph)

  def test_disengaged_and_unavailable_never_auto_engage(self):
    self.enabled = False
    self.tick(ticks=210)
    self.assertEqual(self.helper.v_cruise_kph, 40)
    self.cs.cruiseState.available = False
    self.enabled = True
    self.tick(ticks=210)
    self.assertEqual(self.helper.v_cruise_kph, 255)
    self.assertIsNone(self.helper.map_cruise.adjusting_kph)

  def test_new_map_limits_replace_a_lower_set_and_initial_menu_speed(self):
    self.tick()
    self.assertEqual(self.helper.v_cruise_kph, 50)
    self.assertFalse(self.helper.map_cruise.driver_speed_override)
    self.assertEqual(self.helper.map_cruise.adjusting_kph, 50)
    for limit in (30, 25, 100, 120):
      self.limit = limit
      self.tick()
      self.assertEqual(self.helper.v_cruise_kph, limit)
      self.assertEqual(self.helper.v_cruise_cluster_kph, limit)
      self.assertEqual(self.helper.map_cruise.target_kph, limit)
      self.assertEqual(self.helper.map_cruise.state(True), 'active')

  def engage(self, speed, initial=120, button=ButtonType.decelCruise):
    self.cs.vEgo = speed / 3.6
    self.enabled = False
    self.tick(button, True)
    self.tick(button, False)
    self.helper.initialize_v_cruise(self.cs, initial)
    self.enabled = True
    self.tick(ticks=5)

  def test_set_uses_higher_of_measured_speed_and_map_or_menu(self):
    for limit, speed, expected in [(100, 130, 130), (100, 111.9, 111.9), (100, 90, 100), (130, 125, 130),
                                   (130, 80, 130), (None, 130, 130), (None, 85, 120), (110, 160, 145), (30, 20, 30)]:
      with self.subTest(limit=limit, speed=speed):
        self.limit = limit
        self.engage(speed)
        self.assertEqual(self.helper.v_cruise_kph, expected)
        self.assertEqual(self.helper.v_cruise_cluster_kph, expected)
        self.cs.vEgo = 140 / 3.6
        self.tick()
        self.assertEqual(self.helper.v_cruise_kph, expected)  # never chase speed drift

  def test_resume_does_not_convert_speed_drift_into_a_higher_set(self):
    self.limit = 100
    self.engage(130)
    self.tap(ButtonType.accelCruise)
    self.assertEqual(self.helper.map_cruise.state(True), 'paused')
    self.limit = 70
    self.engage(135, initial=90, button=ButtonType.accelCruise)
    self.assertEqual(self.helper.v_cruise_kph, 131)
    self.assertEqual(self.helper.map_cruise.state(True), 'paused')
    self.limit = 80
    self.tick()
    self.assertEqual(self.helper.v_cruise_kph, 80)

  def test_same_limit_after_gap_retains_set_until_speed_changes(self):
    self.limit = 100
    self.engage(110)
    self.assertIsNone(self.helper.map_cruise.adjusting_kph)
    for limit, expected in [(None, 110), (100, 110), (90, 90), (100, 100), (140, 140)]:
      self.limit = limit
      self.tick(ticks=100)
      self.assertEqual(self.helper.v_cruise_kph, expected)

  def test_resume_uses_pre_update_set_even_when_first_enabled_frame_sees_higher_limit(self):
    self.limit = 90
    self.tick()
    self.enabled = False
    self.limit = 110
    self.tick(ButtonType.resumeCruise, True)
    self.enabled = True
    self.tick(ButtonType.resumeCruise, False)
    self.helper.initialize_v_cruise(self.cs, 120)
    self.tick()
    self.assertEqual(self.helper.v_cruise_kph, 90)
    self.assertTrue(self.helper.map_cruise.driver_speed_override)

  def test_delayed_resume_is_consumed_once_and_expires_on_cancel_set_or_timeout(self):
    for edge, delay, expected in [(None, 3, 110), (ButtonType.cancel, 3, 80), (ButtonType.decelCruise, 3, 80), (None, ENGAGE_WINDOW + 1, 80)]:
      with self.subTest(edge=edge, delay=delay):
        self.limit = 100
        self.engage(110)
        self.enabled = False
        self.cs.vEgo = 70 / 3.6
        self.limit = 80
        self.tick(ButtonType.accelCruise, True)
        self.tick(ButtonType.accelCruise, False)
        self.tick(edge)
        self.tick(ticks=delay)
        self.enabled = True
        self.tick()
        self.helper.initialize_v_cruise(self.cs, 120)
        self.tick()
        self.assertEqual(self.helper.v_cruise_kph, expected)
        self.enabled = False
        self.tick()
        self.helper.initialize_v_cruise(self.cs, 120)
        self.assertEqual(self.helper.v_cruise_kph, 80)

  def test_first_limit_after_unmapped_set_or_resume_takes_over(self):
    for button in (ButtonType.accelCruise, ButtonType.decelCruise):
      with self.subTest(button=button):
        self.limit = 50
        self.engage(40)
        self.limit = None
        self.engage(125, button=button)
        self.assertEqual(self.helper.v_cruise_kph, 50 if button == ButtonType.accelCruise else 125)
        self.limit = 100
        self.tick()
        self.assertEqual(self.helper.v_cruise_kph, 100)

  def test_gas_set_reselects_map_or_menu_without_changing_normal_minus(self):
    self.limit = 100
    self.engage(110)
    self.tap(ButtonType.decelCruise)
    self.assertEqual(self.helper.v_cruise_kph, 109)
    self.cs.gasPressed = True
    self.cs.vEgo = 95 / 3.6
    self.tap(ButtonType.decelCruise)
    self.assertEqual(self.helper.v_cruise_kph, 100)
    self.limit = None
    self.tap(ButtonType.decelCruise)
    self.assertEqual(self.helper.v_cruise_kph, 120)
    self.assertEqual(self.helper.map_cruise.state(True), 'fallback')
    self.cs.vEgo = 127 / 3.6
    self.tap(ButtonType.decelCruise)
    self.assertEqual(self.helper.v_cruise_kph, 127)

  def test_stale_reordered_and_invalid_data_do_not_release_cap(self):
    self.helper.initialize_v_cruise(self.cs, 130)
    self.limit = 90
    self.tick()
    stamp = self.now
    for limit, fix_time in ((120, stamp-.5), (120, stamp-4), (120, stamp+1), (120, 0),
                            (math.nan, None), (math.inf, None), (146, None), (7, None), (None, None)):
      self.limit = limit
      self.tick(fix_time=fix_time)
      self.assertEqual(self.helper.v_cruise_kph, 90)
      self.assertEqual(self.helper.map_cruise.state(True), 'waiting')
      self.assertIsNone(self.helper.map_cruise.adjusting_kph)
    self.limit = 110
    self.tick()
    self.assertEqual(self.helper.v_cruise_kph, 110)
    self.limit = 145
    self.tick()
    self.assertEqual(self.helper.v_cruise_kph, 145)

  def test_disabling_slc_holds_the_visible_set_and_clears_the_hidden_ceiling(self):
    self.helper.initialize_v_cruise(self.cs, 130)
    self.limit = 90
    self.tick()
    self.toggle = False
    self.limit = 60
    self.tick()
    self.assertEqual(self.helper.map_cruise.state(True), 'off')
    self.assertEqual(self.helper.v_cruise_kph, 90)
    self.tap(ButtonType.accelCruise)
    self.assertEqual(self.helper.v_cruise_kph, 91)
    self.toggle = True
    self.tick()
    self.assertEqual(self.helper.v_cruise_kph, 60)
    self.limit = 120
    self.tick()
    self.assertEqual(self.helper.v_cruise_kph, 120)

  def test_plus_minus_starts_at_displayed_speed_and_stays_bounded(self):
    self.helper.initialize_v_cruise(self.cs, 125)
    self.limit = 100
    self.tick()
    self.tap(ButtonType.decelCruise)
    self.assertEqual(self.helper.v_cruise_kph, 99)
    self.limit = 120
    self.tick()
    self.assertEqual(self.helper.v_cruise_kph, 120)
    self.metric = False
    self.tap(ButtonType.accelCruise)
    self.assertEqual(self.helper.v_cruise_kph, 120 + IMPERIAL_INCREMENT)
    self.limit = 80
    self.tick()
    for n in range(1, 5):
      self.tap(ButtonType.accelCruise)
      self.assertEqual(self.helper.v_cruise_kph, 80 + n * IMPERIAL_INCREMENT)
      self.assertEqual(self.helper.map_cruise.state(True), 'paused')
    self.limit = 120
    self.tick()
    self.assertEqual(self.helper.v_cruise_kph, 120)

  def test_tap_back_to_the_target_clears_override_without_pinning_set(self):
    self.limit = 100
    self.engage(85)
    self.tap(ButtonType.accelCruise)
    self.assertEqual(self.helper.v_cruise_kph, 101)
    self.assertIs(self.helper.map_cruise.driver_speed_override, True)
    self.tap(ButtonType.decelCruise)
    self.assertEqual(self.helper.v_cruise_kph, 100)
    self.assertIs(self.helper.map_cruise.driver_speed_override, False)
    self.limit = 120
    self.tick()
    self.assertEqual(self.helper.v_cruise_kph, 120)

  def test_five_up_and_back_to_110_does_not_pin_the_next_120(self):
    self.limit = 110
    self.engage(108)
    for button, expected in [(ButtonType.accelCruise, 115), (ButtonType.decelCruise, 110)]:
      self.tick(button, True)
      self.tick(ticks=51)
      self.tick(button, False)
      self.assertEqual(self.helper.v_cruise_kph, expected)
    self.limit = 120
    self.tick()
    self.assertEqual(self.helper.v_cruise_kph, 120)
    self.assertFalse(self.helper.map_cruise.driver_speed_override)

  def test_new_lower_limit_after_dropout_wins_and_toggle_resets_override(self):
    self.limit = 100
    self.engage(85)
    self.limit = None
    self.tap(ButtonType.accelCruise)
    self.limit = 70
    self.tick()
    self.assertEqual(self.helper.v_cruise_kph, 70)
    self.tap(ButtonType.accelCruise)
    self.assertEqual(self.helper.v_cruise_kph, 71)
    self.toggle = False
    self.tick()
    self.assertEqual(self.helper.v_cruise_kph, 71)
    self.toggle = True
    self.tick()
    self.assertEqual(self.helper.v_cruise_kph, 70)

  def test_button_release_cannot_override_a_simultaneous_unseen_lower_limit(self):
    self.limit = 100
    self.engage(80)
    self.tick(ButtonType.decelCruise, True)
    self.limit = 70
    self.tick(ButtonType.decelCruise, False)
    self.assertEqual(self.helper.v_cruise_kph, 70)
    self.tap(ButtonType.accelCruise)
    self.assertEqual(self.helper.v_cruise_kph, 71)

  def test_manual_adjustment_during_map_loss_expires_at_different_limit(self):
    self.helper.initialize_v_cruise(self.cs, 130)
    self.tick()
    self.limit = None
    self.tap(ButtonType.decelCruise)
    self.assertEqual(self.helper.v_cruise_kph, 49)
    self.limit = 120
    self.tick()
    self.assertEqual(self.helper.v_cruise_kph, 120)

  def test_long_button_hold_and_explicit_set_with_pedal(self):
    self.helper.initialize_v_cruise(self.cs, 130)
    self.limit = 120
    self.tick(ButtonType.accelCruise, True)
    self.limit = 90
    self.tick(ticks=104)
    self.assertEqual(self.helper.v_cruise_kph, 100)  # two five-km/h steps from 90
    self.tick(ButtonType.accelCruise, False)
    self.assertEqual(self.helper.v_cruise_kph, 100)
    self.cs.gasPressed = True
    self.cs.vEgo = 135/3.6
    self.limit = 70
    self.tick()
    self.assertEqual(self.helper.v_cruise_kph, 70)  # gas alone cannot select a speed
    self.tap(ButtonType.decelCruise)
    self.cs.gasPressed = False
    self.tick()
    self.assertEqual(self.helper.v_cruise_kph, 135)
    self.assertEqual(self.helper.map_cruise.state(True), 'paused')

  def test_holding_minus_with_gas_uses_steps_and_never_commits_short_set(self):
    self.limit = 100
    self.engage(90)
    self.cs.gasPressed, self.cs.vEgo = True, 125 / 3.6
    self.tick(ButtonType.decelCruise, True)
    self.tick(ticks=51)
    self.assertEqual(self.helper.v_cruise_kph, 95)
    self.cs.vEgo = 127 / 3.6
    self.tick(ticks=50)
    self.tick(ButtonType.decelCruise, False)
    self.assertEqual(self.helper.v_cruise_kph, 90)
    self.cs.gasPressed = False
    self.tap(ButtonType.decelCruise)
    self.assertEqual(self.helper.v_cruise_kph, 89)

  def test_green_pulse_settles_and_does_not_restart_with_speed_drift(self):
    self.helper.initialize_v_cruise(self.cs, 130)
    self.limit = 110
    self.tick()
    self.assertEqual(self.helper.map_cruise.adjusting_kph, 110)
    self.cs.vEgo = 110/3.6
    self.tick(ticks=120)
    self.assertIsNone(self.helper.map_cruise.adjusting_kph)
    self.cs.vEgo = 116/3.6
    self.tick()
    self.assertIsNone(self.helper.map_cruise.adjusting_kph)
    self.limit = 100
    self.tick()
    self.assertEqual(self.helper.map_cruise.adjusting_kph, 100)
    self.cs.brakePressed = True
    self.tick()
    self.assertIsNone(self.helper.map_cruise.adjusting_kph)

  def test_transport_staleness_and_heading(self):
    class SM(dict):
      pass
    sm = SM(mapSpeedLimit=SimpleNamespace(gpsMonoTime=int(100e9), speedLimit=50 / 3.6, headingValid=True,
                                        positionEstimated=False, positionMonoTime=0, distanceAhead=0.))
    sm.valid = {'mapSpeedLimit': True}
    sm.logMonoTime = {'mapSpeedLimit': int(100e9)}
    sm.recv_time = {'mapSpeedLimit': 100.}
    self.assertAlmostEqual(read_map_speed(sm, 100.)[0], 50 / 3.6)
    self.assertIsNone(read_map_speed(sm, 101.)[0])
    sm.recv_time['mapSpeedLimit'] = 101.
    self.assertIsNone(read_map_speed(sm, 101.)[0])  # stale publisher, fresh receiver
    sm.logMonoTime['mapSpeedLimit'] = int(104e9)
    sm.recv_time['mapSpeedLimit'] = 104.
    self.assertIsNone(read_map_speed(sm, 104.)[0])  # fresh publisher, stale fix
    sm['mapSpeedLimit'].gpsMonoTime = int(104e9)
    sm['mapSpeedLimit'].headingValid = False
    self.assertIsNone(read_map_speed(sm, 104.)[0])
    sm['mapSpeedLimit'].headingValid = True
    sm.recv_time['mapSpeedLimit'] = 50000.  # host uptime is unrelated to recorded GPS/CAN time
    self.assertIsNone(read_map_speed(sm, 104.)[0])
    self.assertAlmostEqual(read_map_speed(sm, 104., replay=True)[0], 50 / 3.6)
    self.assertIsNone(read_map_speed(sm, 105., replay=True)[0])

  def test_projected_position_has_separate_freshness_and_preserves_true_gps_age(self):
    from openpilot.cereal import log
    class SM(dict):
      pass
    event = log.Event.new_message(valid=True, logMonoTime=int(100e9))
    msg = event.init('mapSpeedLimit')
    msg.speedLimit, msg.headingValid = 60 / 3.6, True
    msg.gpsMonoTime = 0  # no live GPS this trip; never relabel the stored point as a new fix
    msg.positionEstimated, msg.positionMonoTime = True, int(100e9)
    with log.Event.from_bytes(event.to_bytes()) as decoded:
      sm = SM(mapSpeedLimit=decoded.mapSpeedLimit)
      sm.valid = {'mapSpeedLimit': True}
      sm.logMonoTime = {'mapSpeedLimit': int(100e9)}
      sm.recv_time = {'mapSpeedLimit': 100.}
      self.assertAlmostEqual(read_map_speed(sm, 100.)[0] * 3.6, 60., places=4)
      self.assertEqual(decoded.mapSpeedLimit.gpsMonoTime, 0)
      sm.logMonoTime['mapSpeedLimit'] = int(101e9)
      sm.recv_time['mapSpeedLimit'] = 101.
      self.assertIsNone(read_map_speed(sm, 101.)[0])
    msg.positionEstimated = False
    sm['mapSpeedLimit'] = msg
    self.assertIsNone(read_map_speed(sm, 100.)[0])

  def test_held_sign_is_hidden_when_not_selectable(self):
    from openpilot.cereal import log
    class SM(dict):
      pass
    event = log.Event.new_message(valid=False, logMonoTime=int(101e9))
    msg = event.init('mapSpeedLimit')
    msg.displayValidDEPRECATED = True
    msg.displaySpeedLimitDEPRECATED = 110 / 3.6
    msg.displayGpsMonoTimeDEPRECATED = int(100e9)
    msg.gpsMonoTime = int(101e9)
    msg.headingValid = True
    msg.speedLimit = 110 / 3.6
    with log.Event.from_bytes(event.to_bytes()) as decoded:
      sm = SM(mapSpeedLimit=decoded.mapSpeedLimit)
      sm.valid = {'mapSpeedLimit': decoded.valid}
      sm.logMonoTime = {'mapSpeedLimit': decoded.logMonoTime}
      sm.recv_time = {'mapSpeedLimit': 101.}
      self.assertIsNone(read_map_display(sm, 101.))
      self.assertIsNone(read_map_speed(sm, 101.)[0])
      sm.logMonoTime['mapSpeedLimit'] = int(102.1e9)
      sm.recv_time['mapSpeedLimit'] = 102.1
      self.assertIsNone(read_map_display(sm, 102.1))  # a new packet cannot prolong old display data

  def test_advisory_sign_serialization_does_not_override_legal_target(self):
    from openpilot.cereal import log
    class SM(dict):
      pass
    for legal in (0., 100 / 3.6):
      event = log.Event.new_message(valid=legal > 0, logMonoTime=int(100e9))
      msg = event.init('mapSpeedLimit')
      self.assertFalse(msg.displayIsAdvisoryDEPRECATED)  # older recordings decode as legal signs
      msg.speedLimit = legal
      msg.gpsMonoTime = int(100e9)
      msg.headingValid = True
      msg.displayValidDEPRECATED = True
      msg.displaySpeedLimitDEPRECATED = 50 / 3.6
      msg.displayGpsMonoTimeDEPRECATED = int(100e9)
      msg.displayIsAdvisoryDEPRECATED = True
      with log.Event.from_bytes(event.to_bytes()) as decoded:
        sm = SM(mapSpeedLimit=decoded.mapSpeedLimit)
        sm.valid = {'mapSpeedLimit': decoded.valid}
        sm.logMonoTime = {'mapSpeedLimit': decoded.logMonoTime}
        sm.recv_time = {'mapSpeedLimit': 100.}
        self.assertTrue(decoded.mapSpeedLimit.displayIsAdvisoryDEPRECATED)
        if legal:
          self.assertAlmostEqual(read_map_display(sm, 100.), legal, places=5)
          self.assertAlmostEqual(read_map_speed(sm, 100.)[0], legal, places=5)
        else:
          self.assertIsNone(read_map_display(sm, 100.))
          self.assertIsNone(read_map_speed(sm, 100.)[0])

  def test_fresh_advisory_fallback_preserves_legal_priority_and_validity(self):
    from openpilot.cereal import log
    class SM(dict):
      pass
    event = log.Event.new_message(valid=True, logMonoTime=int(100e9))
    msg = event.init('mapSpeedLimit')
    msg.gpsMonoTime = int(100e9)
    msg.headingValid = True
    msg.advisorySpeed = 50 / 3.6
    msg.displayValidDEPRECATED = True
    msg.displaySpeedLimitDEPRECATED = 30 / 3.6  # display selection/hold is never the fallback source
    msg.displayGpsMonoTimeDEPRECATED = int(100e9)
    for legal, expected in ((0., 50.), (100., 100.), (40., 40.)):
      msg.speedLimit = legal / 3.6
      event.clear_write_flag()
      with log.Event.from_bytes(event.to_bytes()) as decoded:
        sm = SM(mapSpeedLimit=decoded.mapSpeedLimit)
        sm.valid = {'mapSpeedLimit': decoded.valid}
        sm.logMonoTime = {'mapSpeedLimit': decoded.logMonoTime}
        sm.recv_time = {'mapSpeedLimit': 100.}
        self.assertAlmostEqual(read_map_speed(sm, 100.)[0] * 3.6, expected, places=4)
        self.assertAlmostEqual(read_map_display(sm, 100.) * 3.6, expected, places=4)
    sm['mapSpeedLimit'] = msg
    msg.speedLimit = 0.
    self.assertIsNone(read_map_speed(sm, 101.)[0])  # stale publisher
    sm.logMonoTime['mapSpeedLimit'] = int(104e9)
    sm.recv_time['mapSpeedLimit'] = 104.
    self.assertIsNone(read_map_speed(sm, 104.)[0])  # fresh publisher, stale GPS
    msg.gpsMonoTime = int(104e9)
    msg.headingValid = False
    self.assertIsNone(read_map_speed(sm, 104.)[0])
    msg.headingValid = True
    sm.valid['mapSpeedLimit'] = False
    self.assertIsNone(read_map_speed(sm, 104.)[0])
    sm.valid['mapSpeedLimit'] = True
    for legal in (-1., math.nan, math.inf):
      msg.speedLimit = legal
      self.assertIsNone(read_map_speed(sm, 104.)[0])  # malformed legal data is not absence
    msg.speedLimit = msg.advisorySpeed = 0.
    self.assertIsNone(read_map_speed(sm, 104.)[0])  # held display alone is insufficient


class TestMapPulseLeadPresence(unittest.TestCase):
  def setUp(self):
    class SM(dict):
      pass
    self.sm = SM(longitudinalPlan=SimpleNamespace(longitudinalPlanSource='cruise'),
                 radarState=SimpleNamespace(leadOne=SimpleNamespace(present=True), leadTwo=SimpleNamespace(present=False)))
    self.sm.valid = dict.fromkeys(self.sm, True)
    self.sm.recv_frame = dict.fromkeys(self.sm, 20)
    self.sm.recv_time = dict.fromkeys(self.sm, 100.)
    self.sm.logMonoTime = dict.fromkeys(self.sm, int(100e9))

  def test_either_real_lead_suppresses_pulse_independently_of_plan_source(self):
    plan, radar = self.sm['longitudinalPlan'], self.sm['radarState']
    for source in ('cruise', 'lead0', 'lead1', 'e2e'):
      plan.longitudinalPlanSource = source
      for lead_one, lead_two in ((True, False), (False, True), (True, True), (False, False)):
        radar.leadOne.present, radar.leadTwo.present = lead_one, lead_two
        with self.subTest(source=source, lead_one=lead_one, lead_two=lead_two):
          self.assertEqual(real_lead_present(self.sm, 10, 100.), lead_one or lead_two)

  def test_stale_invalid_or_previous_drive_radar_cannot_suppress_pulse(self):
    self.assertFalse(real_lead_present(self.sm, 10, 100.31))
    self.assertFalse(real_lead_present(self.sm, 10, 99.9))
    for name, value in (('valid', False), ('recv_frame', 9), ('recv_time', 99.), ('logMonoTime', int(99e9))):
      data = getattr(self.sm, name)
      old = data['radarState']
      data['radarState'] = value
      self.assertFalse(real_lead_present(self.sm, 10, 100.), name)
      data['radarState'] = old

  def test_plan_health_does_not_override_fresh_lead_presence(self):
    for name, value in (('valid', False), ('recv_frame', 9), ('recv_time', 99.), ('logMonoTime', int(99e9))):
      getattr(self.sm, name)['longitudinalPlan'] = value
    self.assertTrue(real_lead_present(self.sm, 10, 100.))


if __name__ == '__main__':
  unittest.main()
