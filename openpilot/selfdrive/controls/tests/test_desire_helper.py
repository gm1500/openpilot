import unittest
from itertools import product
from types import SimpleNamespace

from openpilot.cereal import log
from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.controls.lib.desire_helper import (
  DesireHelper, LaneChangeDirection, LaneChangeState, LANE_CHANGE_SPEED_MIN, LANE_CHANGE_START_TIME, LANE_CHANGE_TIME_MAX,
)


class TestDesireHelper(unittest.TestCase):
  def setUp(self):
    self.helper = DesireHelper()
    self.carstate = SimpleNamespace(vEgo=25., leftBlinker=False, rightBlinker=False,
                                    leftBlindspot=False, rightBlindspot=False, steeringPressed=False, steeringTorque=0.)

  def step(self, signal="off", active=True, prob=1., speed=25., blindspot=False, torque=0., frames=1,
           cruise_enabled=True, nudgeless=True, aol_nudgeless=False):
    self.carstate.leftBlinker = signal in ("left", "hazards")
    self.carstate.rightBlinker = signal in ("right", "hazards")
    self.carstate.leftBlindspot = self.carstate.rightBlindspot = blindspot
    self.carstate.steeringPressed = torque != 0.
    self.carstate.steeringTorque = torque
    self.carstate.vEgo = speed
    for _ in range(frames):
      self.helper.update(self.carstate, active, prob, cruise_enabled=cruise_enabled,
                         nudgeless=nudgeless, aol_nudgeless=aol_nudgeless)
    return self.helper.lane_change_state

  def assert_off(self):
    self.assertEqual(self.helper.lane_change_state, LaneChangeState.off)
    self.assertEqual(self.helper.lane_change_direction, LaneChangeDirection.none)
    self.assertEqual(self.helper.desire, log.Desire.none)
    self.assertEqual(self.helper.lane_change_timer, 0.)

  def start(self, signal="right", **kwargs):
    self.assertEqual(self.step(signal, **kwargs), LaneChangeState.preLaneChange)
    self.assertEqual(self.helper.desire, log.Desire.none)
    self.assertEqual(self.step(signal, **kwargs), LaneChangeState.laneChangeStarting)
    self.assertEqual(self.helper.desire, log.Desire.laneChangeLeft if signal == "left" else log.Desire.laneChangeRight)

  def test_nudgeless_in_either_direction(self):
    for signal in ("left", "right"):
      with self.subTest(signal=signal):
        self.setUp()
        self.start(signal)

  def test_switch_off_requires_matching_steering_nudge(self):
    for signal, torque in (("left", 1.), ("right", -1.)):
      with self.subTest(signal=signal):
        self.setUp()
        self.step(signal, nudgeless=False, frames=40)
        self.assertEqual(self.helper.lane_change_state, LaneChangeState.preLaneChange)
        self.assertEqual(self.helper.desire, log.Desire.none)
        self.step(signal, nudgeless=False, torque=-torque, frames=20)
        self.assertEqual(self.helper.lane_change_state, LaneChangeState.preLaneChange)
        self.assertEqual(self.step(signal, nudgeless=False, torque=torque), LaneChangeState.laneChangeStarting)

  def test_aol_requires_both_settings_and_active_steering(self):
    for active, nudgeless, aol_nudgeless in product((False, True), repeat=3):
      with self.subTest(active=active, nudgeless=nudgeless, aol_nudgeless=aol_nudgeless):
        self.setUp()
        self.step("right", active=active, cruise_enabled=False, nudgeless=nudgeless,
                  aol_nudgeless=aol_nudgeless, torque=-1., frames=20)
        if active and nudgeless and aol_nudgeless:
          self.assertEqual(self.helper.lane_change_state, LaneChangeState.laneChangeStarting)
        else:
          self.assert_off()

  def test_cruise_nudgeless_does_not_require_aol_setting(self):
    self.start(aol_nudgeless=False)

  def test_upstream_engagement_with_held_signal_can_prepare(self):
    self.step("right", active=False, frames=10)
    self.assert_off()
    self.start()

  def test_steering_held_through_engagement_requires_release_and_new_nudge(self):
    for signal, torque in (("left", 1.), ("right", -1.)):
      with self.subTest(signal=signal):
        self.setUp()
        self.step(signal, active=False, nudgeless=False, torque=torque, frames=10)
        self.assert_off()
        self.assertEqual(self.step(signal, nudgeless=False, torque=torque, frames=20), LaneChangeState.preLaneChange)
        self.assertEqual(self.helper.desire, log.Desire.none)
        self.assertEqual(self.step(signal, nudgeless=False), LaneChangeState.preLaneChange)
        self.assertEqual(self.step(signal, nudgeless=False, torque=torque), LaneChangeState.laneChangeStarting)

  def test_reengagement_does_not_reuse_an_accepted_held_nudge(self):
    self.start(nudgeless=False, torque=-1.)
    self.step("right", active=False, nudgeless=False, torque=-1.)
    self.assert_off()
    self.assertEqual(self.step("right", nudgeless=False, torque=-1., frames=20), LaneChangeState.preLaneChange)
    self.assertEqual(self.helper.desire, log.Desire.none)
    self.step("right", nudgeless=False)
    self.assertEqual(self.step("right", nudgeless=False, torque=-1.), LaneChangeState.laneChangeStarting)

  def test_held_steering_does_not_block_authorized_nudgeless_lane_changes(self):
    for cruise_enabled, aol_nudgeless in ((True, False), (False, True)):
      with self.subTest(cruise_enabled=cruise_enabled):
        self.setUp()
        settings = {"cruise_enabled": cruise_enabled, "aol_nudgeless": aol_nudgeless, "torque": -1.}
        self.step("right", active=False, frames=10, **settings)
        self.assert_off()
        self.start(**settings)

  def test_upstream_held_signal_rearms_after_completion(self):
    self.start()
    self.helper.lane_change_timer = LANE_CHANGE_START_TIME
    self.assertEqual(self.step("right", prob=0.), LaneChangeState.preLaneChange)
    self.assertEqual(self.helper.desire, log.Desire.none)
    self.assertEqual(self.step("right"), LaneChangeState.laneChangeStarting)

  def test_held_signal_still_needs_new_nudge_with_setting_off(self):
    self.start(nudgeless=False, torque=-1.)
    self.helper.lane_change_timer = LANE_CHANGE_START_TIME
    self.step("right", nudgeless=False, prob=0.)
    self.assertEqual(self.step("right", nudgeless=False, frames=20), LaneChangeState.preLaneChange)
    self.assertEqual(self.step("right", nudgeless=False, torque=-1.), LaneChangeState.laneChangeStarting)

  def test_upstream_updates_pending_direction(self):
    self.step("right", nudgeless=False)
    self.assertEqual(self.step("left", nudgeless=False), LaneChangeState.preLaneChange)
    self.assertEqual(self.helper.lane_change_direction, LaneChangeDirection.left)
    self.assertEqual(self.step("left", nudgeless=False, torque=1.), LaneChangeState.laneChangeStarting)

  def test_completion_without_signal_finishes(self):
    self.start()
    self.step(prob=0., frames=int(LANE_CHANGE_START_TIME / DT_MDL) + 2)
    self.assert_off()

  def test_completion_requires_time_and_low_probability(self):
    self.start()
    self.step(prob=0.)
    self.assertEqual(self.helper.lane_change_state, LaneChangeState.laneChangeStarting)
    self.step(prob=1., frames=int(1. / DT_MDL))
    self.assertEqual(self.helper.lane_change_state, LaneChangeState.laneChangeStarting)
    self.step(prob=0.)
    self.assert_off()

  def test_disabling_permission_clears_before_inference(self):
    for permission in ({"cruise_enabled": False}, {"cruise_enabled": False, "aol_nudgeless": True, "nudgeless": False}):
      with self.subTest(permission=permission):
        self.setUp()
        self.start()
        self.assertEqual(self.helper.prepare_model_desire(self.carstate, True, **permission), log.Desire.none)
        self.assert_off()

  def test_aol_opt_in_preserves_maneuver_when_cruise_disengages(self):
    self.start()
    self.assertEqual(self.helper.prepare_model_desire(self.carstate, True, cruise_enabled=False, aol_nudgeless=True),
                     log.Desire.laneChangeRight)
    self.step("right", cruise_enabled=False, aol_nudgeless=True)
    self.assertEqual(self.helper.lane_change_state, LaneChangeState.laneChangeStarting)

  def test_inactive_steering_clears_even_with_both_settings(self):
    self.start()
    self.assertEqual(self.helper.prepare_model_desire(self.carstate, False, cruise_enabled=True, aol_nudgeless=True), log.Desire.none)
    self.assert_off()

  def test_blindspot_blocks_nudgeless_and_nudged_maneuvers(self):
    for nudgeless, cruise_enabled in product((False, True), repeat=2):
      with self.subTest(nudgeless=nudgeless, cruise_enabled=cruise_enabled):
        self.setUp()
        settings = {"nudgeless": nudgeless, "cruise_enabled": cruise_enabled, "aol_nudgeless": True, "torque": -1.}
        self.step("right", blindspot=True, frames=20, **settings)
        if cruise_enabled or nudgeless:
          self.assertEqual(self.helper.lane_change_state, LaneChangeState.preLaneChange)
          self.assertEqual(self.helper.desire, log.Desire.none)
          self.assertEqual(self.step("right", **settings), LaneChangeState.laneChangeStarting)
        else:
          self.assert_off()

  def test_speed_and_hazards_interlocks(self):
    for kwargs in ({"signal": "hazards"}, {"signal": "right", "speed": LANE_CHANGE_SPEED_MIN - .1}):
      with self.subTest(kwargs=kwargs):
        self.setUp()
        self.step(frames=20, **kwargs)
        self.assert_off()
    self.setUp()
    self.start(speed=LANE_CHANGE_SPEED_MIN)

  def test_pending_maneuver_cancels_on_speed_or_signal_loss(self):
    for kwargs in ({"signal": "off"}, {"signal": "hazards"}, {"signal": "right", "speed": LANE_CHANGE_SPEED_MIN - .1}):
      with self.subTest(kwargs=kwargs):
        self.setUp()
        self.step("right", blindspot=True)
        self.step(**kwargs)
        self.assert_off()

  def test_timeout_resets_maneuver(self):
    self.start()
    self.step("right", frames=int(LANE_CHANGE_TIME_MAX / DT_MDL) + 3)
    self.assert_off()


if __name__ == "__main__":
  unittest.main()
