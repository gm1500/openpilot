from itertools import product
from types import SimpleNamespace

import pytest

from openpilot.cereal import log
from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.controls.lib.desire_helper import (
  DesireHelper, LaneChangeDirection, LaneChangeState, LANE_CHANGE_SPEED_MIN, LANE_CHANGE_START_TIME, LANE_CHANGE_TIME_MAX,
)


class TestDesireHelper:
  def setup_method(self):
    self.helper = DesireHelper()
    self.carstate = SimpleNamespace()

  def step(self, signal="off", *, active=True, prob=1., speed=25., blindspot=False, torque=0., frames=1, **settings):
    self.carstate.leftBlinker = signal in ("left", "hazards")
    self.carstate.rightBlinker = signal in ("right", "hazards")
    self.carstate.leftBlindspot = self.carstate.rightBlindspot = blindspot
    self.carstate.steeringPressed = torque != 0.
    self.carstate.steeringTorque = torque
    self.carstate.vEgo = speed
    for _ in range(frames):
      self.helper.update(self.carstate, active, prob, **settings)
    return self.helper.lane_change_state

  def assert_off(self):
    assert self.helper.lane_change_state == LaneChangeState.off
    assert self.helper.lane_change_direction == LaneChangeDirection.none
    assert self.helper.desire == log.Desire.none
    assert self.helper.lane_change_timer == 0.

  def start(self, signal="right", **settings):
    self.step(nudgeless=True, **settings)
    assert self.step(signal, nudgeless=True, **settings) == LaneChangeState.preLaneChange
    assert self.helper.desire == log.Desire.none
    assert self.step(signal, nudgeless=True, **settings) == LaneChangeState.laneChangeStarting
    assert self.helper.desire == (log.Desire.laneChangeLeft if signal == "left" else log.Desire.laneChangeRight)

  @pytest.mark.parametrize("signal, torque", [("left", 1.), ("right", -1.)])
  def test_default_requires_new_matching_nudge(self, signal, torque):
    self.step(signal, active=False, torque=torque)
    self.assert_off()
    assert self.step(signal, torque=torque, frames=20) == LaneChangeState.preLaneChange
    assert self.step(signal, frames=20) == LaneChangeState.preLaneChange
    assert self.step(signal, torque=-torque) == LaneChangeState.preLaneChange
    assert self.step(signal, torque=torque) == LaneChangeState.laneChangeStarting
    self.helper.lane_change_timer = LANE_CHANGE_START_TIME
    assert self.step(signal, prob=0., frames=20) == LaneChangeState.preLaneChange
    assert self.step(signal, torque=torque) == LaneChangeState.laneChangeStarting

  @pytest.mark.parametrize("active, nudgeless, aol_nudgeless", list(product((False, True), repeat=3)))
  def test_aol_requires_both_settings_and_active_steering(self, active, nudgeless, aol_nudgeless):
    settings = {"active": active, "cruise_enabled": False, "nudgeless": nudgeless, "aol_nudgeless": aol_nudgeless}
    self.step(**settings)
    self.step("right", frames=20, **settings)
    if active and nudgeless and aol_nudgeless:
      assert self.helper.lane_change_state == LaneChangeState.laneChangeStarting
    else:
      self.assert_off()
      self.step("right", torque=-1., **settings)
      self.assert_off()

  @pytest.mark.parametrize("signal", ["left", "right"])
  def test_one_nudgeless_change_per_fresh_signal(self, signal):
    self.step(signal, active=False, nudgeless=True)
    self.step(signal, nudgeless=True, frames=20)
    self.assert_off()
    self.start(signal, speed=LANE_CHANGE_SPEED_MIN)
    self.step(signal, prob=0., nudgeless=True, frames=40)
    self.assert_off()
    self.start(signal)

  def test_activating_setting_cannot_consume_held_signal(self):
    self.step("right", frames=5)
    self.step("right", nudgeless=True, frames=5)
    self.assert_off()
    self.start()

  @pytest.mark.parametrize("signal, opposing", [("left", -1.), ("right", 1.)])
  def test_opposing_driver_input_cancels_pending_request(self, signal, opposing):
    self.step(nudgeless=True)
    self.step(signal, nudgeless=True)
    self.step(signal, nudgeless=True, torque=opposing)
    self.step(signal, nudgeless=True, frames=20)
    self.assert_off()
    self.start(signal)

  @pytest.mark.parametrize("cruise", [True, False])
  def test_blindspot_blocks_and_does_not_queue_automatic_change(self, cruise):
    settings = {"cruise_enabled": cruise, "aol_nudgeless": True}
    self.step(nudgeless=True, **settings)
    assert self.step("left", blindspot=True, nudgeless=True, frames=10, **settings) == LaneChangeState.preLaneChange
    assert self.helper.desire == log.Desire.none
    self.step("left", nudgeless=True, frames=10, **settings)
    self.assert_off()
    self.start("left", **settings)

  def test_blindspot_blocks_manual_nudge(self):
    assert self.step("right", blindspot=True, torque=-1., frames=10) == LaneChangeState.preLaneChange
    assert self.helper.desire == log.Desire.none
    assert self.step("right", torque=-1.) == LaneChangeState.laneChangeStarting

  @pytest.mark.parametrize("active, cruise, nudgeless, aol", [
    (False, True, True, True), (True, False, True, False), (True, False, False, True),
  ])
  def test_disabling_permission_clears_before_inference(self, active, cruise, nudgeless, aol):
    self.start()
    assert self.helper.prepare_model_desire(self.carstate, active, cruise_enabled=cruise, nudgeless=nudgeless,
                                            aol_nudgeless=aol) == log.Desire.none
    self.assert_off()

  def test_aol_opt_in_preserves_maneuver_when_cruise_disengages(self):
    self.start()
    settings = {"cruise_enabled": False, "nudgeless": True, "aol_nudgeless": True}
    assert self.helper.prepare_model_desire(self.carstate, True, **settings) == log.Desire.laneChangeRight
    assert self.step("right", **settings) == LaneChangeState.laneChangeStarting

  @pytest.mark.parametrize("signal, speed", [("off", 25.), ("hazards", 25.), ("right", LANE_CHANGE_SPEED_MIN - .1), ("left", 25.)])
  def test_pending_cancels_on_signal_or_speed_change(self, signal, speed):
    self.step(nudgeless=True)
    self.step("right", nudgeless=True)
    self.step(signal, speed=speed, nudgeless=True)
    self.assert_off()
    self.start()

  @pytest.mark.parametrize("changes", [
    {"rightBlindspot": True}, {"steeringPressed": True, "steeringTorque": 1.},
    {"leftBlinker": True}, {"rightBlinker": False}, {"vEgo": LANE_CHANGE_SPEED_MIN - .1},
  ])
  def test_recheck_inputs_before_first_automatic_model_pulse(self, changes):
    self.start()
    vars(self.carstate).update(changes)
    assert self.helper.prepare_model_desire(self.carstate, True, cruise_enabled=True, nudgeless=True) == log.Desire.none
    self.assert_off()

  def test_aol_to_cruise_ignores_held_torque(self):
    self.step("right", cruise_enabled=False, torque=-1.)
    self.assert_off()
    assert self.step("right", torque=-1., frames=10) == LaneChangeState.preLaneChange
    self.step("right")
    assert self.step("right", torque=-1.) == LaneChangeState.laneChangeStarting

  def test_hazards_cannot_become_a_signal(self):
    self.step(nudgeless=True)
    self.step("hazards", nudgeless=True)
    self.step("left", nudgeless=True, frames=5)
    self.assert_off()
    self.start("left")

  def test_timeout_resets_maneuver(self):
    self.start()
    self.step("right", nudgeless=True, frames=int(LANE_CHANGE_TIME_MAX / DT_MDL) + 3)
    self.assert_off()
