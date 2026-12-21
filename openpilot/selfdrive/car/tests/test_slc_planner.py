"""Exercise the native planner, MPC and E2E selection with SLC in the cruise helper."""
import pytest

from opendbc.car.gm.tests.test_sierra_torque import interface
from opendbc.car.structs import car
from openpilot.cereal import log
from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.car.cruise import VCruiseHelper
from openpilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlanner, LongitudinalPlanSource


@pytest.mark.parametrize('menu,limit,desired,expected,preloaded', [
  (130., 120., 1.5, 0., False),    # mapped maximum
  (100., 120., 1.5, 0., False),    # current limit exceeds the menu speed
  (130., 120., -1., -1., False),   # a slower E2E request still wins at the ceiling
  (130., 110., 1.5, -.5, False),   # lower map target uses the native cruise deceleration
  (110., 100., 1.5, 0., True),    # SET at 120 keeps the measured speed above both the map and menu
  (110., 100., -1., -1., True),    # E2E can request more braking
])
def test_native_planner_obeys_selected_ceiling_and_preserves_e2e_braking(menu, limit, desired, expected, preloaded):
  cp = interface().CP
  cs = car.CarState(canValid=True, vEgo=120 / 3.6, cruiseState={'available': True})
  model = log.ModelDataV2()
  model.init('leadsV3', 2)
  model.action.desiredAcceleration = desired

  class Inputs(dict):
    logMonoTime = {'modelV2': 0}

    def all_checks(self):
      return True

  sm = Inputs(carState=cs, carControl=car.CarControl(longActive=True), modelV2=model,
              selfdriveState=log.SelfdriveState(enabled=True, active=True, personality='standard'),
              controlsState=log.ControlsState(longControlState='pid'), radarState=log.RadarState(),
              vehicleParameters=log.VehicleParameters())
  helper = VCruiseHelper(cp)
  if preloaded:
    helper.update_v_cruise(cs, False, True, map_enabled=True, map_speed=limit / 3.6, map_gps_time=99., now=99.)
  helper.initialize_v_cruise(cs, menu)
  planner = LongitudinalPlanner(cp, init_v=cs.vEgo)
  # Hold the measured speed fixed while the stock jerk limiter settles.
  for frame in range(50):
    t = 100. + frame * DT_MDL
    helper.update_v_cruise(cs, True, True, map_enabled=True, map_speed=limit / 3.6, map_gps_time=t, now=t)
    cs.vCruise = helper.v_cruise_kph
    assert cs.vCruise == (max(120., limit) if preloaded else limit)
    planner.update(sm)
  assert planner.output_a_target == pytest.approx(expected, abs=1e-5)
  assert planner.mpc.source == (LongitudinalPlanSource.e2e if desired < 0 else LongitudinalPlanSource.cruise)
