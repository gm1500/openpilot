"""Exercise the native planner, MPC and E2E selection with SLC in the cruise helper."""
import pytest

from opendbc.car.gm.tests.test_sierra_torque import interface
from opendbc.car.structs import car
from openpilot.cereal import log
from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.car.cruise import VCruiseHelper
from openpilot.selfdrive.car.map_cruise import MapPreview
from openpilot.selfdrive.car.slc_settings import SLCSettings
from openpilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlanner, LongitudinalPlanSource


@pytest.mark.parametrize('menu,limit,desired,expected,initial_limit', [
  (130., 120., 1.5, 0., None),    # mapped maximum
  (100., 120., 1.5, 0., None),    # current limit exceeds the menu speed
  (130., 120., -1., -1., None),   # a slower E2E request still wins at the ceiling
  (130., 110., 1.5, -.5, None),    # lower map target uses the native cruise deceleration
  (110., 100., 1.5, 0., 100.),    # SET at 120 keeps the measured speed above both the map and menu
  (110., 100., -1., -1., 100.),   # E2E can request more braking
  (110., 100., 1.5, 0., 130.),    # SET at 120 with a 100 preview holds through entry
  (110., 100., -1., -1., 130.),   # a held SET still allows E2E braking
])
def test_native_planner_obeys_selected_ceiling_and_preserves_e2e_braking(menu, limit, desired, expected, initial_limit):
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
  if initial_limit is not None:
    preview = MapPreview(limit / 3.6, 80., 2) if initial_limit != limit else None
    helper.update_v_cruise(cs, False, True, map_enabled=True, map_speed=initial_limit / 3.6, map_gps_time=99., now=99.,
                           map_preview=preview, slc_settings=SLCSettings(advance=True))
    assert helper.map_cruise.target_kph == limit
  helper.initialize_v_cruise(cs, menu)
  planner = LongitudinalPlanner(cp, init_v=cs.vEgo)
  # Hold the measured speed fixed while the stock jerk limiter settles.
  for frame in range(50):
    t = 100. + frame * DT_MDL
    helper.update_v_cruise(cs, True, True, map_enabled=True, map_speed=limit / 3.6, map_gps_time=t, now=t, slc_settings=SLCSettings(advance=True))
    cs.vCruise = helper.v_cruise_kph
    assert cs.vCruise == (max(120., limit) if initial_limit is not None else limit)
    planner.update(sm)
  assert planner.output_a_target == pytest.approx(expected, abs=1e-5)
  assert planner.mpc.source == (LongitudinalPlanSource.e2e if desired < 0 else LongitudinalPlanSource.cruise)
