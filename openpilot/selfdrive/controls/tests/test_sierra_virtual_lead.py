"""Exercise real planner inputs, obstacle parameters and serialized HUD fields together."""
from types import SimpleNamespace
from unittest.mock import patch

import numpy as np
import pytest

from opendbc.car.gm.values import CAR
from opendbc.car.structs import car
from openpilot.cereal import log, messaging
from openpilot.selfdrive.controls.lib import longitudinal_planner as planner
from openpilot.selfdrive.controls.lib.e2e_stop import E2EStopTarget
from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import STOP_DISTANCE
from openpilot.selfdrive.controls.tests.test_e2e_stop import model, stop_at
from openpilot.selfdrive.controls.tests.test_stop_horizon import early_model
from openpilot.selfdrive.modeld.constants import ModelConstants


class Inputs(dict):
  def __init__(self):
    names = ('carState', 'carControl', 'controlsState', 'selfdriveState', 'modelV2', 'radarState', 'vehicleParameters')
    super().__init__({name: getattr(messaging.new_message(name), name) for name in names})
    self.logMonoTime = dict.fromkeys(names, 100_000_000_000)
    self.valid = True
    self['selfdriveState'].enabled = self['carControl'].longActive = True
    self['controlsState'].longControlState = 'pid'
    cs = self['carState']
    cs.canValid = True
    cs.vEgo, cs.vCruise, cs.gearShifter = 12., 60., 'drive'
    self['modelV2'].init('leadsV3', 2)
    for lead in self['modelV2'].leadsV3:
      lead.a = [0.] * len(ModelConstants.LEAD_T_IDXS)

  def all_checks(self):
    return self.valid

  def run_frame(self, lp, trajectory=None, acceleration=-1., stop=False):
    self.logMonoTime['modelV2'] += 50_000_000
    md = self['modelV2']
    trajectory = trajectory or early_model()
    md.position.x, md.position.y = trajectory.position.x, trajectory.position.y
    md.velocity.x, md.velocity.y = trajectory.velocity.x, trajectory.velocity.y
    md.position.t = ModelConstants.T_IDXS
    md.orientationRate.z = [0.] * len(ModelConstants.T_IDXS)
    md.action.desiredAcceleration, md.action.shouldStop = acceleration, stop
    messages = {}
    with patch.object(planner, 'REPLAY', True):
      lp.update(self)
      lp.publish(self, SimpleNamespace(send=lambda name, event: messages.update({name: event.to_bytes()})))
    with log.Event.from_bytes(messages['longitudinalPlan']) as event:
      return event.longitudinalPlan.as_builder()


def make_planner(fingerprint=CAR.CHEVROLET_SILVERADO, longitudinal=True):
  cp = car.CarParams.new_message(carFingerprint=str(fingerprint), openpilotLongitudinalControl=longitudinal, longitudinalActuatorDelay=.5)
  return planner.LongitudinalPlanner(cp, init_v=12.)


def test_first_green_is_an_obstacle_before_confirmation_and_never_fakes_a_car():
  sm, lp = Inputs(), make_planner()
  for i in range(11):
    distance = 70. - .6 * i
    plan = sm.run_frame(lp, early_model(distance))
    state = plan.stopTarget
    assert state.approaching == (i < 10)
    assert state.active == (i == 10)
    assert not plan.shouldStop and not state.holding
    assert plan.e2eStopActive and not plan.hasLead and not plan.fcw
    assert plan.e2eStopDistance == pytest.approx(distance)
    assert (state.approachDistance if state.approaching else state.distance) == pytest.approx(distance)
    for k in (2, 6):
      np.testing.assert_allclose(lp.mpc.params[:, k], distance + STOP_DISTANCE, atol=1e-4)
    assert lp.mpc.solution_status == 0


@pytest.mark.parametrize('field', ['brakePressed', 'gasPressed', 'regenBraking', 'vehicleSensorsInvalid', 'espActive',
                                   'canValid', 'longActive', 'enabled', 'off', 'reverse', 'invalid', 'withdrawal'])
def test_green_withdraws_immediately(field):
  sm, lp = Inputs(), make_planner()
  assert sm.run_frame(lp).stopTarget.approaching
  prediction = early_model()
  if field == 'longActive':
    sm['carControl'].longActive = False
  elif field == 'enabled':
    sm['selfdriveState'].enabled = False
  elif field == 'invalid':
    sm.valid = False
  elif field == 'off':
    sm['controlsState'].longControlState = 'off'
  elif field == 'reverse':
    sm['carState'].gearShifter = 'reverse'
  elif field == 'withdrawal':
    prediction = model(speed=12., brake=0.)
  else:
    setattr(sm['carState'], field, field != 'canValid')
  plan = sm.run_frame(lp, prediction)
  assert not plan.e2eStopActive and not plan.stopTarget.approaching and not plan.stopTarget.active
  assert plan.e2eStopDistance == -1.
  assert not plan.stopTarget.holding
  np.testing.assert_array_equal(lp.mpc.params[:, 6], 1e4)


@pytest.mark.parametrize('which', ['leadOne', 'leadTwo'])
def test_green_respects_real_lead_and_reacquires_current_distance(which):
  sm, lp = Inputs(), make_planner()
  assert sm.run_frame(lp).stopTarget.approaching
  lead = getattr(sm['radarState'], which)
  lead.present, lead.dRel, lead.vLead, lead.aLeadTau = True, 40., 15., 1.5
  plan = sm.run_frame(lp)
  assert plan.hasLead and not plan.e2eStopActive and not plan.stopTarget.approaching
  np.testing.assert_array_equal(lp.mpc.params[:, 6], 1e4)
  lead.dRel = 90.
  plan = sm.run_frame(lp, early_model(65.))
  assert plan.hasLead and plan.stopTarget.approaching and plan.e2eStopDistance == pytest.approx(65.)
  np.testing.assert_allclose(lp.mpc.params[:, 6], 65. + STOP_DISTANCE, atol=1e-4)


@pytest.mark.parametrize('limit', ['lead_distance', 'lead_stop_distance'])
def test_filtered_target_cannot_remain_behind_a_cut_in(limit):
  target = E2EStopTarget()
  for i, distance in enumerate((48., 15.)):
    now = 100. + .05 * i
    target.update(eligible=True, model=stop_at(distance), now=now, model_time=now, v_ego=8.,
                  e2e_accel=-1., e2e_stop=False, **{limit: 24. if i else None})
    assert (target.virtual_distance is not None) == (i == 0)
  assert not target.active and not target.approaching


@pytest.mark.parametrize(('fingerprint', 'longitudinal'), [(CAR.CHEVROLET_SILVERADO, False), (CAR.CHEVROLET_EQUINOX, True)])
def test_unrelated_vehicle_or_stock_acc_has_no_virtual_lead(fingerprint, longitudinal):
  sm, lp = Inputs(), make_planner(fingerprint, longitudinal)
  plan = sm.run_frame(lp)
  assert not plan.e2eStopActive and not plan.stopTarget.approaching
  np.testing.assert_array_equal(lp.mpc.params[:, 6], 1e4)
