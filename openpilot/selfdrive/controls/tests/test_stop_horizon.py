import math
import unittest

from openpilot.selfdrive.controls.lib.e2e_stop import E2EStopTarget
from openpilot.selfdrive.controls.lib.model_intent import model_intent
from openpilot.selfdrive.controls.lib.stop_horizon import StopHorizon, horizon_stop
from openpilot.selfdrive.controls.tests.test_e2e_stop import model
from openpilot.selfdrive.modeld.constants import ModelConstants


def endpoint_model(distance=16., residual_speed=0.):
  prediction = model(speed=8., brake=2.)
  prediction.position.x = [x * distance / 16. for x in prediction.position.x]
  prediction.velocity.x = [max(residual_speed, v) for v in prediction.velocity.x]
  return prediction


class TestHorizonShape(unittest.TestCase):
  def test_compact_tail_has_time_remaining_and_preserves_existing_stop_position(self):
    prediction = endpoint_model()
    result = horizon_stop(prediction, 8.)
    self.assertEqual(result.distance, model_intent(prediction, 8.).stop_distance)
    self.assertGreater(result.remaining_time, 1.5)

  def test_geometry_can_qualify_without_near_zero_speed_or_stop_flag(self):
    prediction = endpoint_model(residual_speed=.7)
    self.assertEqual(model_intent(prediction, 8.).stop_distance, -1.)
    self.assertGreater(horizon_stop(prediction, 8.).distance, 15.)

  def test_finite_horizon_creeping_and_velocity_only_stop_do_not_qualify(self):
    moving_geometry = model(speed=8., brake=0.)
    moving_geometry.velocity.x = endpoint_model().velocity.x
    for prediction, speed in ((model(brake=0.), 15.), (model(speed=.2, brake=0.), .2),
                              (model(speed=8., brake=.4), 8.), (moving_geometry, 8.)):
      self.assertEqual(horizon_stop(prediction, speed).distance, -1.)

  def test_converging_tail_can_qualify_before_a_sustained_full_stop(self):
    prediction = model(speed=8., brake=.8)  # reaches zero only at the forecast end
    self.assertEqual(model_intent(prediction, 8.).stop_distance, -1.)
    result = horizon_stop(prediction, 8.)
    self.assertGreaterEqual(result.remaining_time, 1.5)
    self.assertEqual(result.distance, 40.)  # actual endpoint, no shortened-tail offset

  def test_partial_speed_reduction_and_stationary_creep_do_not_qualify(self):
    prediction = endpoint_model()
    prediction.velocity.x = [max(2., v / 2.) for v in prediction.velocity.x]
    self.assertEqual(horizon_stop(prediction, 4.).distance, -1.)
    self.assertEqual(horizon_stop(model(speed=.2, brake=0.), 0.).distance, -1.)

  def test_turn_with_flat_forward_component_is_not_a_stop(self):
    prediction = model(speed=8., brake=0.)
    prediction.position.x, prediction.position.y = prediction.position.y, prediction.position.x
    prediction.velocity.x, prediction.velocity.y = prediction.velocity.y, prediction.velocity.x
    self.assertEqual(horizon_stop(prediction, 8.).distance, -1.)

  def test_stop_then_launch_is_not_a_terminal_stop(self):
    prediction = endpoint_model()
    for i, t in enumerate(ModelConstants.T_IDXS):
      if t > 7.:
        prediction.position.x[i] += (t - 7.)**2
        prediction.velocity.x[i] = 2. * (t - 7.)
    self.assertEqual(horizon_stop(prediction, 8.).distance, -1.)

  def test_standstill_and_invalid_predictions(self):
    self.assertEqual(horizon_stop(model(speed=0.), 0.).distance, 0.)
    for bad in ([], [math.nan] * 33, [math.inf] * 33):
      prediction = endpoint_model()
      prediction.position.x = bad
      self.assertEqual(horizon_stop(prediction, 8.).distance, -1.)


class TestHorizonFreshness(unittest.TestCase):
  def test_repeated_frames_and_invalid_timing(self):
    horizon = StopHorizon()
    prediction = endpoint_model()
    horizon.update(prediction, now=100., model_time=100., v_ego=8.)
    observed = horizon.observation
    horizon.update(model(brake=0.), now=100.1, model_time=100., v_ego=8.)
    self.assertIs(horizon.observation, observed)
    horizon.update(prediction, now=100.4, model_time=100., v_ego=8.)
    self.assertEqual(horizon.observation.distance, -1.)
    for kwargs in ({'now': 101., 'model_time': 101.}, {'model_time': 99.9}, {'v_ego': math.nan}):
      horizon.reset()
      horizon.update(prediction, now=100., model_time=100., v_ego=8.)
      horizon.update(prediction, **({'now': 100.1, 'model_time': 100.1, 'v_ego': 8.} | kwargs))
      self.assertEqual(horizon.observation.distance, -1.)


class TestHorizonTarget(unittest.TestCase):
  def setUp(self):
    self.target = E2EStopTarget()

  def step(self, frame, **kwargs):
    now = 100. + frame * .05
    args = {'eligible': True, 'model': endpoint_model(16. - frame * .4), 'now': now, 'model_time': now,
            'v_ego': 8., 'e2e_accel': -1., 'e2e_stop': False}
    self.target.update(**(args | kwargs))
    return self.target

  def acquire(self, **kwargs):
    for frame in range(7):
      self.step(frame, **kwargs)
    self.assertTrue(self.target.active)

  def test_existing_trajectory_still_activates_immediately_without_offset(self):
    t = self.step(0)
    self.assertTrue(t.active)
    self.assertFalse(t.holding)
    self.assertEqual(t.distance, t.model_distance)
    self.assertAlmostEqual(t.distance, model_intent(endpoint_model(), 8.).stop_distance)

  def test_qualified_green_approach_creates_target_before_near_zero_or_stop_flag(self):
    for frame in range(7):
      prediction = endpoint_model(16. - frame * .4, residual_speed=.7)
      self.assertEqual(model_intent(prediction, 8.).stop_distance, -1.)
      t = self.step(frame, model=prediction)
      self.assertTrue(t.active)
      self.assertTrue(t.requested)
      self.assertFalse(t.holding)
      self.assertAlmostEqual(t.distance, 16. - frame * .4)

  def test_earlier_approach_uses_original_filter_and_cannot_push_stop_away(self):
    initial = self.step(0, model=endpoint_model(60., residual_speed=.7)).distance
    t = self.step(1, model=endpoint_model(54., residual_speed=.7))
    self.assertTrue(t.active)
    self.assertGreater(t.distance, 54.)
    self.assertLess(t.distance, initial - .4)
    previous = t.distance
    t = self.step(2, model=endpoint_model(65., residual_speed=.7))
    self.assertAlmostEqual(t.distance, previous - .4)

  def test_explicit_stop_can_confirm_a_fresh_endpoint_without_near_zero_velocity(self):
    t = self.step(0, model=endpoint_model(residual_speed=.7), e2e_stop=True)
    self.assertTrue(t.active)
    self.assertTrue(t.holding)
    self.assertFalse(t.approaching)
    self.assertAlmostEqual(t.distance, 16.)

  def test_approach_keeps_e2e_through_lead_overlap_and_releases_on_withdrawal(self):
    for frame, lead_stop in enumerate((None, 10., None, 15., None)):
      t = self.step(frame, model=endpoint_model(16. - frame * .4, residual_speed=.7), lead_stop_distance=lead_stop)
      self.assertTrue(t.requested)
      self.assertEqual(t.active, lead_stop is None)
      self.assertFalse(t.approaching)
      self.assertEqual(t.virtual_distance is None, lead_stop is not None)
    self.assertGreater(t.horizon.observation.distance, 0.)
    t = self.step(5, model=model(brake=0.))
    self.assertFalse(t.requested)
    self.assertFalse(t.approaching)
    self.assertEqual(t.approach_distance, -1.)

  def test_geometry_jitter_keeps_confirmed_near_zero_stop_but_withdrawal_releases(self):
    self.acquire()
    prediction = endpoint_model(13.2)
    prediction.position.x[-1] += 2.  # endpoint stability fails; near-zero intent still holds
    self.assertTrue(self.step(7, model=prediction).active)
    self.assertFalse(self.step(8, model=model(brake=0.), e2e_accel=.5).active)
    self.assertFalse(self.target.holding)
    self.assertEqual(self.target.distance, -1.)

  def test_explicit_stop_holds_immediately_without_inventing_a_position(self):
    t = self.step(0, model=model(brake=0.), v_ego=0., e2e_stop=True)
    self.assertTrue(t.requested)
    self.assertTrue(t.holding)
    self.assertFalse(t.active)

  def test_brake_hold_and_departure(self):
    self.acquire()
    self.assertTrue(self.step(7, model=model(speed=0.), v_ego=0., e2e_stop=True).holding)
    prediction = model(speed=0.)
    prediction.velocity.x = [max(0., 2 * (t - .85)) for t in ModelConstants.T_IDXS]
    prediction.position.x = [max(0., t - .85)**2 for t in ModelConstants.T_IDXS]
    self.assertFalse(self.step(8, model=prediction, v_ego=0., e2e_accel=.5).requested)

  def test_duplicate_lead_is_suppressed_but_distinct_stop_can_qualify(self):
    for frame in range(10):
      self.assertFalse(self.step(frame, lead_stop_distance=16. - frame * .4).active)
    self.target.reset()
    self.acquire(lead_stop_distance=30.)
    self.assertFalse(self.step(7, lead_stop_distance=13.).active)
    self.assertTrue(self.target.requested)  # model braking survives the obstacle handoff

  def test_disengagement_pedal_and_invalid_input_eligibility_clear_history(self):
    self.acquire()
    self.assertFalse(self.step(7, eligible=False).active)
    self.assertTrue(self.step(8, model=endpoint_model(residual_speed=.7)).active)


if __name__ == '__main__':
  unittest.main()


def early_model(distance=70., brake=-1.):
  from types import SimpleNamespace
  prediction = model(speed=12., brake=1.)
  prediction.position.x = [p * distance / 70. for p in prediction.position.x]
  prediction.action = SimpleNamespace(desiredAcceleration=brake)
  return prediction


def test_green_candidate_qualifies_across_fresh_travel_compensated_frames():
  target = E2EStopTarget()
  for i in range(11):
    now = 100. + .05 * i
    target.update(eligible=True, model=early_model(70. - .6 * i), now=now, model_time=now,
                  v_ego=12., e2e_accel=-1., e2e_stop=False)
    assert target.horizon.candidate.distance >= 0.
    assert target.requested
    assert target.active == (i == 10)
    assert target.approaching == (i < 10)
    assert target.virtual_distance is not None
    assert abs(target.virtual_distance - (70. - .6 * i)) < .01
    assert not target.holding
  assert abs(target.distance - 64.) < .01


def test_repeated_candidate_frame_cannot_build_qualification():
  horizon = StopHorizon()
  for i in range(6):
    horizon.update(early_model(), now=100. + i * .04, model_time=100., v_ego=12.)
  assert horizon.candidate.distance >= 0.
  assert horizon.stable_time == 0.
  assert horizon.observation.distance < 0.


def test_moving_endpoint_jumps_or_model_departure_do_not_commit():
  horizon = StopHorizon()
  for i in range(20):
    now = 100. + i * .05
    horizon.update(early_model(60. if i % 2 else 75.), now=now, model_time=now, v_ego=12.)
    assert horizon.observation.distance < 0.
  horizon.update(early_model(brake=.3), now=101., model_time=101., v_ego=12.)
  assert horizon.candidate.distance < 0.
  assert horizon.stable_time == 0.


def test_early_candidate_rejects_a_launch_and_a_turn_with_flat_forward_velocity():
  from openpilot.selfdrive.controls.lib.stop_horizon import horizon_candidate
  p = early_model()
  p.velocity.x[-2:] = [1., 2.]
  assert horizon_candidate(p, 12.).distance < 0.
  p = early_model()
  p.velocity.y = [12.] * 33
  assert horizon_candidate(p, 12.).distance < 0.
