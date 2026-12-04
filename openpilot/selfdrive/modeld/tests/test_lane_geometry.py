import numpy as np
import pytest

from openpilot.selfdrive.modeld.constants import ModelConstants
from openpilot.selfdrive.modeld.lane_geometry import geometry_consensus
from openpilot.selfdrive.modeld.lane_policy import LanePolicy
from openpilot.selfdrive.modeld.tests.test_lane_policy import perception, step


def consensus(data):
  return geometry_consensus(np.array(ModelConstants.X_IDXS), *data['lane_lines'][0, 1:3, :, 0],
                            data['plan'][0, :, 0], data['plan'][0, :, 1], data['plan_stds'][0, :, 1])


def diverge(data, side):
  if side == 'path':
    data['plan'][0, :, 1] += .04 * data['plan'][0, :, 0]
  else:
    data['lane_lines'][0, 1 if side == 'left' else 2, :, 0] += .04 * np.array(ModelConstants.X_IDXS)


@pytest.mark.parametrize('offset', [-.7, 0., .7])
@pytest.mark.parametrize('curvature', [-.002, 0., .002])
def test_parallel_curves_agree_independently_of_lateral_offset(offset, curvature):
  assert consensus(perception(offset=offset, curvature=curvature)) == 'all'


@pytest.mark.parametrize('outlier', ['left', 'right', 'path'])
def test_unique_diverging_curve_is_excluded(outlier):
  data = perception()
  diverge(data, outlier)
  assert consensus(data) == outlier


def test_disagreement_without_an_agreeing_pair_is_ambiguous():
  data = perception()
  diverge(data, 'left')
  data['lane_lines'][0, 2, :, 0] -= .04 * np.array(ModelConstants.X_IDXS)
  assert consensus(data) == 'ambiguous'


@pytest.mark.parametrize('bad', ['short', 'reverse', 'nan', 'uncertain', 'negative_std', 'missing_std'])
def test_consensus_never_extrapolates_or_uses_invalid_uncertain_geometry(bad):
  data = perception(horizon=20. if bad == 'short' else 100.)
  if bad == 'reverse':
    data['plan'][0, 10, 0] = -1.
  elif bad == 'nan':
    data['lane_lines'][0, 1, 10, 0] = np.nan
  elif bad == 'uncertain':
    data['plan_stds'][0, :, 1] = .51
  elif bad == 'negative_std':
    data['plan_stds'][0, :, 1] = -.1
  elif bad == 'missing_std':
    data['plan_stds'] = np.zeros((1, 3, 3))
  assert consensus(data) == 'unavailable'


@pytest.mark.parametrize('side', ['left', 'right'])
def test_outlier_cannot_refresh_width_but_trusted_live_anchor_can_continue(side):
  policy, data = LanePolicy(), perception()
  step(policy, data, frames=100)
  learned = policy.learned_width
  diverge(data, side)
  step(policy, data, frames=20)
  assert policy.active and policy.learned_width == learned
  assert policy.width_age == pytest.approx(1.)
  assert (policy.left_source if side == 'left' else policy.right_source) == 'learnedWidth'
  assert policy.last_center_offset == pytest.approx(.25)
  # A long divergence cannot keep stale width alive indefinitely.
  step(policy, data, frames=1200)
  assert not policy.active and policy.learned_width is None


@pytest.mark.parametrize('bad', ['unlearned', 'blinker', 'lane_change', 'intent', 'uncertain_anchor', 'uncertain_path', 'ambiguous'])
def test_outlier_exclusion_requires_trusted_history_and_reliable_consensus(bad):
  policy, data = LanePolicy(), perception()
  step(policy, data, frames=20 if bad == 'unlearned' else 100)
  diverge(data, 'right')
  kwargs = {}
  if bad == 'blinker':
    kwargs['blinkers_active'] = True
  elif bad == 'lane_change':
    kwargs['lane_change_active'] = True
  elif bad == 'intent':
    data['desire_state'][0, 3] = .3
  elif bad == 'uncertain_anchor':
    data['lane_lines_stds'][0, 1, :, 0] = .3
  elif bad == 'uncertain_path':
    data['plan_stds'][0, :, 1] = 1.
  elif bad == 'ambiguous':
    data['lane_lines'][0, 1, :, 0] -= .04 * np.array(ModelConstants.X_IDXS)
  step(policy, data, **kwargs)
  assert not policy.active


def test_e2e_outlier_does_not_poison_width_from_two_agreeing_painted_lines():
  policy, data = LanePolicy(), perception()
  diverge(data, 'path')
  step(policy, data, frames=100)
  assert policy.active and policy.width_time == 3.
  assert policy.learned_width == pytest.approx(3.6)


def test_completed_width_and_three_shapes_bridge_small_narrow_estimate():
  policy = LanePolicy()
  step(policy, perception(width=2.72), frames=100)
  narrow = perception(width=2.498, offset=-.2)
  step(policy, narrow, frames=20)
  assert policy.active and policy.last_center_offset == pytest.approx(-.2)
  assert policy.learned_width == pytest.approx(2.72)
  assert policy.width_age == pytest.approx(1.)
  step(policy, perception(width=2.72))
  assert policy.active and policy.width_age == 0.


@pytest.mark.parametrize('bad', ['cold', 'unlearned', 'too_narrow', 'width_jump', 'path_outlier', 'uncertain', 'weak', 'expired'])
def test_extra_narrow_tolerance_is_bounded_and_cannot_acquire_a_lane(bad):
  policy = LanePolicy()
  if bad != 'cold':
    step(policy, perception(width=3.6 if bad == 'width_jump' else 2.72), frames=20 if bad == 'unlearned' else 100)
  data = perception(width=2.44 if bad == 'too_narrow' else 2.498)
  if bad == 'path_outlier':
    diverge(data, 'path')
  elif bad == 'uncertain':
    data['lane_lines_stds'][0, 1, :, 0] = .11
  elif bad == 'weak':
    data['lane_lines_prob'][0, 3] = .91
  elif bad == 'expired':
    policy.width_age = 60.
  step(policy, data)
  assert not policy.active
