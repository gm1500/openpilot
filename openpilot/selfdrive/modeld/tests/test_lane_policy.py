"""Behavioral coverage for paint-only centering on the model path."""
import copy
from types import SimpleNamespace

import numpy as np
import pytest

from openpilot.selfdrive.modeld.constants import ModelConstants
from openpilot.selfdrive.modeld.lane_policy import (
  ARM_TIME, CURVE_THRESHOLD, DT, ENGAGE_STEP, MAX_CORRECTION, RELEASE_STEP, LanePolicy,
  anchor_correction, correction_limit, curve_reversal_frames, is_enabled,
)


def perception(offset=0.25, width=3.6, probability=.99, curvature=0., horizon=100., std=.05):
  x = np.asarray(ModelConstants.X_IDXS)
  center = offset + .5 * curvature * x**2
  lanes = np.zeros((1, 4, len(x), 2))
  lanes[0, :, :, 0] = center + np.array([-1.5, -.5, .5, 1.5])[:, None] * width
  plan = np.zeros((1, len(x), ModelConstants.PLAN_WIDTH))
  plan_x = np.linspace(0., horizon, len(x))
  plan[0, :, 0] = plan_x
  plan[0, :, 1] = .5 * curvature * plan_x**2
  probs = np.zeros((1, 8))
  probs[0, 3] = probs[0, 5] = probability
  return {'lane_lines': lanes, 'lane_lines_stds': np.full_like(lanes, std),
          'lane_lines_prob': probs, 'plan': plan, 'plan_stds': np.full_like(plan, .1), 'desire_state': np.zeros((1, 8))}


def step(policy, data, frames=1, **kwargs):
  result = 0.
  kwargs.setdefault('lateral_active', True)
  curvature, speed = kwargs.pop('e2e_curvature', 0.), kwargs.pop('v_ego', 20.)
  for _ in range(frames):
    result = policy.update(data, curvature, speed,
                           lane_policy_enabled=True, **kwargs)
  return result


@pytest.mark.parametrize('offset', [-.4, -.15, .15, .4])
def test_centers_toward_painted_midpoint_with_bounded_entry(offset):
  policy = LanePolicy()
  data = perception(offset)
  result = step(policy, data, frames=round(ARM_TIME / DT) - 1)
  assert result == 0.
  assert not policy.active and policy.blending
  result = step(policy, data)
  assert policy.active and not policy.blending
  assert 0. < abs(result) <= ENGAGE_STEP + 1e-12
  assert result * offset > 0.
  result = step(policy, data, frames=100)
  assert 0. < abs(result) <= MAX_CORRECTION
  assert result * offset > 0.


def test_centered_lane_does_not_add_steering():
  policy = LanePolicy()
  assert step(policy, perception(0.), frames=100) == pytest.approx(0., abs=1e-12)


@pytest.mark.parametrize('offset', [-.25, .25])
@pytest.mark.parametrize('tail', ['stop', 'reverse', 'short'])
def test_low_speed_uses_only_the_moving_plan_before_a_stop(offset, tail):
  data = perception(offset, horizon=11.)
  if tail != 'short':
    data['plan'][0, :17, 0] = np.linspace(0., 11., 17)
    data['plan'][0, 17:, 0] = 11. if tail == 'stop' else 10.
    data['plan'][0, 17:, 1] = 10. * np.sign(offset)  # must not affect the midpoint
  before = data['plan'].copy()
  center = data['lane_lines'][0, 1:3, :, 0].mean(axis=0)
  correction, error, lookahead = anchor_correction(data, center, np.array(ModelConstants.X_IDXS), 5.)
  assert 8. <= lookahead <= 11.
  assert error == pytest.approx(offset)
  policy = LanePolicy()
  assert step(policy, data, frames=round(ARM_TIME / DT) - 1, v_ego=5.) == 0.
  assert step(policy, data, v_ego=5.) == pytest.approx(np.sign(offset) * ENGAGE_STEP)
  assert step(policy, data, frames=40, v_ego=5.) == pytest.approx(correction)
  assert correction == pytest.approx(np.sign(offset) * .002)
  np.testing.assert_array_equal(data['plan'], before)


@pytest.mark.parametrize('bad', ['short', 'late_start', 'early_stop', 'nan_x', 'nan_y', 'crawl', 'wide', 'std', 'weak'])
def test_low_speed_requires_usable_path_and_paint(bad):
  data = perception(horizon=11.)
  if bad == 'short':
    data = perception(horizon=7.9)
  elif bad == 'late_start':
    data['plan'][0, :, 0] += 5.
  elif bad == 'early_stop':
    data['plan'][0, 3, 0] = 0.
  elif bad in ('nan_x', 'nan_y'):
    data['plan'][0, 8, int(bad == 'nan_y')] = np.nan
  elif bad == 'wide':
    data['lane_lines'][0, 2, :, 0] += 2.
  elif bad == 'std':
    data['lane_lines_stds'][0, 1, 0, 0] = .31
  elif bad == 'weak':
    data['lane_lines_prob'][0, 3] = .60  # truncated horizon cannot establish three-way consensus
  policy = LanePolicy()
  assert step(policy, data, frames=40, v_ego=2.79 if bad == 'crawl' else 5., e2e_curvature=.001) == .001
  assert not policy.active and policy.correction == 0.


def test_stopped_lead_does_not_require_parallel_paint_at_55_m():
  data = perception(horizon=12.)
  x = np.asarray(ModelConstants.X_IDXS)
  data['lane_lines'][0, 2, x > 30., 0] += 2.
  policy = LanePolicy()
  assert step(policy, data, frames=40, v_ego=5.) > 0.
  data['lane_lines'][0, 2, x >= 9., 0] += 2.
  assert step(policy, data, v_ego=5.) == 0.
  assert not policy.active


@pytest.mark.parametrize('reason', ['steering_pressed', 'blinkers_active', 'lane_change_active', 'crawl', 'inactive', 'too_short'])
def test_immediate_release_of_short_path_correction(reason):
  policy, data = LanePolicy(), perception(horizon=12.)
  assert step(policy, data, frames=45, v_ego=6.) > MAX_CORRECTION
  if reason == 'too_short':
    data = perception(horizon=4.)
  flags = {reason: True} if reason.endswith(('_pressed', '_active')) else {}
  assert step(policy, data, v_ego=2. if reason == 'crawl' else 6., lateral_active=reason != 'inactive',
              e2e_curvature=.0003, **flags) == .0003
  assert policy.correction == 0.


def test_short_path_limit_tracks_speed_and_does_not_expand_highway_authority():
  policy, data = LanePolicy(), perception(.8)
  assert step(policy, data, frames=50, v_ego=5.) == pytest.approx(.002)
  for speed in np.linspace(5., 15.99, 120):
    added = step(policy, data, v_ego=speed)
    assert 0. < added <= correction_limit(speed) <= .002
    assert added * speed**2 <= .25 + 1e-12
  for speed in (16., 20., 28.):
    assert correction_limit(speed) == MAX_CORRECTION
    assert 0. < step(policy, data, v_ego=speed) <= MAX_CORRECTION
    assert step(LanePolicy(), perception(horizon=11.), frames=40, v_ego=speed) == 0.


def test_short_path_extra_authority_requires_strong_paired_paint():
  data = perception(.25, probability=.8)
  policy = LanePolicy()
  assert 0. < step(policy, data, frames=60, v_ego=5.) <= MAX_CORRECTION
  assert policy.active


def test_low_speed_probability_dip_releases_extra_correction_gradually():
  data, policy = perception(horizon=11.), LanePolicy()
  initial = step(policy, data, frames=45, v_ego=5.)
  data['lane_lines_prob'][0, 3] = .91
  assert step(policy, data, v_ego=5.) == pytest.approx(initial - RELEASE_STEP)
  assert step(policy, data, frames=15, v_ego=5.) == pytest.approx(MAX_CORRECTION)


def test_uncertain_near_paint_can_still_use_a_valid_normal_fit():
  policy, data = LanePolicy(), perception(horizon=76.)
  step(policy, data, frames=40, v_ego=16.)
  data['lane_lines_stds'][0, 1, 0, 0] = .31
  assert 0. < step(policy, data, v_ego=15.86) <= MAX_CORRECTION
  assert policy.active
  data['plan'][0, :, 0] *= .15  # cannot fall back to a short fit on this paint
  assert step(policy, data, v_ego=15.86) == 0.
  assert not policy.active


def test_low_speed_fit_ignores_samples_beyond_checked_width():
  # A 26 m stopping plan has no long-range consensus but does contain 22.7 m.
  data = perception(offset=0., horizon=26.)
  x = np.asarray(ModelConstants.X_IDXS)
  data['lane_lines'][0, 2, x > 20., 0] += 1.
  policy = LanePolicy()
  assert step(policy, data, frames=40, v_ego=9.) == pytest.approx(0.)
  assert policy.active


@pytest.mark.parametrize('speed', [2.8, 5., 12., 15.99])
def test_short_fit_tracks_the_existing_model_path_when_already_centered(speed):
  data = perception(offset=0., horizon=18.)
  x = np.asarray(ModelConstants.X_IDXS)
  # A common nonzero heading is not a centering error.
  data['plan'][0, :, 1] += .03 * data['plan'][0, :, 0]
  data['lane_lines'][0, :, :, 0] += .03 * x
  policy = LanePolicy()
  assert step(policy, data, frames=50, v_ego=speed, e2e_curvature=-.003) == pytest.approx(-.003)
  assert policy.active


def test_speed_transition_cannot_exceed_normal_rates_on_a_continuing_path():
  policy, data = LanePolicy(), perception(offset=.15)
  previous = step(policy, data, frames=50, v_ego=16.)
  for speed in (15.99, 15.95, 15.99, 16., 16.01, 15.98):
    current = step(policy, data, v_ego=speed)
    assert -RELEASE_STEP - 1e-12 <= current - previous <= ENGAGE_STEP + 1e-12
    assert policy.active
    previous = current


@pytest.mark.parametrize('probability', [.60, .99])
def test_driver_steering_immediately_releases_and_requires_fresh_qualification(probability):
  policy, data = LanePolicy(), perception(probability=probability)
  assert step(policy, data, frames=50) > 0.
  assert step(policy, data, steering_pressed=True, e2e_curvature=.0003) == .0003
  assert not policy.active and policy.correction == 0.
  assert step(policy, data, frames=round(ARM_TIME / DT) - 1) == 0.
  assert 0. < step(policy, data) <= ENGAGE_STEP


def test_inactive_lateral_control_shows_availability_without_biasing_model_action():
  policy, data = LanePolicy(), perception()
  assert step(policy, data, frames=100) > ENGAGE_STEP
  assert step(policy, data, frames=40, lateral_active=False, e2e_curvature=.0003) == .0003
  assert policy.correction == 0. and policy.bias == 0.
  state = SimpleNamespace()
  policy.fill_state(state, True, False, False)
  assert not state.active and state.leftSource == state.rightSource == 'painted'
  assert 0. < step(policy, data) <= ENGAGE_STEP


def test_repeated_frame_time_immediately_releases_active_correction():
  policy, data = LanePolicy(), perception()
  assert step(policy, data, frames=40) > 0.
  assert step(policy, data, frame_time=20.) > 0.
  assert step(policy, data, frame_time=20., e2e_curvature=.0003) == .0003
  assert not policy.active and policy.correction == 0.


@pytest.mark.parametrize('side', [3, 5])
def test_learned_width_anchors_a_current_line_for_an_extended_gap(side):
  policy = LanePolicy()
  data = perception(.3)
  step(policy, data, frames=100, lateral_active=True)
  data['lane_lines_prob'][0, side] = .2
  for _ in range(600):
    assert step(policy, data, lateral_active=True) > 0.
    assert policy.active
  assert policy.learned_width == pytest.approx(3.6)
  assert (policy.left_source if side == 3 else policy.right_source) == 'learnedWidth'
  # Follow the remaining painted line's fresh position instead of freezing the path.
  data['lane_lines'][0, :, :, 0] -= .2
  previous = policy.last_center_offset
  step(policy, data)
  assert policy.last_center_offset == pytest.approx(previous - .2)
  data['lane_lines_prob'][0, 3] = data['lane_lines_prob'][0, 5] = .1
  assert step(policy, data, e2e_curvature=.00025) == .00025
  assert not policy.active and policy.learned_width is None


@pytest.mark.parametrize('frames,std', [(40, .05), (100, .3)])
def test_one_line_requires_a_precise_completed_width_learning_window(frames, std):
  policy, data = LanePolicy(), perception(std=std)
  step(policy, data, frames=frames)
  data['lane_lines_prob'][0, 5] = .2
  assert step(policy, data) == 0.
  assert not policy.active


def test_spatial_paint_width_starts_at_equal_distance_median_then_refines_without_crediting_extra_time():
  policy, data = LanePolicy(), perception(width=3.)
  # 100 m of reliable path, tapering 20 cm. Raw lane knots are nonuniform.
  x = np.asarray(ModelConstants.X_IDXS)
  data['lane_lines'][0, 2, :, 0] += .002 * x
  assert step(policy, data) == 0.
  assert policy.spatial_width == pytest.approx(3.1)
  assert policy.width_time == pytest.approx(DT)
  assert policy.learned_width < policy.spatial_width
  assert not policy.active
  step(policy, perception(width=3.), frames=10)
  assert 3. < policy.spatial_width < 3.1
  assert policy.width_time == pytest.approx(11 * DT)
  step(policy, perception(width=3.), frames=60)
  assert policy.spatial_width is None and policy.width_time == 3.


def test_spatial_width_checks_near_and_far_paint_and_ignores_an_uncertain_tail():
  policy, data = LanePolicy(), perception()
  data['lane_lines'][0, 2, np.asarray(ModelConstants.X_IDXS) > 80., 0] += .8
  step(policy, data)
  assert policy.spatial_width is None
  data['plan_stds'][0, 23:, 1] = .6
  step(policy, data)
  assert policy.spatial_width == pytest.approx(3.6)
  data['lane_lines'][0, 2, 0, 0] -= .5
  policy.reset()
  step(policy, data)
  assert policy.spatial_width is None


@pytest.mark.parametrize('side', [3, 5])
def test_recent_spatial_width_keeps_a_live_pair_only_for_a_short_confidence_dip(side):
  policy, data = LanePolicy(), perception()
  step(policy, data, frames=20)
  assert policy.active and policy.width_time == pytest.approx(1.)
  data['lane_lines_prob'][0, side] = .55
  data['lane_lines'][0, side // 2, :, 0] += .1 if side == 3 else -.1
  data['road_edges'] = data['lane_lines'][:, [0, 3]]
  assert step(policy, data, frames=6) > 0.
  assert policy.left_source == policy.right_source == 'painted'
  assert policy.last_center_offset == pytest.approx(.30 if side == 3 else .20)
  assert policy.spatial_width == pytest.approx(3.6)
  assert policy.width_time == pytest.approx(1.) and policy.width_age == pytest.approx(.30)
  assert step(policy, data) == 0.
  assert not policy.active and policy.spatial_width is None


@pytest.mark.parametrize('bad', ['width', 'edge', 'missing', 'invalid', 'anchor', 'uncertain', 'split', 'turn', 'inactive', 'cold', 'stale'])
def test_provisional_width_cannot_replace_current_boundaries_or_bypass_arming(bad):
  policy, data = LanePolicy(), perception()
  step(policy, data, frames=5 if bad == 'cold' else 20)
  assert policy.spatial_width is not None
  data['road_edges'] = data['lane_lines'][:, [0, 3]]
  data['lane_lines_prob'][0, 5] = .55
  opts = {}
  if bad == 'width':
    data['lane_lines'][0, 2, :, 0] += .3
  elif bad == 'edge':
    data['road_edges'][0, 1, 5, 0] = 1.8
  elif bad == 'missing':
    del data['road_edges']
  elif bad == 'invalid':
    data['road_edges'][0, 1, 8, 0] = np.nan
  elif bad == 'anchor':
    data['lane_lines_prob'][0, 3] = .91
  elif bad == 'uncertain':
    data['lane_lines_stds'][0, 2, 0, 0] = .21
  elif bad == 'split':
    data['lane_lines'][0, 2, np.asarray(ModelConstants.X_IDXS) > 80., 0] += .8
  elif bad == 'turn':
    data['desire_state'][0, 1] = .3
  elif bad == 'inactive':
    opts['lateral_active'] = False
  elif bad == 'stale':
    policy.geometry_time = 1.
    opts['frame_time'] = 1.10
  assert step(policy, data, **opts) == 0.
  assert not policy.active and policy.spatial_width is None


@pytest.mark.parametrize('speed,frames', [(20., 1201), (40., 751)])
def test_one_line_width_memory_expires_by_time_or_distance(speed, frames):
  policy, data = LanePolicy(), perception()
  step(policy, data, frames=100, v_ego=speed)
  data['lane_lines_prob'][0, 5] = .2
  step(policy, data, frames=frames, v_ego=speed)
  assert not policy.active


def test_brief_confidence_gaps_use_current_geometry_but_cannot_extend_themselves():
  policy, data = LanePolicy(), perception()
  step(policy, data, frames=100)
  data['lane_lines_prob'][0, 3] = data['lane_lines_prob'][0, 5] = .599
  step(policy, data, frames=4)
  assert policy.active
  step(policy, data, frames=4)
  assert not policy.active


@pytest.mark.parametrize('change', ['jump', 'uncertain', 'stale', 'blinker', 'lane_change', 'width'])
def test_width_carry_rejects_identity_changes_stale_frames_and_contradictory_paint(change):
  policy, data = LanePolicy(), perception()
  step(policy, data, frames=100)
  step(policy, data, frame_time=10.)
  data['lane_lines_prob'][0, 5] = .2
  kwargs = {}
  if change == 'jump':
    data['lane_lines'][0, 1, :, 0] += 1.
  elif change == 'uncertain':
    data['lane_lines_stds'][0, 1, :, 0] = .5
  elif change == 'stale':
    kwargs['frame_time'] = 10.3
  elif change == 'blinker':
    kwargs['blinkers_active'] = True
  elif change == 'lane_change':
    kwargs['lane_change_active'] = True
  else:
    data['lane_lines_prob'][0, 5] = .99
    data['lane_lines'][0, 2, :, 0] += 3.
  assert step(policy, data, **kwargs) == 0.
  assert not policy.active and policy.learned_width is None


def test_one_line_never_arms_even_with_visible_road_edges():
  policy = LanePolicy()
  data = perception()
  data['lane_lines_prob'][0, 5] = .1
  data['road_edges'] = np.zeros((1, 2, ModelConstants.IDX_N, 2))
  data['road_edges'][0, :, :, 0] = np.array([-1.8, 1.8])[:, None]
  for _ in range(200):
    assert step(policy, data) == 0.
    assert not policy.active


def test_road_edge_inputs_cannot_change_painted_lane_result():
  data = perception()
  extreme = copy.deepcopy(data)
  extreme['road_edges'] = np.full((1, 2, ModelConstants.IDX_N, 2), np.nan)
  a, b = LanePolicy(), LanePolicy()
  for _ in range(40):
    assert step(a, data) == step(b, extreme)


@pytest.mark.parametrize('width', [1.8, 2.65, 5.15, 6.0])
def test_implausible_lane_width_rejects_centering(width):
  policy = LanePolicy()
  assert step(policy, perception(width=width), frames=50) == 0.
  assert not policy.active


@pytest.mark.parametrize('probability', [.99, .92])
def test_active_centering_retains_narrower_live_paint_without_rearming(probability):
  policy = LanePolicy()
  step(policy, perception(), frames=round(ARM_TIME / DT))
  assert policy.active
  for _ in range(30):
    assert step(policy, perception(width=2.65, probability=probability)) > 0.
    assert policy.active and not policy.blending


@pytest.mark.parametrize('probability', [.70, .8, .919])
def test_narrow_retention_does_not_combine_weaker_paint_with_less_width_margin(probability):
  policy = LanePolicy()
  step(policy, perception(), frames=40)
  assert step(policy, perception(width=3.5, probability=probability)) > 0.
  assert policy.active
  assert step(policy, perception(width=2.65, probability=probability), e2e_curvature=.0002) == .0002
  assert not policy.active and policy.correction == 0.


@pytest.mark.parametrize('width', [2.49, 5.15])
def test_retention_keeps_absolute_lower_floor_and_original_upper_width_bound(width):
  policy = LanePolicy()
  step(policy, perception(), frames=40)
  assert policy.active
  assert step(policy, perception(width=width), e2e_curvature=.0002) == .0002
  assert not policy.active and policy.correction == 0.
  # Retention cannot be used for fresh admission after any invalid frame.
  step(policy, perception(width=2.65), frames=40)
  assert not policy.active
  step(policy, perception(), frames=round(ARM_TIME / DT) - 1)
  assert not policy.active
  step(policy, perception())
  assert policy.active


@pytest.mark.parametrize('side', [3, 5])
def test_narrow_width_retention_still_requires_both_current_painted_lines(side):
  policy = LanePolicy()
  step(policy, perception(), frames=40)
  narrow = perception(width=2.65)
  assert step(policy, narrow) > 0.
  narrow['lane_lines_prob'][0, side] = .69
  assert step(policy, narrow, e2e_curvature=.0002) == .0002
  assert not policy.active and policy.correction == 0.


def test_narrow_width_retention_uses_new_midpoint_not_remembered_geometry():
  policy = LanePolicy()
  step(policy, perception(offset=.25), frames=40)
  assert policy.correction > 0.
  result = step(policy, perception(offset=-.25, width=2.65), frames=10)
  assert policy.active and result < 0.


def test_stable_live_narrow_paint_preserves_active_centering_and_follows_new_midpoint():
  policy = LanePolicy()
  step(policy, perception(offset=.25), frames=40)
  for _ in range(20):
    step(policy, perception(offset=.25, width=2.55))
    assert policy.active
  assert step(policy, perception(offset=-.25, width=2.55), frames=10) < 0.
  assert policy.active


def test_narrow_tolerance_accepts_its_bounds_but_requires_tighter_geometry_when_uncertain():
  policy = LanePolicy()
  step(policy, perception(), frames=40)
  assert step(policy, perception(width=2.50, probability=.92, std=.10)) > 0.
  assert policy.active
  assert step(policy, perception(width=2.59, std=.2), e2e_curvature=.0002) == .0002
  assert not policy.active


def test_narrow_estimate_tolerance_cannot_arm_or_carry_across_a_gap():
  policy = LanePolicy()
  narrow = perception(width=2.55)
  assert step(policy, narrow, frames=50) == 0.
  assert not policy.active
  step(policy, perception(), frames=40)
  assert step(policy, narrow) > 0.
  step(policy, narrow, blinkers_active=True)
  assert not policy.active
  assert step(policy, narrow, frames=50) == 0.
  assert not policy.active


@pytest.mark.parametrize('probability', [.70, .85, .919])
def test_narrow_estimate_tolerance_requires_both_strong_live_paints(probability):
  policy = LanePolicy()
  step(policy, perception(), frames=40)
  data = perception(width=2.55)
  data['lane_lines_prob'][0, 5] = probability
  assert step(policy, data, e2e_curvature=.0002) == .0002
  assert not policy.active


@pytest.mark.parametrize('bad_std', ['missing', 'shape', 'nan', 'infinity', 'negative', 'uncertain'])
def test_narrow_estimate_requires_known_low_uncertainty_without_affecting_normal_width(bad_std):
  data = perception()
  if bad_std == 'missing':
    del data['lane_lines_stds']
  elif bad_std == 'shape':
    data['lane_lines_stds'] = np.zeros((4,))
  else:
    value = {'nan': np.nan, 'infinity': np.inf, 'negative': -.01, 'uncertain': .1001}[bad_std]
    data['lane_lines_stds'][0, 2, 0, 0] = value
  policy = LanePolicy()
  step(policy, data, frames=40)
  assert policy.active
  data['lane_lines'] = perception(width=2.55)['lane_lines']
  assert step(policy, data, e2e_curvature=.0002) == .0002
  assert not policy.active


@pytest.mark.parametrize('bad_width', ['median', 'low', 'diverging', 'wide'])
def test_narrow_estimate_retention_rejects_bad_current_geometry(bad_width):
  policy = LanePolicy()
  step(policy, perception(), frames=40)
  data = perception(width=2.55)
  x = np.asarray(ModelConstants.X_IDXS)
  fit = np.flatnonzero((x >= 8.) & (x <= 55.))
  widths = np.full(len(x), 2.55)
  if bad_width == 'median':
    widths[:] = 2.49
  elif bad_width == 'low':
    widths[fit[:2]] = 2.44
  elif bad_width == 'diverging':
    widths[fit] = np.linspace(2.42, 2.75, len(fit))
  else:
    widths[:] = 5.15
  data['lane_lines'][0, 2, :, 0] = data['lane_lines'][0, 1, :, 0] + widths
  assert step(policy, data, e2e_curvature=.0002) == .0002
  assert not policy.active


def test_active_width_retention_does_not_accept_diverging_paint():
  policy = LanePolicy()
  step(policy, perception(), frames=40)
  data = perception()
  data['lane_lines'][0, 2, :, 0] += .05 * np.asarray(ModelConstants.X_IDXS)
  assert step(policy, data, e2e_curvature=.0002) == .0002
  assert not policy.active


def test_width_divergence_rejects_a_merge_shape():
  policy = LanePolicy()
  data = perception()
  data['lane_lines'][0, 2, :, 0] += .05 * np.asarray(ModelConstants.X_IDXS)
  assert step(policy, data, frames=50) == 0.
  assert not policy.active


@pytest.mark.parametrize('left,right', [(.60, .60), (.60, .99), (.99, .60), (.70, .70), (.80, .80), (.90, .99)])
def test_precise_paired_paint_can_arm_without_enabling_strong_feedback(left, right):
  policy, data = LanePolicy(), perception()
  data['lane_lines_prob'][0, [3, 5]] = left, right
  assert step(policy, data, frames=round(ARM_TIME / DT) - 1, lateral_active=True) == 0.
  assert policy.blending and not policy.active
  assert 0. < step(policy, data, lateral_active=True) <= ENGAGE_STEP
  assert policy.active and not policy.blending
  step(policy, data, frames=100, lateral_active=True)
  assert policy.active and policy.gap_time == 0.
  assert policy.bias == 0. and policy.motion_time is None
  if min(left, right) < .90:
    assert policy.learned_width is None and policy.width_time == 0.
  state = SimpleNamespace()
  policy.fill_state(state, True, True, False)
  assert state.active and state.leftSource == state.rightSource == 'painted'


@pytest.mark.parametrize('side', [3, 5])
def test_each_line_must_qualify_and_below_threshold_cannot_carry_without_width(side):
  policy, data = LanePolicy(), perception()
  data['lane_lines_prob'][0, side] = np.nextafter(.60, 0.)
  assert step(policy, data, frames=40) == 0.
  assert not policy.active and not policy.blending
  data['lane_lines_prob'][0, side] = .60
  step(policy, data, frames=20)
  assert policy.active
  data['lane_lines_prob'][0, side] = .599
  assert step(policy, data, e2e_curvature=.0002) == .0002
  assert not policy.active


@pytest.mark.parametrize('bad', ['uncertain', 'missing_std', 'nonfinite', 'diverging', 'narrow', 'stale', 'lane_change', 'blinker',
                                 'path_unavailable', 'path_outlier', 'override'])
def test_reduced_threshold_still_requires_reliable_current_pair(bad):
  policy, data = LanePolicy(), perception(probability=.60)
  step(policy, data, frames=round(ARM_TIME / DT) - 1)
  options = {}
  if bad == 'uncertain':
    data['lane_lines_stds'][0, 1, 0, 0] = .201
  elif bad == 'missing_std':
    del data['lane_lines_stds']
  elif bad == 'nonfinite':
    data['lane_lines'][0, 2, 10, 0] = np.nan
  elif bad == 'diverging':
    data['lane_lines'][0, 2, :, 0] += .01 * np.asarray(ModelConstants.X_IDXS)
  elif bad == 'narrow':
    data = perception(width=2.65, probability=.60)
  elif bad == 'stale':
    policy.geometry_time = 1.
    options['frame_time'] = 1.3
  elif bad == 'lane_change':
    options['lane_change_active'] = True
  elif bad == 'blinker':
    options['blinkers_active'] = True
  elif bad == 'path_unavailable':
    data['plan_stds'][0, :, 1] = .51
  elif bad == 'path_outlier':
    data['plan'][0, :, 1] += .04 * data['plan'][0, :, 0]
  elif bad == 'override':
    options['steering_pressed'] = True
  assert step(policy, data, e2e_curvature=.0003, **options) == .0003
  assert not policy.active and not policy.blending


def test_driver_override_does_not_prequalify_lower_confidence_paint():
  policy, data = LanePolicy(), perception(probability=.80)
  step(policy, data, frames=30, steering_pressed=True, lateral_active=True)
  assert not policy.active and not policy.blending
  step(policy, data, frames=round(ARM_TIME / DT) - 1, lateral_active=True)
  assert not policy.active and policy.blending
  step(policy, data, lateral_active=True)
  assert policy.active


def test_unavailable_path_keeps_original_trusted_width_admission():
  policy, data = LanePolicy(), perception(probability=.90)
  data['lane_lines_prob'][0, 3] = .98
  data['plan_stds'][0, :, 1] = .51
  step(policy, data, frames=30)
  assert not policy.active and not policy.blending
  step(policy, data, frames=60)
  assert policy.active and policy.learned_width == pytest.approx(3.6)


def test_uncertain_paint_still_requires_strong_confidence_for_fresh_admission():
  data = perception(probability=.8, std=.21)
  policy = LanePolicy()
  assert step(policy, data, frames=40) == 0.
  data['lane_lines_prob'][0, [3, 5]] = .99
  step(policy, data, frames=20)
  assert policy.active
  data['lane_lines_prob'][0, [3, 5]] = .8
  assert step(policy, data) != 0.
  assert policy.active


@pytest.mark.parametrize('override', ['blinkers_active', 'lane_change_active', 'lane_change_intent', 'disabled'])
def test_model_fallback_releases_centering_immediately(override):
  policy = LanePolicy()
  data = perception()
  step(policy, data, frames=40)
  assert policy.active
  if override == 'lane_change_intent':
    data['desire_state'][0, 3] = .25
  result = policy.update(data, .001, 20., blinkers_active=override == 'blinkers_active',
                         lane_policy_enabled=override != 'disabled', lane_change_active=override == 'lane_change_active')
  assert result == .001
  assert not policy.active and not policy.blending


@pytest.mark.parametrize('bad', ['nan_line', 'nan_prob', 'short_plan', 'backward_plan', 'missing_plan'])
def test_invalid_perception_returns_original_model_curvature(bad):
  policy = LanePolicy()
  data = perception()
  if bad == 'nan_line':
    data['lane_lines'][0, 1, :, 0] = np.nan
  elif bad == 'nan_prob':
    data['lane_lines_prob'][0, 3] = np.nan
  elif bad == 'short_plan':
    data = perception(horizon=15.)
  elif bad == 'backward_plan':
    data['plan'][0, :, 0] *= -1.
  else:
    data.pop('plan')
  for _ in range(40):
    assert policy.update(data, .0005, 20., lane_policy_enabled=True) == .0005
  assert not policy.active


def test_raw_model_geometry_is_never_modified():
  data = perception()
  before = copy.deepcopy(data)
  step(LanePolicy(), data, frames=50)
  for name in data:
    np.testing.assert_array_equal(data[name], before[name])


@pytest.mark.parametrize('speed,frames', [(0., 6), (50. / 3.6, 3), (100. / 3.6, 1), (130. / 3.6, 1)])
def test_speed_dependent_curve_pause(speed, frames):
  assert curve_reversal_frames(speed) == frames
  policy = LanePolicy()
  policy._guard_correction(.0001, CURVE_THRESHOLD * 2, speed)
  paused = []
  for _ in range(frames):
    value, guarded = policy._guard_correction(-.0001, CURVE_THRESHOLD * 2, speed)
    paused.append(value)
    assert guarded
  assert paused == [0.] * frames
  value, guarded = policy._guard_correction(-.0001, CURVE_THRESHOLD * 2, speed)
  assert value == -.0001 and not guarded


def test_curve_pause_is_not_extended_by_speed_or_target_changes():
  policy = LanePolicy()
  policy._guard_correction(.0001, .001, 0.)
  assert policy._guard_correction(-.0001, .001, 0.)[0] == 0.
  assert policy.curve_release_frames == 5
  for index in range(5):
    assert policy._guard_correction((1 if index % 2 else -1) * .0001, .001, 40.)[0] == 0.
    assert policy.curve_release_frames == 4 - index
  assert policy._guard_correction(-.0001, .001, 40.) == (-.0001, False)


def test_live_paint_target_preserves_existing_curved_path_shape():
  data = perception(offset=.2, curvature=.001)
  x = np.asarray(ModelConstants.X_IDXS)
  center = data['lane_lines'][0, 1:3, :, 0].mean(axis=0)
  correction, _, _ = anchor_correction(data, center, x, 20.)
  assert 0. < correction <= MAX_CORRECTION


def test_hud_state_only_reports_live_paint_and_actual_engagement():
  policy = LanePolicy()
  step(policy, perception(), frames=20)
  state = SimpleNamespace()
  policy.fill_state(state, True, True, False)
  assert state.valid and state.enabled and state.active
  assert state.leftSource == state.rightSource == 'painted'
  policy.fill_state(state, True, True, True)
  assert not state.active
  policy.fill_state(state, False, True, False)
  assert not state.active and state.leftSource == state.rightSource == 'none'


@pytest.mark.parametrize('value,expected', [(None, True), (b'1', True), (b'0', False), (True, True), (False, False)])
def test_default_and_explicit_enable(value, expected):
  assert is_enabled(value) is expected


def test_arming_interpolates_a_short_probability_dip_on_uncertain_paint_without_earning_confidence():
  policy, data = LanePolicy(), perception(std=.21)
  step(policy, data, frames=14)
  data['lane_lines_prob'][0, 3] = .90
  step(policy, data, frames=3)
  assert not policy.active and policy.blending
  data['lane_lines_prob'][0, 3] = .99
  step(policy, data)
  assert policy.active


def test_trusted_width_retains_small_live_narrowing_but_not_a_large_width_change():
  policy, data = LanePolicy(), perception(width=2.8)
  step(policy, data, frames=100)
  narrow = perception(width=2.62, std=.11)
  narrow['lane_lines_prob'][0, 5] = .90
  step(policy, narrow, frames=20)
  assert policy.active
  assert policy.last_center_offset == pytest.approx(.25)
  step(policy, perception(width=2.4))
  assert not policy.active


def test_repeated_frame_cannot_learn_width_or_arm_the_policy():
  policy, data = LanePolicy(), perception()
  for _ in range(100):
    step(policy, data, frame_time=10.)
  assert not policy.active and policy.width_time <= DT


def test_learned_width_preserves_active_margin_when_one_boundary_confidence_dips():
  policy = LanePolicy()
  step(policy, perception(width=2.8), frames=100)
  data = perception(offset=-.15, width=2.69)
  data['lane_lines_prob'][0, 5] = .82
  data['lane_lines_stds'][0, 2, :, 0] = .32
  step(policy, data, frames=20)
  assert policy.active
  assert policy.last_center_offset == pytest.approx(-.15)
  assert policy.correction < 0.
  assert policy.width_age == pytest.approx(1.)  # weaker paint cannot refresh the remembered width
  assert policy.learned_width == pytest.approx(2.8)


@pytest.mark.parametrize('untrusted', ['unlearned', 'different_width', 'uncertain_anchor', 'expired'])
def test_weaker_pair_cannot_use_active_margin_without_a_matching_trusted_width(untrusted):
  policy = LanePolicy()
  step(policy, perception(width=3.6 if untrusted == 'different_width' else 2.8),
       frames=40 if untrusted == 'unlearned' else 100)
  if untrusted == 'expired':
    policy.width_age = 60.
  data = perception(width=2.69)
  data['lane_lines_prob'][0, 5] = .82
  data['lane_lines_stds'][0, 2, :, 0] = .32
  if untrusted == 'uncertain_anchor':
    data['lane_lines_stds'][0, 1, :, 0] = .2
  assert step(policy, data) == 0.
  assert not policy.active


def test_completed_width_history_bridges_precise_narrow_geometry_variation():
  policy = LanePolicy()
  step(policy, perception(width=2.8), frames=100)
  data = perception(width=2.6, std=.09)
  x = np.asarray(ModelConstants.X_IDXS)
  fit = (x >= 8.) & (x <= 55.)
  data['lane_lines'][0, 2, fit, 0] = data['lane_lines'][0, 1, fit, 0] + np.linspace(2.5, 2.87, sum(fit))
  assert step(policy, data) > 0.
  assert policy.active
  # The extra tolerance cannot conceal a growing split or a different lane width.
  data['lane_lines'][0, 2, fit, 0] = data['lane_lines'][0, 1, fit, 0] + np.linspace(2.45, 3.1, sum(fit))
  assert step(policy, data) == 0.
  assert not policy.active and policy.learned_width is None


def test_partial_arming_bridges_brief_precise_width_dips_without_earning_confidence():
  policy = LanePolicy()
  data = perception(width=2.8)
  step(policy, data, frames=10)
  qualified = policy.arm_time
  step(policy, perception(width=2.65), frames=3)
  assert not policy.active and policy.blending
  assert policy.arm_time == pytest.approx(qualified)
  assert policy.width_time == pytest.approx(qualified)
  step(policy, data, frames=5)
  assert policy.active


@pytest.mark.parametrize('bad', ['long_gap', 'uncertain', 'different_width', 'too_narrow', 'no_seed'])
def test_width_margin_bridge_requires_recent_precise_qualification(bad):
  policy = LanePolicy()
  if bad != 'no_seed':
    step(policy, perception(width=3.6 if bad == 'different_width' else 2.8), frames=10)
  data = perception(width=2.55 if bad == 'too_narrow' else 2.65, std=.2 if bad == 'uncertain' else .05)
  step(policy, data, frames=8 if bad == 'long_gap' else 1)
  assert not policy.active and not policy.blending
  assert policy.learned_width is None


def test_precise_paint_can_finish_arming_inside_the_lower_width_margin():
  policy = LanePolicy()
  seed = perception(width=2.714, offset=-.20)
  narrow = perception(width=2.65, offset=-.18, probability=.98)
  step(policy, seed, lane_change_active=True)
  assert step(policy, narrow, frames=20) == 0.
  assert not policy.blending
  step(policy, seed)
  for width in np.linspace(2.69, 2.62, round(ARM_TIME / DT) - 2):
    assert step(policy, perception(width=width, offset=-.2, probability=.98)) == 0.
  assert policy.blending and not policy.active
  assert -ENGAGE_STEP <= step(policy, narrow) < 0.
  assert policy.active and policy.last_center_offset == pytest.approx(-.18)
  assert policy.left_source == policy.right_source == 'painted'
  assert policy.width_time == pytest.approx(DT)
  assert policy.learned_width == pytest.approx(2.714)

  # Only subsequent active measurements establish the ordinary width history.
  step(policy, narrow, frames=80)
  assert step(policy, perception(width=2.491, offset=-.18)) < 0.
  assert policy.active


@pytest.mark.parametrize('bad', ['weak_seed', 'uncertain_seed', 'short_seed', 'moving_seed', 'low_speed', 'path_outlier'])
def test_lower_margin_requires_a_precise_settled_start(bad):
  policy = LanePolicy()
  seed = perception(width=2.72, probability=.94 if bad == 'weak_seed' else .99,
                    std=.11 if bad == 'uncertain_seed' else .05, horizon=45. if bad == 'short_seed' else 100.)
  if bad == 'moving_seed':
    seed['lane_lines'][0, :, :, 0] += .006 * np.asarray(ModelConstants.X_IDXS)
  if bad == 'path_outlier':
    seed['plan'][0, :, 1] = .04 * seed['plan'][0, :, 0]
  step(policy, seed, v_ego=12. if bad == 'low_speed' else 30.)
  assert step(policy, perception(width=2.65), frames=25, v_ego=30.) == 0.
  assert not policy.active and not policy.blending


@pytest.mark.parametrize('bad', ['weak', 'uncertain', 'near_pinch', 'taper', 'offset', 'jump', 'rate', 'path', 'split',
                                 'low_speed', 'normal_weak', 'different_lane', 'driver', 'signal', 'change', 'intent', 'stale'])
def test_width_margin_credit_does_not_survive_interruption(bad):
  policy = LanePolicy()
  step(policy, perception(width=2.72))
  step(policy, perception(width=2.66), frames=round(ARM_TIME / DT) - 2)
  assert policy.arm_time == pytest.approx(ARM_TIME - DT)
  data = perception(width=2.65)
  options = {}
  if bad == 'weak':
    data['lane_lines_prob'][0, 3] = .94
  elif bad == 'uncertain':
    data['lane_lines_stds'][0, 2, 0, 0] = .101
  elif bad == 'near_pinch':
    data['lane_lines'][0, 2, 0, 0] -= .06
  elif bad == 'taper':
    data = perception(width=2.61)  # small step but >10 cm from the original width
  elif bad == 'offset':
    data = perception(width=2.65, offset=.40)
  elif bad == 'jump':
    data = perception(width=2.65, offset=.10)
  elif bad == 'rate':
    data['lane_lines'][0, :, :, 0] += .006 * np.asarray(ModelConstants.X_IDXS)
  elif bad == 'path':
    data['plan_stds'][0, :, 1] = .51
  elif bad == 'split':
    data['lane_lines'][0, 2, :, 0] += .003 * np.asarray(ModelConstants.X_IDXS)
  elif bad == 'low_speed':
    options['v_ego'] = 15.
  elif bad == 'normal_weak':
    data = perception(width=2.72, probability=.60)
  elif bad == 'different_lane':
    data = perception(width=3.60, offset=-.65)
  elif bad == 'driver':
    options['steering_pressed'] = True
  elif bad == 'signal':
    options['blinkers_active'] = True
  elif bad == 'change':
    options['lane_change_active'] = True
  elif bad == 'intent':
    data['desire_state'][0, 4] = .2
  elif bad == 'stale':
    policy.geometry_time = 10.
    options['frame_time'] = 10.3
  assert step(policy, data, e2e_curvature=.0003, v_ego=options.pop('v_ego', 30.), **options) == .0003
  assert not policy.active and not policy.blending
  step(policy, perception(width=2.65), frames=20)
  assert not policy.active and policy.learned_width is None
