"""Behavioral coverage for paint-only centering on the Cheddar model path."""
import copy
from types import SimpleNamespace

import numpy as np
import pytest

from openpilot.selfdrive.modeld.constants import ModelConstants
from openpilot.selfdrive.modeld.lane_policy import (
  ARM_TIME, CURVE_THRESHOLD, DT, ENGAGE_STEP, MAX_CORRECTION, LanePolicy,
  anchor_correction, curve_reversal_frames, is_enabled,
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
  data['lane_lines_prob'][0, 3] = data['lane_lines_prob'][0, 5] = .58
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
  if bad_std != 'uncertain':
    # Missing or malformed std now blocks even normal-width 0.60 admission.
    assert not policy.active
    return
  assert policy.active  # .1001 m is still qualified for normal-width paint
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


def test_poc_moderate_paint_probability_qualifies_but_unqualified_falls_back():
  data = perception(probability=.8, std=.08)
  policy = LanePolicy()
  assert step(policy, data, frames=40) != 0.
  assert policy.active
  data['lane_lines_prob'][0, [3, 5]] = .55
  assert step(policy, data) == 0.
  assert not policy.active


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


def test_poc_bad_std_resets_incomplete_admission_without_borrowing_old_frames():
  policy, data = LanePolicy(), perception()
  step(policy, data, frames=14)
  assert not policy.active and policy.blending
  data['lane_lines_prob'][0, 3] = .90
  data['lane_lines_stds'][0, 1, 0, 0] = .32
  step(policy, data, frames=3)
  assert not policy.active and not policy.blending
  data['lane_lines_prob'][0, 3] = .99
  data['lane_lines_stds'][0, 1, 0, 0] = .05
  step(policy, data, frames=round(ARM_TIME / DT) - 1)
  assert not policy.active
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


def test_poc_bad_std_cannot_use_narrow_retention_even_with_learned_width():
  policy = LanePolicy()
  step(policy, perception(width=2.8), frames=100)
  data = perception(offset=-.15, width=2.69)
  data['lane_lines_prob'][0, 5] = .82
  data['lane_lines_stds'][0, 2, :, 0] = .32
  assert step(policy, data, e2e_curvature=.0002) == .0002
  assert not policy.active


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


# POC: E2E uncertainty weighted correction and short-path lead stopping.
from openpilot.selfdrive.modeld.lane_policy import (
  ARM_LINE_PROB, BASELINE_LINE_PROB, LOW_SPEED_MAX_CORRECTION,
  SHORT_MIN_HORIZON, correction_limit, lane_assist_visual_weight, lane_correction_multiplier, lane_quality, path_uncertainty,
)


def test_poc_low_confidence_paint_qualifies_only_with_good_std():
  assert ARM_LINE_PROB == .60
  data = perception(offset=.25, probability=.68, std=.08)
  policy = LanePolicy()
  assert step(policy, data, frames=round(ARM_TIME / DT) + 2) > 0
  assert policy.active

  noisy = perception(offset=.25, probability=.68, std=.34)
  policy = LanePolicy()
  assert step(policy, noisy, frames=round(ARM_TIME / DT) + 3) == 0
  assert not policy.active


def test_poc_uncertainty_rises_with_normalized_path_std():
  data = perception(offset=.3)
  data['plan_stds'][0, :, 1] = .02
  std, low = path_uncertainty(data, 40.)
  assert std == pytest.approx(.02) and low == 0
  data['plan_stds'][0, :, 1] = .3
  std, high = path_uncertainty(data, 40.)
  assert std == pytest.approx(.3) and high == 1
  assert 0 <= lane_quality(data) <= 1


def test_poc_uncertainty_increases_applied_correction_not_caps():
  confident = perception(offset=.22)
  uncertain = copy.deepcopy(confident)
  confident['plan_stds'][0, :, 1] = .03
  uncertain['plan_stds'][0, :, 1] = .25
  a, b = LanePolicy(), LanePolicy()
  for _ in range(35):
    a_out, b_out = step(a, confident), step(b, uncertain)
  assert 0 < a_out < b_out <= MAX_CORRECTION
  assert 0 < a.assist_fraction < b.assist_fraction <= 1


def test_poc_short_stopping_path_keeps_low_speed_lane_correction():
  data = perception(offset=.25, horizon=11.)
  normal, error, horizon = anchor_correction(data, data['lane_lines'][0, 1:3, :, 0].mean(axis=0),
                                              np.asarray(ModelConstants.X_IDXS), 5.0)
  assert horizon >= SHORT_MIN_HORIZON
  assert normal > 0 and error > 0
  assert normal <= correction_limit(5.0) <= LOW_SPEED_MAX_CORRECTION


def test_poc_too_short_path_does_not_extrapolate_to_recenter():
  data = perception(offset=.25, horizon=4.)
  policy = LanePolicy()
  assert step(policy, data, frames=40, v_ego=5.) == 0
  assert not policy.active


def test_poc_qualification_color_follows_applied_assist():
  policy, data = LanePolicy(), perception(offset=.3)
  step(policy, data, frames=40, lateral_active=True)
  state = SimpleNamespace()
  policy.fill_state(state, True, True, False)
  assert state.active
  assert 0 < state.assistFraction <= 1
  assert state.pathUncertainty >= 0
  policy.fill_state(state, True, False, False)
  assert not state.active and state.assistFraction == 0


@pytest.mark.parametrize('prob,std', [
  (.92, .05), (.95, .12), (.99, .20), (.99, .29),
])
def test_poc_original_qualified_lanes_never_lose_baseline_correction(prob, std):
  data = perception(offset=.22, probability=prob, std=std)
  assert lane_correction_multiplier(data, 0.) == pytest.approx(1.0)
  # A positive normalized E2E uncertainty must not diminish the correction.
  assert lane_correction_multiplier(data, 1.) >= 1.0


@pytest.mark.parametrize('prob', [.60, .68, .80, .90, .919])
def test_poc_newly_admitted_paint_does_not_exceed_original_authority(prob):
  data = perception(offset=.25, probability=prob, std=.05)
  baseline = lane_correction_multiplier(data, 0.)
  uncertain = lane_correction_multiplier(data, 1.)
  assert 0.25 <= baseline < 1.0
  assert uncertain == pytest.approx(baseline)  # no aggressive boost for marginal paint


def test_poc_boost_ramps_continuously_above_original_threshold():
  data = perception(offset=.25, probability=BASELINE_LINE_PROB, std=.06)
  assert lane_correction_multiplier(data, 1.) == pytest.approx(1.0)
  data['lane_lines_prob'][0, [3, 5]] = .95
  halfway = lane_correction_multiplier(data, 1.)
  data['lane_lines_prob'][0, [3, 5]] = .98
  full = lane_correction_multiplier(data, 1.)
  assert 1.0 < halfway < full <= 1.75
  assert lane_correction_multiplier(data, 0.) == pytest.approx(1.0)


def test_poc_uncertain_lane_variance_blocks_extra_boost():
  good = perception(offset=.25, probability=.99, std=.05)
  weak = perception(offset=.25, probability=.99, std=.30)
  assert lane_correction_multiplier(good, 1.) > 1.
  assert lane_correction_multiplier(weak, 1.) == pytest.approx(1.0)
  assert lane_correction_multiplier(weak, 0.) == pytest.approx(1.0)


def test_poc_no_uncertainty_replicates_original_poc_target_for_strong_paint():
  # E2E uncertainty is low; high probability paint keeps full original anchor
  # correction, without modifying the existing steady-state bias integrator.
  data = perception(offset=.20, probability=.99, std=.05)
  data['plan_stds'][0, :, 1] = .02
  policy = LanePolicy()
  result = step(policy, data, frames=40, lateral_active=False)
  assert policy.active
  assert result > 0.
  assert lane_correction_multiplier(data, 0.) == pytest.approx(1.0)
  raw, _, _ = anchor_correction(data, data['lane_lines'][0, 1:3, :, 0].mean(axis=0),
                                np.asarray(ModelConstants.X_IDXS), 20.)
  assert 0. < result <= raw + 1e-6


def test_poc_visual_weight_is_high_when_model_already_centered():
  data = perception(offset=0.0, probability=.99, std=.05)
  data['plan_stds'][0, :, 1] = .02
  policy = LanePolicy()
  step(policy, data, frames=60, lateral_active=True)
  state = SimpleNamespace()
  policy.fill_state(state, True, True, False)
  assert state.active
  assert abs(policy.correction) < 1e-9
  assert state.assistFraction == pytest.approx(0.0, abs=1e-9)
  assert state.assistWeight > .85


@pytest.mark.parametrize('prob,std,low,high', [
  (.99, .05, .87, .89),
  (.68, .05, .38, .39),
  (.99, .28, .39, .42),
])
def test_poc_visual_authority_uses_probability_and_precision(prob, std, low, high):
  data = perception(probability=prob, std=std)
  m = lane_correction_multiplier(data, 0.)
  w = lane_assist_visual_weight(data, m)
  assert low <= w <= high


def test_poc_extra_uncertainty_strengthens_display_without_steering_changes():
  data = perception(offset=.3, probability=.99, std=.05)
  normal = lane_assist_visual_weight(data, lane_correction_multiplier(data, 0.))
  strong = lane_assist_visual_weight(data, lane_correction_multiplier(data, 1.))
  assert normal == pytest.approx(.88)
  assert strong == pytest.approx(1.)
  assert strong > normal


def test_poc_visual_display_resets_when_lateral_inactive():
  data = perception(offset=.25, probability=.99, std=.05)
  policy = LanePolicy()
  step(policy, data, frames=60, lateral_active=True)
  state = SimpleNamespace()
  policy.fill_state(state, True, True, False)
  assert state.assistWeight > .85
  policy.fill_state(state, True, False, False)
  assert not state.active and state.assistWeight == 0.0
