"""Live boundary selection, steering limits, handoffs and loss of evidence."""
from types import SimpleNamespace

import numpy as np
import pytest

from openpilot.selfdrive.modeld.edge_centering import EDGE_FRAMES, HYBRID_FRAMES, SPATIAL_FRAMES, CenteringPolicy
from openpilot.selfdrive.modeld.lane_policy import DT, ENGAGE_STEP, RELEASE_STEP, LanePolicy
from openpilot.selfdrive.modeld.tests.test_lane_policy import perception


def scene(direction=1, edges_only=False):
  data = perception()
  data['lane_lines_prob'][0, [3, 5]] = (.01, .01) if edges_only else (.92, .25)
  data['lane_lines'][0, 1:3, :, 0] = np.array([-1.6, 2.3] if edges_only else [-1.3, 1.9])[:, None]
  edges = np.zeros((1, 2, 33, 2))
  edges[0, :, :, 0] = np.array([-1.4, 2.] if edges_only else [-5., 2.2])[:, None]
  if direction == -1:
    data['lane_lines'][0, :, :, 0] = -data['lane_lines'][0, ::-1, :, 0]
    data['lane_lines_prob'][0, [3, 5]] = data['lane_lines_prob'][0, [5, 3]]
    edges = -edges[:, ::-1]
  data['road_edges'], data['road_edges_stds'] = edges, np.full_like(edges, .15)
  return data


def drive(policy, data, frames=1, **kwargs):
  opts = {'v_ego': 12., 'e2e_curvature': 0., 'lane_policy_enabled': True, 'lateral_active': True, 'steering_pressed': False,
          'blinkers_active': False, 'lane_change_active': False, 'hybrid_enabled': True, 'edge_only_enabled': True}
  opts.update(kwargs)
  for _ in range(frames):
    opts['frame_time'] = kwargs.get('frame_time', (policy.last_time or 0.) + DT)
    result = policy.update(data, **opts)
  return result


def state(policy):
  msg = SimpleNamespace()
  policy.fill_state(msg, True, True, False)
  return msg


@pytest.mark.parametrize('direction', [-1, 1])
@pytest.mark.parametrize('edges_only', [False, True])
def test_live_correction_and_sources(direction, edges_only):
  p, data = CenteringPolicy(), scene(direction, edges_only)
  for array in data.values():
    array.flags.writeable = False
  frames = EDGE_FRAMES if edges_only else HYBRID_FRAMES
  assert drive(p, data, frames - 1) == 0.
  assert not state(p).active
  assert 0. < direction * drive(p, data) <= ENGAGE_STEP / 2
  result = drive(p, data, 70)
  s = state(p)
  assert s.active and s.edgeCorrection == result
  assert 0. < direction * result <= RELEASE_STEP * (.5 if edges_only else 1.)
  assert s.edgeOffset == pytest.approx(direction * .3)
  assert s.edgeWidth == pytest.approx(3.4 if edges_only else 3.5)
  assert s.limitedWidth == pytest.approx(3.4 if edges_only else 3.2)
  sources = ('roadEdge', 'roadEdge') if edges_only else ('painted', 'roadEdge')
  assert (s.leftSource, s.rightSource) == sources[::direction]
  assert p.normal.learned_width is None and p.normal.bias == 0.


@pytest.mark.parametrize('direction', [-1, 1])
def test_weak_paint_limits_immediately_then_vetoes_before_confidence(direction):
  p, data = CenteringPolicy(), scene(direction)
  weak = 2 if direction == 1 else 1
  data['lane_lines_prob'][0, 2 * weak + 1] = .01
  prior = direction * drive(p, data, 30)
  data['lane_lines'][0, weak, :, 0] = direction * 1.7
  assert 0. < direction * drive(p, data) < prior
  assert state(p).edgeOffset == pytest.approx(direction * .2)
  data['lane_lines'][0, weak, :, 0] = direction * 1.25
  assert drive(p, data) == 0.
  assert not state(p).active and not p.history
  assert drive(p, data, 45) == 0.


@pytest.mark.parametrize('direction', [-1, 1])
@pytest.mark.parametrize('side', [1, 2])
def test_edge_only_releases_for_first_frame_of_interior_paint_on_either_side(direction, side):
  p, data = CenteringPolicy(), scene(direction, True)
  assert drive(p, data, 50) != 0.
  data['lane_lines'][0, side, 7, 0] = .9 if side == 2 else -.9
  assert drive(p, data) == 0.
  assert not state(p).active and not p.history
  assert drive(p, scene(direction, True), EDGE_FRAMES - 1) == 0.


@pytest.mark.parametrize('direction', [-1, 1])
def test_hybrid_uses_nearer_edge_if_weak_paint_is_farther(direction):
  p, data = CenteringPolicy(), scene(direction)
  data['lane_lines'][0, 2 if direction == 1 else 1, :, 0] = direction * 2.8
  assert direction * drive(p, data, 30) > 0.
  assert state(p).limitedWidth == state(p).edgeWidth
  assert state(p).edgeOffset == pytest.approx(direction * .45)


@pytest.mark.parametrize('edges_only', [True, False])
@pytest.mark.parametrize('inhibit', ['lane_policy_enabled', 'steering_pressed', 'lateral_active', 'blinkers_active', 'lane_change_active',
                                     'child', 'crawl', 'turn', 'stale', 'duplicate', 'reversal', 'invalid_time'])
def test_drop_immediately_and_require_new_history(edges_only, inhibit):
  p, data = CenteringPolicy(), scene(edges_only=edges_only)
  assert drive(p, data, 50) > 0.
  overrides = {'child': {'edge_only_enabled' if edges_only else 'hybrid_enabled': False}, 'crawl': {'v_ego': 2.},
               'turn': {'e2e_curvature': .02}, 'stale': {'frame_time': p.last_time + .1}, 'duplicate': {'frame_time': p.last_time},
               'reversal': {'frame_time': p.last_time - DT}, 'invalid_time': {'frame_time': np.nan}}
  opts = overrides.get(inhibit, {inhibit: inhibit not in ('lane_policy_enabled', 'lateral_active')})
  assert drive(p, data, **opts) == opts.get('e2e_curvature', 0.)
  assert not state(p).active and not p.history
  assert state(p).edgeCorrection == 0.
  if inhibit == 'invalid_time':
    assert drive(p, data, frame_time=10.) == 0.
  assert drive(p, data, (EDGE_FRAMES if edges_only else HYBRID_FRAMES) - 1) == 0.


@pytest.mark.parametrize('fault', ['shoulder', 'too_wide', 'too_narrow', 'split', 'anchor_outside', 'edge_std', 'negative_std', 'missing',
                                   'bad_shape', 'stopped', 'short', 'origin', 'sigma_knot', 'plan_knot', 'outer_cross', 'nan', 'turn', 'intent'])
def test_geometric_vetoes(fault):
  p, data = CenteringPolicy(), scene()
  assert drive(p, data, 30) > 0.
  if fault == 'shoulder':
    data['road_edges'][0, 1, :, 0] = 2.8  # 4.1 m looks plausible, but a nearer line is .9 m inside
  elif fault == 'too_wide':
    data['road_edges'][0, 1, :, 0] = 3.
  elif fault == 'too_narrow':
    data['road_edges'][0, 1, :, 0] = 1.6
  elif fault == 'split':
    data['road_edges'][0, 1, 10, 0] += .4
  elif fault == 'anchor_outside':
    data['road_edges'][0, 0, :, 0] = -1.2
  elif fault == 'edge_std':
    data['road_edges_stds'][0, 1, 0, 0] = .36
  elif fault == 'negative_std':
    data['lane_lines_stds'][0, 1, 0, 0] = -.01
  elif fault == 'missing':
    del data['road_edges']
  elif fault == 'bad_shape':
    data['road_edges_stds'] = data['road_edges_stds'][:, :, :-1]
  elif fault == 'stopped':
    data['plan'][0, 5, 0] = data['plan'][0, 4, 0]
  elif fault == 'short':
    data['plan'][0, :, 0] *= .24
  elif fault == 'origin':
    data['plan'][0, 0, 0] = .01
    data['lane_lines'][0, 2, 0, 0] = .4
  elif fault in ('sigma_knot', 'plan_knot'):
    data['plan'][0, 3:6, 0] = (12.2, 12.3, 12.4)
    data['plan_stds' if fault == 'sigma_knot' else 'plan'][0, 4, 1] = .7
  elif fault == 'outer_cross':
    data['lane_lines'][0, 3, 8, 0] = 1.1
  elif fault == 'nan':
    data['road_edges'][0, 1, 0, 0] = np.nan
  else:
    data['desire_state'][0, 1 if fault == 'turn' else 4] = .11
  assert drive(p, data) == 0. and not state(p).active
  assert drive(p, data, 25) == 0. and not p.history


@pytest.mark.parametrize('width', [2.9, 4., 7.])
def test_edge_pair_needs_a_single_lane_width(width):
  p, data = CenteringPolicy(), scene(edges_only=True)
  data['road_edges'][0, :, :, 0] = np.array([.2 - width / 2, .2 + width / 2])[:, None]
  data['lane_lines'][0, 1:3, :, 0] = np.array([-4., 4.])[:, None]
  assert drive(p, data, 55) == 0.


def test_confidence_window_and_source_changes():
  p, data = CenteringPolicy(), scene()
  assert drive(p, data, 15) == 0.
  data['lane_lines_stds'][0, 1, 0, 0] = .32
  assert drive(p, data, 5) == 0.
  data['lane_lines_stds'][0, 1, 0, 0] = .12
  assert drive(p, data, 3) == 0.
  assert drive(p, data) > 0.
  data['lane_lines_stds'][0, 1, 0, 0] = .31
  assert drive(p, data) == 0.
  assert drive(p, scene(), HYBRID_FRAMES) > 0.
  assert drive(p, scene(-1), HYBRID_FRAMES - 1) == 0.
  assert drive(p, scene(-1)) < 0.
  assert drive(p, scene(-1, True), EDGE_FRAMES - 1) == 0.


def test_temporal_instability_never_arms_and_fast_timestamps_do_not_earn_early_credit():
  p, data = CenteringPolicy(), scene()
  for i in range(50):
    data['road_edges'][0, 1, :, 0] = 2.4 if i % 2 else 2.
    assert drive(p, data) == 0.
  p = CenteringPolicy()
  for i in range(30):
    assert drive(p, scene(), frame_time=i * .027) == 0.


def test_spatial_horizon_and_curvature_limits_at_speed():
  p, data = CenteringPolicy(), scene()
  assert 0. < drive(p, data, 30, v_ego=32.) <= .12 / 32.**2
  data['road_edges'][0, 1, 15, 0] += .6  # beyond 25 m
  assert drive(p, data, v_ego=32.) == 0.
  assert -.00016 < drive(p, scene(), 30, e2e_curvature=-.00016) <= -.00008


def test_normal_has_priority_and_remains_identical_including_width_memory():
  p, normal = CenteringPolicy(), LanePolicy()
  assert drive(p, scene(), 30) > 0.
  data = perception()
  data['road_edges'] = scene()['road_edges']
  data['road_edges_stds'] = scene()['road_edges_stds']
  for i in range(120):
    if i == 90:
      data['lane_lines_prob'][0, 5] = .2
    result = drive(p, data)
    expected = normal.update(data, 0., 12., lane_policy_enabled=True, lateral_active=True, frame_time=p.last_time)
    assert result == expected
    assert not p.history and not p.active_edge
    assert state(p).active == normal.active
  assert state(p).rightSource == 'learnedWidth'


@pytest.mark.parametrize('hybrid,edge', [(False, False), (False, True), (True, False), (True, True)])
def test_children_independent_but_never_bypass_master(hybrid, edge):
  for edges_only in (False, True):
    p, data = CenteringPolicy(), scene(edges_only=edges_only)
    opts = {'hybrid_enabled': hybrid, 'edge_only_enabled': edge}
    assert drive(p, data, 50, lane_policy_enabled=False, **opts) == 0.
    assert not p.history
    result = drive(p, data, 50, **opts)
    assert (result > 0.) == (edge if edges_only else hybrid)


def test_disagreeing_midpoints_do_not_steer_even_within_width_and_inset_limits():
  p, data = CenteringPolicy(), scene()
  data['lane_lines'][0, 1:3, :, 0] = np.array([-1.55, 1.45])[:, None]
  data['road_edges'][0, 1, :, 0] = 2.05
  assert drive(p, data, 50) == 0. and not p.history


def test_edge_only_hands_off_to_hybrid_then_normal_without_inheriting_authority():
  p = CenteringPolicy()
  assert drive(p, scene(edges_only=True), 50) > 0.
  data = scene()
  assert drive(p, data, HYBRID_FRAMES - 1) == 0.
  assert drive(p, data) > 0.
  assert state(p).leftSource == 'painted' and state(p).rightSource == 'roadEdge'
  data['lane_lines_prob'][0, [3, 5]] = .98
  assert drive(p, data) == 0. and state(p).edgeCorrection == 0.
  assert drive(p, data, 20) > 0.
  assert state(p).leftSource == state(p).rightSource == 'painted'
  assert not p.history


def crowded(direction=1):
  data = scene(direction)
  data['lane_lines'][0, 1 if direction == 1 else 2, :, 0] = -direction * 1.10
  data['road_edges_stds'][0, 1 if direction == 1 else 0, :, 0] = .42
  return data


@pytest.mark.parametrize('direction', [-1, 1])
def test_spatial_width_initializes_immediately_and_refines_without_cross_feeding_normal(direction):
  p, data = CenteringPolicy(), crowded(direction)
  assert drive(p, data) == 0.
  assert p.spatial_width == pytest.approx(3.0)
  assert p.normal.learned_width is None and p.normal.spatial_width is None
  assert not state(p).active
  assert drive(p, data, SPATIAL_FRAMES - 2) == 0.
  assert 0. < direction * drive(p, data) <= ENGAGE_STEP / 4
  assert not p.confirmed
  initial = direction * drive(p, data, 20)
  assert 0. < initial <= RELEASE_STEP / 2
  assert not p.confirmed
  msg = state(p)
  assert (msg.leftSource, msg.rightSource) == ('painted', 'roadEdge')[::direction]
  assert msg.limitedWidth == pytest.approx(3.0)
  assert msg.edgeWidth == pytest.approx(3.3)
  assert msg.edgeOffset == pytest.approx(.4 * direction)
  # Emerging low-probability paint restricts the current steering target immediately.
  i = 2 if direction == 1 else 1
  data['lane_lines'][0, i, :, 0] = direction * 1.76
  data['lane_lines_prob'][0, 2 * i + 1] = .01
  assert 0. < direction * drive(p, data) < initial
  assert state(p).edgeOffset == pytest.approx(.33 * direction)
  assert 2.86 < p.spatial_width < 3.0
  data['lane_lines'][0, i, :, 0] = direction * 1.05
  assert drive(p, data) == 0.
  assert not state(p).active and not p.recent and p.spatial_width is None


def test_borderline_measurement_needs_four_recent_votes_and_can_only_reduce_correction():
  p, data = CenteringPolicy(), crowded()
  data['lane_lines_stds'][0, 1, :, 0] = .32
  assert drive(p, data, 30) == 0. and p.spatial_width is None
  assert drive(p, crowded(), SPATIAL_FRAMES - 1) == 0.
  assert drive(p, data) == 0.  # cannot acquire with a weak current observation
  before = drive(p, crowded(), 10)
  assert 0. < drive(p, data) <= before / 2
  assert drive(p, data) == 0.
  assert not state(p).active and p.spatial_width is not None
  assert drive(p, crowded()) == 0.  # missing votes cannot be skipped
  assert drive(p, data, 6) == 0. and p.spatial_width is None


def test_spatial_estimate_never_promotes_itself_to_full_steering():
  p, data = CenteringPolicy(), crowded()
  data['road_edges'][0, 1, :, 0] = 1.85  # 2.95 m width, below the full-authority floor
  assert 0. < drive(p, data, 60) <= RELEASE_STEP / 2
  assert not p.confirmed
  data['road_edges_stds'][0, 1, :, 0] = .2
  assert 0. < drive(p, data, 60) <= RELEASE_STEP / 2
  assert not p.confirmed
  data['road_edges'][0, 1, :, 0] = 2.
  assert drive(p, data, HYBRID_FRAMES - 1) > 0. and not p.confirmed
  assert drive(p, data) > 0. and p.confirmed


def hybrid_width(width, direction=1):
  """A reliable line beside a weak nearer marking and a parallel, moving road edge."""
  data = crowded(direction)
  other = 1 if direction == 1 else 0
  data['road_edges'][0, other, :, 0] = direction * (width - 1.1)
  data['road_edges_stds'][0, other, :, 0] = .20
  data['lane_lines'][0, 1 + other, :, 0] = direction * 1.75
  data['lane_lines_prob'][0, 3 + 2 * other] = .10
  return data


@pytest.mark.parametrize('direction', [-1, 1])
def test_hybrid_rebuilds_only_from_good_live_widths(direction):
  p = CenteringPolicy()
  good, dip = hybrid_width(3.10, direction), hybrid_width(2.95, direction)
  # The first four samples only qualify provisional steering. Seven plus
  # eight plus five good frames qualify recovery despite two brief dips.
  partial = direction * drive(p, good, SPATIAL_FRAMES - 1 + 7)
  for missed, valid in ((2, 8), (4, 4)):
    for _ in range(missed):
      assert direction * drive(p, dip) == pytest.approx(partial)
    assert direction * drive(p, good, valid) == pytest.approx(partial)
    assert not p.recovery_frames
  assert direction * drive(p, good) == pytest.approx(partial)
  assert p.recovery_frames == 1 and not p.confirmed
  assert direction * drive(p, dip, 2) == pytest.approx(partial)
  assert not p.recovery_frames
  recovered = [direction * drive(p, good) for _ in range(5)]
  assert recovered == pytest.approx([partial, partial + ENGAGE_STEP / 4, partial + ENGAGE_STEP / 2, partial + 3 * ENGAGE_STEP / 4, partial * 2])
  assert p.confirmed and not p.continuous
  assert state(p).limitedWidth == pytest.approx(2.85)
  assert state(p).edgeOffset == pytest.approx(.325 * direction)
  assert p.normal.learned_width is None and p.normal.bias == 0.
  assert direction * drive(p, good, HYBRID_FRAMES) == pytest.approx(recovered[-1])
  assert p.continuous and not p.recovery_frames


@pytest.mark.parametrize('fault', ['persistent', 'slow', 'narrow', 'near_paint', 'anchor', 'edge', 'split', 'signal',
                                   'override', 'stale', 'side', 'intent', 'disabled', 'short', 'lane_change'])
def test_hybrid_dips_cannot_bank_unqualified_history(fault):
  p, good, dip = CenteringPolicy(), hybrid_width(3.10), hybrid_width(2.95)
  drive(p, good, 35)
  assert p.confirmed
  kwargs = {}
  if fault == 'persistent':
    drive(p, dip, 4)
  elif fault == 'slow':
    for _ in range(3):
      drive(p, dip, frame_time=p.last_time + .074)
    assert not p.hybrid_window
    dip = good
  elif fault == 'narrow':
    dip = hybrid_width(2.89)
  elif fault == 'near_paint':
    dip['lane_lines'][0, 2, 10, 0] = 1.69
  elif fault == 'anchor':
    dip['lane_lines_prob'][0, 3] = .84
  elif fault == 'edge':
    dip['road_edges_stds'][0, 1, :, 0] = .36
  elif fault == 'split':
    dip['road_edges'][0, 1, 7, 0] += .40
  elif fault == 'signal':
    kwargs['blinkers_active'] = True
  elif fault == 'override':
    kwargs['steering_pressed'] = True
  elif fault == 'stale':
    kwargs['frame_time'] = p.last_time + .1
  elif fault == 'side':
    dip = hybrid_width(2.95, -1)
  elif fault == 'intent':
    dip['desire_state'][0, 1] = .15
  elif fault == 'disabled':
    kwargs['hybrid_enabled'] = False
  elif fault == 'short':
    dip['plan'][0, :, 0] *= .27
  elif fault == 'lane_change':
    kwargs['lane_change_active'] = True
  drive(p, dip, **kwargs)
  assert not p.confirmed and not p.recovery_frames
  assert len(p.hybrid_window) <= 1
  for _ in range(HYBRID_FRAMES - 2):
    drive(p, good)
    assert not p.recovery_frames and not p.confirmed


def test_repeated_width_dips_and_compressed_time_do_not_earn_credit():
  good, dip = hybrid_width(3.10), hybrid_width(2.95)
  p = CenteringPolicy()
  for _ in range(15):
    drive(p, good, 5)
    assert not p.confirmed and not p.recovery_frames
    drive(p, dip, 4)
  p = CenteringPolicy()
  drive(p, good, 30)
  drive(p, dip)
  drive(p, good, frame_time=p.last_time + .074)
  for _ in range(3):
    drive(p, good, frame_time=p.last_time + .042)
  assert not p.confirmed and p.recovery_frames < 4


@pytest.mark.parametrize('direction', [-1, 1])
def test_recovery_tapers_at_cancellation_and_cannot_reverse_a_bend(direction):
  p = CenteringPolicy()
  good = hybrid_width(3.10, direction)
  drive(p, good, 30)
  half = direction * drive(p, hybrid_width(2.95, direction))
  drive(p, good, 5)
  assert p.confirmed and not p.continuous
  for lean in (.00011, half + 1e-9, half, half - 1e-9):
    net = direction * drive(p, good, e2e_curvature=-direction * lean)
    assert net == pytest.approx(2. * max(0., half - lean), abs=1e-12)


def test_recovered_magnitude_cannot_seed_a_bridge_or_weak_anchor():
  for bridge in (True, False):
    p, good = CenteringPolicy(), hybrid_width(3.10)
    drive(p, good, 30)
    half = drive(p, hybrid_width(2.95))
    assert drive(p, good, 5) == pytest.approx(2 * half)
    if bridge:
      good['road_edges_stds'][0, 1, :, 0] = .51
      assert 0. < drive(p, good) <= half
      assert p.bridge_active
    else:
      good['lane_lines_stds'][0, 1, :, 0] = .32
      assert 0. < drive(p, good) <= half / 2
    assert not p.recovery_frames and not p.hybrid_window


def test_recovered_hybrid_still_respects_a_turn_and_loses_weak_paint_immediately():
  p, good = CenteringPolicy(), hybrid_width(3.10)
  drive(p, good, 30)
  drive(p, hybrid_width(2.95))
  assert -.00016 < drive(p, good, 5, e2e_curvature=-.00016) <= -.00008
  assert p.confirmed and not p.continuous
  good['lane_lines'][0, 2, 9, 0] = 1.05
  assert drive(p, good) == 0.
  assert not p.hybrid_window and not state(p).active


@pytest.mark.parametrize('fault', ['taper', 'narrow', 'wide', 'split', 'crossing', 'outer_nan', 'invalid_std', 'turn', 'override', 'signal',
                                   'disable', 'gap', 'opposite', 'both_painted', 'bad_edge'])
def test_fast_path_hard_vetoes_clear_early_width(fault):
  p, data = CenteringPolicy(), crowded()
  assert drive(p, data, 10) > 0.
  opts = {}
  if fault == 'taper':
    data['lane_lines'][0, 2, 15:, 0] = 1.50
  elif fault == 'narrow':
    data['road_edges'][0, 1, :, 0] = 1.69
  elif fault == 'wide':
    data['road_edges'][0, 1, :, 0] = 3.4
  elif fault == 'split':
    data['road_edges'][0, 1, 16, 0] += .5
  elif fault == 'crossing':
    data['lane_lines'][0, 3, 15, 0] = 1.85
  elif fault == 'outer_nan':
    data['lane_lines'][0, 3, 15, 0] = np.nan
  elif fault == 'invalid_std':
    data['road_edges_stds'][0, 1, 0, 0] = np.nan
  elif fault == 'turn':
    data['desire_state'][0, 2] = .12
  elif fault == 'override':
    opts['steering_pressed'] = True
  elif fault == 'signal':
    opts['blinkers_active'] = True
  elif fault == 'disable':
    opts['hybrid_enabled'] = False
  elif fault == 'gap':
    opts['frame_time'] = p.last_time + .15
  elif fault == 'opposite':
    data = crowded(-1)
  elif fault == 'both_painted':
    data['lane_lines_prob'][0, 5] = .90
  elif fault == 'bad_edge':
    data['road_edges'][0, 0, 15, 0] = -1.
  assert drive(p, data, **opts) == 0.
  assert not state(p).active and state(p).edgeCorrection == 0.
  if fault == 'opposite':
    assert len(p.recent) == 1
  else:
    assert p.spatial_width is None and not p.recent
  assert drive(p, crowded(), SPATIAL_FRAMES - 1) == 0.


def test_spatial_fit_uses_only_the_reliable_horizon_and_cannot_seed_from_a_short_plan():
  p, data = CenteringPolicy(), crowded()
  data['road_edges'][0, 1, 16, 0] += 2.  # 48 m, beyond this plan's reliable horizon
  data['plan_stds'][0, 12:, 1] = .60
  assert drive(p, data, SPATIAL_FRAMES) > 0.
  data['plan'][0, :, 0] = np.linspace(0., 26., 33)
  data['plan_stds'][0, :, 1] = .10
  assert drive(p, data, 6) == 0. and p.spatial_width is None
  assert drive(p, data, 50) == 0.


def test_fast_path_rejects_time_compression_and_relation_to_paint_must_persist():
  p = CenteringPolicy()
  for i in range(35):
    assert drive(p, crowded(), frame_time=i * .027) == 0.
  p, data = CenteringPolicy(), crowded()
  data['lane_lines'][0, 1, :, 0] = -1.5
  assert drive(p, data, 50) == 0.


def lost_edge(direction=1):
  data = crowded(direction)
  data['road_edges_stds'][0, int(direction == 1), :, 0] = .51
  return data


@pytest.mark.parametrize('direction', [-1, 1])
def test_one_line_fallback_needs_active_hybrid_and_expires_even_on_a_perfectly_parallel_path(direction):
  p, weak = CenteringPolicy(), lost_edge(direction)
  assert drive(p, weak, 40) == 0.
  assert drive(p, crowded(direction), SPATIAL_FRAMES - 1) == 0.
  assert drive(p, weak) == 0. and not p.bridge_active
  before = direction * drive(p, crowded(direction), 10)
  measured_at = p.width_time
  for _ in range(10):
    result = direction * drive(p, weak)
    assert 0. < result <= min(before, RELEASE_STEP / 2)
    assert p.bridge_active and p.bridge.measured_at == measured_at
    assert p.spatial_width is None and p.normal.learned_width is None
    msg = state(p)
    assert msg.active and (msg.leftSource, msg.rightSource) == ('painted', 'learnedWidth')[::direction]
    assert msg.edgeWidth == msg.limitedWidth == msg.edgeOffset == msg.edgeCorrection == 0.
    before = result
  assert drive(p, weak) == 0. and not p.bridge_active and not state(p).active
  assert drive(p, weak, 20) == 0.


@pytest.mark.parametrize('speed,dt,frames', [(32., .05, 7), (12., .06, 8), (12., .03, 10)])
def test_width_expires_on_distance_time_or_frame_count(speed, dt, frames):
  p = CenteringPolicy()
  assert drive(p, crowded(), 10, v_ego=speed) > 0.
  for _ in range(frames):
    assert drive(p, lost_edge(), v_ego=speed, frame_time=p.last_time + dt) > 0.
  assert drive(p, lost_edge(), v_ego=speed, frame_time=p.last_time + dt) == 0.
  assert not p.bridge_active


def test_width_age_includes_time_before_the_edge_drop():
  p = CenteringPolicy()
  assert drive(p, crowded(), 10) > 0.
  measured = p.width_time
  marginal = crowded()
  marginal['lane_lines_prob'][0, 3] = .72
  assert drive(p, marginal) > 0. and p.width_time == measured
  for _ in range(9):
    assert drive(p, lost_edge()) > 0. and p.bridge.measured_at == measured
  assert drive(p, lost_edge()) == 0.


@pytest.mark.parametrize('direction', [-1, 1])
def test_farther_edge_yields_to_live_paint_and_measured_width_then_requalifies(direction):
  p, data = CenteringPolicy(), crowded(direction)
  previous = direction * drive(p, data, 10)
  # The edge moves behind the interior marking by more than 75 cm.
  data['road_edges'][0, int(direction == 1), :, 0] = 2.70 * direction
  assert 0. < direction * drive(p, data) <= previous and p.bridge_active
  learned = p.bridge.width
  # The weak marking moves closer. It must reduce the target immediately.
  data['lane_lines'][0, 2 if direction == 1 else 1, :, 0] = direction * 1.76
  reduced = direction * drive(p, data)
  assert 0. < reduced < previous and p.bridge.width == learned
  for _ in range(SPATIAL_FRAMES - 1):
    assert 0. < direction * drive(p, crowded(direction)) <= reduced
    assert p.bridge_active and p.bridge.width == learned
  assert direction * drive(p, crowded(direction)) > 0. and not p.bridge_active
  assert state(p).rightSource == ('roadEdge' if direction == 1 else 'painted')


def test_live_anchor_controls_fallback_and_turn_limit_remains_in_force():
  p, data = CenteringPolicy(), lost_edge()
  assert drive(p, crowded(), 10) > 0.
  before = drive(p, data)
  data['lane_lines'][0, 1, :, 0] -= .10
  assert 0. < drive(p, data) < before
  assert -.00016 < drive(p, data, e2e_curvature=-.00016) <= -.00008


@pytest.mark.parametrize('fault', ['anchor', 'std', 'other_paint', 'pinch', 'drift', 'far_split', 'crossing', 'widening', 'opposite',
                                   'edge_only', 'off', 'stale', 'turn', 'driver', 'change', 'signal', 'lateral', 'master'])
def test_one_line_fallback_releases_immediately_and_never_restarts_from_its_own_output(fault):
  p, data = CenteringPolicy(), lost_edge()
  assert drive(p, crowded(), 10) > 0.
  assert drive(p, data) > 0. and p.bridge_active
  opts = {}
  if fault == 'anchor':
    data['lane_lines_prob'][0, 3] = .799
  elif fault == 'std':
    data['lane_lines_stds'][0, 1, :, 0] = .251
  elif fault == 'other_paint':
    data['lane_lines_prob'][0, 5] = .70
  elif fault == 'pinch':
    data['lane_lines'][0, 2, :, 0] = 1.44
  elif fault == 'drift':
    data['lane_lines'][0, 2, :, 0] += .16
  elif fault == 'far_split':
    data['lane_lines'][0, 2, 16, 0] -= .30
  elif fault == 'crossing':
    data['road_edges'][0, 1, 16, 0] = 1.89
  elif fault == 'widening':
    data['road_edges'][0, 1, :, 0] = 3.2
  elif fault == 'opposite':
    data = lost_edge(-1)
  elif fault == 'edge_only':
    data = scene(edges_only=True)
  elif fault == 'off':
    opts['hybrid_enabled'] = False
  elif fault == 'stale':
    opts['frame_time'] = p.last_time + .12
  elif fault == 'turn':
    data['desire_state'][0, 2] = .11
  else:
    key = {'driver': 'steering_pressed', 'change': 'lane_change_active', 'signal': 'blinkers_active',
           'lateral': 'lateral_active', 'master': 'lane_policy_enabled'}[fault]
    opts[key] = fault not in ('lateral', 'master')
  assert drive(p, data, **opts) == 0.
  assert not p.bridge_active and not state(p).active
  assert drive(p, lost_edge()) == 0. and not p.bridge_active


def painted_pair(direction=1, width=2.8, offset=.25, prob=.90, std=.08, single=False):
  data = perception(direction * offset, width, probability=prob, std=std)
  data['road_edges'] = data['lane_lines'][:, [0, 3]].copy()
  data['road_edges_stds'] = np.full_like(data['road_edges'], .8)
  if single:
    data['lane_lines_prob'][0, 5 if direction == 1 else 3] = .10
  return data


def weighted_policy(direction=1, speed=18., offset=.25):
  p = CenteringPolicy()
  drive(p, painted_pair(direction, offset=offset), 110, v_ego=speed)
  assert p.normal.active and p.normal.learned_width is None
  assert p.weighted.ready and p.weighted.width == pytest.approx(2.8)
  return p


def test_confidence_and_uncertainty_weight_learning_time_and_filter_gain():
  policies = []
  for prob, std in ((.90, .08), (.80, .08), (.90, .15)):
    p = CenteringPolicy()
    drive(p, painted_pair(), 40)
    start = p.weighted.credit
    drive(p, painted_pair(width=2.9, prob=prob, std=std))
    policies.append((p.weighted.credit - start, p.weighted.width - 2.8))
  assert [t for t, _ in policies] == pytest.approx([.8 * DT, .4 * DT, .4 * DT])
  assert 0. < policies[1][1] < policies[0][1]
  assert policies[1][1] == pytest.approx(policies[2][1])


def test_consistent_low_confidence_can_only_pause_learning():
  p = weighted_policy()
  marginal = painted_pair(width=2.85, prob=.75)
  drive(p, marginal, 3)
  assert p.weighted.width == pytest.approx(2.8)
  assert not p.weighted.ready
  drive(p, painted_pair())
  assert p.weighted.ready
  drive(p, marginal, 7)
  assert p.weighted.width is None
  drive(p, painted_pair(), 20)
  assert not p.weighted.ready
  assert drive(p, painted_pair(single=True), 5) == 0.


@pytest.mark.parametrize('direction', [-1, 1])
def test_weighted_paint_can_keep_a_live_pair_then_follow_one_line_without_learning_from_it(direction):
  p = weighted_policy(direction)
  pair = painted_pair(direction, width=2.68)
  assert direction * drive(p, pair, 4) > 0.
  assert not p.normal.active and p.weighted.sources == ('painted', 'painted')
  data = painted_pair(direction, single=True)
  previous = direction * drive(p, data, 5)
  msg = state(p)
  assert previous > 0. and msg.active
  assert (msg.leftSource, msg.rightSource) == ('painted', 'learnedWidth')[::direction]
  assert msg.edgeWidth == msg.limitedWidth == msg.edgeOffset == msg.edgeCorrection == 0.
  data['lane_lines'][0, 2 if direction == 1 else 1, :, 0] -= .16 * direction
  reduced = direction * drive(p, data)
  assert 0. < reduced < previous
  assert p.weighted.width == pytest.approx(2.8) and p.weighted.age == pytest.approx(.50)
  assert p.normal.learned_width is None and not p.bridge_active
  # A fresh Normal pair has priority and begins a new measurement series.
  drive(p, painted_pair(direction), 20)
  assert p.normal.active and not p.weighted.ready and p.weighted.sources is None


@pytest.mark.parametrize('direction', [-1, 1])
def test_weighted_paint_cannot_choose_a_side_from_a_centered_pair(direction):
  p = weighted_policy(direction, offset=0.)
  drive(p, painted_pair(direction, offset=0., single=True))
  for i in range(1, 6):
    assert drive(p, painted_pair(direction, offset=.05 * i, single=True)) == 0.
  assert p.weighted.width is None


@pytest.mark.parametrize('speed,frames', [(12., 159), (30., 99)])
def test_weighted_width_ages_out_by_time_or_distance_on_a_parallel_path(speed, frames):
  p = weighted_policy(speed=speed)
  data = painted_pair(single=True)
  assert drive(p, data, frames, v_ego=speed) > 0.
  assert drive(p, data, 2, v_ego=speed) == 0.
  assert p.weighted.width is None and not state(p).active


def test_weighted_width_guards_turns_and_counts_partial_recovery_toward_timeout():
  p = weighted_policy()
  data = painted_pair(single=True, offset=.34)
  assert drive(p, data, 8) > .00007
  assert -.00015 < drive(p, data, e2e_curvature=-.00015) <= -.000075
  # A conflicting far prediction can silence steering while the anchor persists.
  conflict = painted_pair(single=True, offset=.34)
  conflict['plan'][0, 16, 1] = .36
  assert drive(p, conflict) == 0. and not state(p).active
  assert p.weighted.ready
  assert drive(p, data, 2) == 0. and drive(p, data) > 0.
  for _ in range(8):
    assert drive(p, conflict) == 0.
    assert drive(p, data, 2) == 0.
  assert not p.weighted.ready and drive(p, data, 5) == 0.


def test_weighted_width_cannot_learn_across_a_gradual_taper_or_from_hybrid_disabled_frames():
  p = CenteringPolicy()
  drive(p, painted_pair(), 120, hybrid_enabled=False)
  assert p.weighted.width is None and p.normal.active
  for width in np.linspace(2.8, 3.4, 100):
    drive(p, painted_pair(width=width))
    assert not p.weighted.ready
  assert drive(p, painted_pair(width=3.4, single=True), 4) == 0.


@pytest.mark.parametrize('fault', ['driver', 'signal', 'change', 'lateral', 'master', 'hybrid', 'stale', 'turn', 'weak', 'imprecise',
                                   'swap', 'jump', 'pinch', 'edge', 'outer', 'widen', 'missing', 'nan', 'split', 'short'])
def test_weighted_width_releases_on_interruption_or_conflict_and_cannot_rearm_from_one_line(fault):
  p = weighted_policy()
  data = painted_pair(single=True)
  assert drive(p, data, 5) > 0.
  opts = {}
  if fault == 'stale':
    opts['frame_time'] = p.last_time + .10
  elif fault == 'turn':
    data['desire_state'][0, 1] = .11
  elif fault == 'weak':
    data['lane_lines_prob'][0, 3] = .849
  elif fault == 'imprecise':
    data['lane_lines_stds'][0, 1, :, 0] = .201
  elif fault == 'swap':
    data['lane_lines_prob'][0, [3, 5]] = (.1, .94)
  elif fault == 'jump':
    data['lane_lines'][0, :, :, 0] += .11
  elif fault == 'pinch':
    data['lane_lines'][0, 2, 0, 0] -= .40
  elif fault == 'edge':
    data['road_edges'][0, 1, 9, 0] = 1.45
  elif fault == 'outer':
    data['lane_lines'][0, 3, 11, 0] = 1.
  elif fault == 'widen':
    data['lane_lines'][0, 2, :, 0] += .50
  elif fault == 'missing':
    del data['road_edges']
  elif fault == 'nan':
    data['lane_lines'][0, 2, 2, 0] = np.nan
  elif fault == 'split':
    data['lane_lines'][0, 2, 16, 0] += .40
  elif fault == 'short':
    data['plan'][0, :, 0] = np.linspace(0., 26., 33)
  else:
    key = {'driver': 'steering_pressed', 'change': 'lane_change_active', 'signal': 'blinkers_active',
           'lateral': 'lateral_active', 'master': 'lane_policy_enabled', 'hybrid': 'hybrid_enabled'}[fault]
    opts[key] = fault in ('driver', 'change', 'signal')
  assert drive(p, data, **opts) == 0.
  assert p.weighted.width is None and not state(p).active
  assert drive(p, painted_pair(single=True), 10) == 0.
