"""Live boundary selection, steering limits, handoffs and loss of evidence."""
from types import SimpleNamespace

import numpy as np
import pytest

from openpilot.selfdrive.modeld.edge_centering import EDGE_FRAMES, HYBRID_FRAMES, CenteringPolicy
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
