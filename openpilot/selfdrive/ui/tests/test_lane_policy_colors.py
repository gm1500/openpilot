from types import SimpleNamespace as NS

import numpy as np
import pytest

from openpilot.cereal import messaging
from openpilot.selfdrive.ui.onroad.overlay_style import PAINT_BLUE, PAINT_GREEN, STOCK_ORANGE, lane_policy_colors
from openpilot.selfdrive.ui.tests.helpers import FakeSM


@pytest.fixture
def ui():
  model = messaging.new_message('modelV2').modelV2
  model.lanePolicy.valid = model.lanePolicy.enabled = model.lanePolicy.active = True
  model.lanePolicy.leftSource = model.lanePolicy.rightSource = 'painted'
  sm = FakeSM(modelV2=model, carControl=NS(latActive=True), carState=NS(steeringPressed=False))
  return NS(sm=sm, started=True, started_frame=5, lane_policy_enabled=True)


def test_only_current_painted_boundaries_show_active_feedback(ui):
  assert lane_policy_colors(ui, 100.) == ((None, PAINT_GREEN, PAINT_GREEN, None), (None, None))
  ui.sm['modelV2'].lanePolicy.rightSource = 'learnedWidth'
  assert lane_policy_colors(ui, 100.) == ((None, PAINT_GREEN, None, None), (None, None))
  ui.sm['modelV2'].lanePolicy.active = False
  assert lane_policy_colors(ui, 100.) == ((None, PAINT_BLUE, None, None), (None, None))
  ui.sm['modelV2'].lanePolicy.leftSource = 'none'
  assert lane_policy_colors(ui, 100.) == ((None,) * 4, (None, None))


def test_steering_override_or_stale_controls_cannot_show_active_feedback(ui):
  ui.sm['carState'].steeringPressed = True
  assert lane_policy_colors(ui, 100.) == ((None, PAINT_BLUE, PAINT_BLUE, None), (None, None))
  ui.sm['carState'].steeringPressed = False
  ui.sm['carControl'].latActive = False
  assert lane_policy_colors(ui, 100.) == ((None, PAINT_BLUE, PAINT_BLUE, None), (None, None))
  ui.sm['carControl'].latActive = True
  ui.sm.logMonoTime['carControl'] -= int(1e9)
  assert lane_policy_colors(ui, 100.) == ((None, PAINT_BLUE, PAINT_BLUE, None), (None, None))


def test_disable_missing_or_stale_model_resets_feedback(ui):
  assert lane_policy_colors(ui, 100.4) == ((None,) * 4, (None, None))
  ui.lane_policy_enabled = False
  assert lane_policy_colors(ui, 100.) == ((None,) * 4, (None, None))
  ui.lane_policy_enabled = True
  ui.sm['modelV2'].lanePolicy.valid = False
  assert lane_policy_colors(ui, 100.) == ((None,) * 4, (None, None))
  ui.sm['modelV2'].lanePolicy.valid = True
  ui.sm.recv_frame['modelV2'] = 4
  assert lane_policy_colors(ui, 100.) == ((None,) * 4, (None, None))


def test_only_active_road_edges_are_orange(ui):
  state = ui.sm['modelV2'].lanePolicy
  state.leftSource = 'roadEdge'
  assert lane_policy_colors(ui, 100.) == ((None, None, PAINT_GREEN, None), (STOCK_ORANGE, None))
  state.rightSource = 'roadEdge'
  assert lane_policy_colors(ui, 100.) == ((None,) * 4, (STOCK_ORANGE, STOCK_ORANGE))
  state.active = False
  assert lane_policy_colors(ui, 100.) == ((None,) * 4, (None, None))
  state.active = True
  ui.sm['carState'].steeringPressed = True
  assert lane_policy_colors(ui, 100.) == ((None,) * 4, (None, None))
  ui.sm['carState'].steeringPressed = False
  ui.sm['carControl'].latActive = False
  assert lane_policy_colors(ui, 100.) == ((None,) * 4, (None, None))


@pytest.mark.parametrize('service', ['modelV2', 'carState', 'carControl'])
def test_stale_input_clears_edge_feedback(ui, service):
  ui.sm['modelV2'].lanePolicy.rightSource = 'roadEdge'
  ui.sm.recv_time[service] -= 1.
  assert lane_policy_colors(ui, 100.)[1] == (None, None)


@pytest.mark.parametrize('mici', [False, True])
def test_hybrid_colors_apply_to_correct_polygons(ui, monkeypatch, mici):
  if mici:
    from openpilot.selfdrive.ui.mici.onroad import model_renderer
  else:
    from openpilot.selfdrive.ui.onroad import model_renderer

  state = ui.sm['modelV2'].lanePolicy
  state.rightSource = 'roadEdge'
  monkeypatch.setattr(model_renderer, 'ui_state', ui)
  monkeypatch.setattr(model_renderer, 'time', NS(monotonic=lambda: 100.))
  renderer = model_renderer.ModelRenderer()
  renderer._visible = 1.
  renderer._lane_line_probs[:] = .8
  renderer._road_edge_stds[:] = .5
  for boundary in (*renderer._lane_lines, *renderer._road_edges):
    boundary.projected_points = np.ones((4, 2))
  drawn = []
  monkeypatch.setattr(renderer, '_draw_overlay', lambda points, color: drawn.append((color.r, color.g, color.b, color.a)))
  renderer._draw_lane_lines()
  assert drawn[1][:3] == PAINT_GREEN
  assert drawn[2][:3] == (255, 255, 255)
  assert drawn[4][:3] == ((255, 255, 255) if mici else (255, 0, 0))
  assert drawn[5] == (255, 115, 0, 127)

  # A brief Hybrid dropout keeps the anchor green. Only a live edge earns orange.
  drawn.clear()
  state.rightSource = 'learnedWidth'
  renderer._draw_lane_lines()
  assert drawn[1][:3] == PAINT_GREEN
  assert drawn[2][:3] == (255, 255, 255)
  assert all(color[:3] != STOCK_ORANGE for color in drawn)
  drawn.clear()
  state.rightSource = 'roadEdge'
  renderer._draw_lane_lines()
  assert drawn[1][:3] == PAINT_GREEN
  assert drawn[5] == (255, 115, 0, 127)

  # A returning painted line should replace the orange edge on the very next frame.
  drawn.clear()
  state.rightSource = 'painted'
  renderer._draw_lane_lines()
  assert drawn[1][:3] == drawn[2][:3] == (128, 216, 166)
  assert all(color[:3] != STOCK_ORANGE for color in drawn)

  drawn.clear()
  state.leftSource = 'roadEdge'
  renderer._draw_lane_lines()
  assert drawn[1][:3] == (255, 255, 255)
  assert drawn[2][:3] == PAINT_GREEN
  assert drawn[4] == (255, 115, 0, 127)
  assert drawn[5][:3] != STOCK_ORANGE

  # A learned width has no qualified line or edge to highlight on that side.
  drawn.clear()
  state.leftSource = 'learnedWidth'
  renderer._lane_line_probs[1] = .1
  renderer._draw_lane_lines()
  assert drawn[1][:3] == (255, 255, 255)
  assert drawn[2][:3] == PAINT_GREEN
  assert drawn[4][:3] == ((255, 255, 255) if mici else (255, 0, 0))

  drawn.clear()
  state.leftSource = state.rightSource = 'roadEdge'
  renderer._draw_lane_lines()
  assert drawn[4:] == [(255, 115, 0, 127)] * 2
  assert all(color[:3] == (255, 255, 255) for color in drawn[:4])

  drawn.clear()
  state.active = False
  renderer._draw_lane_lines()
  assert all(color[:3] != STOCK_ORANGE for color in drawn)


def test_mici_high_torque_warning_takes_priority():
  from openpilot.selfdrive.ui.mici.onroad.model_renderer import ModelRenderer

  renderer = ModelRenderer()
  renderer._visible = 1.
  renderer._torque_filter.x = .9
  color = renderer._get_ll_color(.9, True, True, PAINT_GREEN)
  assert color.r > 250 and 110 <= color.g <= 120 and color.b < 5
  color = renderer._get_ll_color(.9, True, False, PAINT_GREEN)
  assert (color.r, color.g, color.b) == PAINT_GREEN
