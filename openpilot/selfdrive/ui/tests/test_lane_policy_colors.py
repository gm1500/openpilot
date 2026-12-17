from types import SimpleNamespace as NS

import pytest

from openpilot.cereal import messaging
from openpilot.selfdrive.ui.onroad.overlay_style import PAINT_BLUE, PAINT_GREEN, lane_policy_colors
from openpilot.selfdrive.ui.tests.helpers import FakeSM


@pytest.fixture
def ui():
  model = messaging.new_message('modelV2').modelV2
  model.lanePolicy.valid = model.lanePolicy.enabled = model.lanePolicy.active = True
  model.lanePolicy.leftSource = model.lanePolicy.rightSource = 'painted'
  sm = FakeSM(modelV2=model, carControl=NS(latActive=True), carState=NS(steeringPressed=False))
  return NS(sm=sm, started=True, started_frame=5, lane_policy_enabled=True)


def test_only_current_painted_boundaries_show_active_feedback(ui):
  assert lane_policy_colors(ui, 100.) == (None, PAINT_GREEN, PAINT_GREEN, None)
  ui.sm['modelV2'].lanePolicy.rightSource = 'learnedWidth'
  assert lane_policy_colors(ui, 100.) == (None, PAINT_GREEN, None, None)
  ui.sm['modelV2'].lanePolicy.active = False
  assert lane_policy_colors(ui, 100.) == (None, PAINT_BLUE, None, None)
  ui.sm['modelV2'].lanePolicy.leftSource = 'none'
  assert lane_policy_colors(ui, 100.) == (None,) * 4


def test_steering_override_or_stale_controls_cannot_show_active_feedback(ui):
  ui.sm['carState'].steeringPressed = True
  assert lane_policy_colors(ui, 100.) == (None, PAINT_BLUE, PAINT_BLUE, None)
  ui.sm['carState'].steeringPressed = False
  ui.sm['carControl'].latActive = False
  assert lane_policy_colors(ui, 100.) == (None, PAINT_BLUE, PAINT_BLUE, None)
  ui.sm['carControl'].latActive = True
  ui.sm.logMonoTime['carControl'] -= int(1e9)
  assert lane_policy_colors(ui, 100.) == (None, PAINT_BLUE, PAINT_BLUE, None)


def test_disable_missing_or_stale_model_resets_feedback(ui):
  assert lane_policy_colors(ui, 100.4) == (None,) * 4
  ui.lane_policy_enabled = False
  assert lane_policy_colors(ui, 100.) == (None,) * 4
  ui.lane_policy_enabled = True
  ui.sm['modelV2'].lanePolicy.valid = False
  assert lane_policy_colors(ui, 100.) == (None,) * 4
  ui.sm['modelV2'].lanePolicy.valid = True
  ui.sm.recv_frame['modelV2'] = 4
  assert lane_policy_colors(ui, 100.) == (None,) * 4


def test_mici_high_torque_warning_takes_priority():
  from openpilot.selfdrive.ui.mici.onroad.model_renderer import ModelRenderer

  renderer = ModelRenderer()
  renderer._visible = 1.
  renderer._torque_filter.x = .9
  color = renderer._get_ll_color(.9, True, True, PAINT_GREEN)
  assert color.r > 250 and 110 <= color.g <= 120 and color.b < 5
  color = renderer._get_ll_color(.9, True, False, PAINT_GREEN)
  assert (color.r, color.g, color.b) == PAINT_GREEN
