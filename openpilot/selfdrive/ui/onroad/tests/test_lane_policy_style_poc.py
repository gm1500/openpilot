from types import SimpleNamespace

from openpilot.selfdrive.ui.onroad.lane_policy_style import (
  PAINT_YELLOW, PAINT_GREEN, assist_paint_color, boundary_colors,
)


def test_poc_color_follows_policy_authority_not_curvature_magnitude():
  state = SimpleNamespace(valid=True, enabled=True, active=True,
                          leftSource='painted', rightSource='painted',
                          assistFraction=0.0, assistWeight=0.0)
  assert boundary_colors(state, 0, True)[0] == PAINT_YELLOW
  state.assistWeight = 0.5
  middle = boundary_colors(state, 1, True)[0]
  assert all(min(y, g) <= m <= max(y, g)
             for y, m, g in zip(PAINT_YELLOW, middle, PAINT_GREEN, strict=True))
  state.assistWeight, state.assistFraction = 1.0, 0.0
  assert boundary_colors(state, 0, True)[0] == PAINT_GREEN
  state.assistWeight, state.assistFraction = 0.0, 1.0
  assert boundary_colors(state, 1, True)[0] == PAINT_YELLOW
  assert boundary_colors(state, 0, False)[0] == PAINT_YELLOW
  state.leftSource = 'learnedWidth'
  assert boundary_colors(state, 0, True)[0] is None
  state.enabled = False
  assert boundary_colors(state, 1, True)[0] is None
  assert assist_paint_color(10.0) == PAINT_GREEN
