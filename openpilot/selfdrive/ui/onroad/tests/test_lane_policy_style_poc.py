from types import SimpleNamespace

from openpilot.selfdrive.ui.onroad.lane_policy_style import (
  PAINT_YELLOW, PAINT_GREEN, assist_paint_color, boundary_colors,
)


def test_poc_yellow_to_green_tracks_applied_curvature_fraction():
  state = SimpleNamespace(valid=True, enabled=True, active=True, leftSource='painted', rightSource='painted', assistFraction=0.0)
  assert boundary_colors(state, 0, True)[0] == PAINT_YELLOW
  state.assistFraction = 0.5
  midpoint = boundary_colors(state, 1, True)[0]
  assert all(min(y, g) <= m <= max(y, g) for y, m, g in zip(PAINT_YELLOW, midpoint, PAINT_GREEN, strict=True))
  state.assistFraction = 1.0
  assert boundary_colors(state, 0, True)[0] == PAINT_GREEN
  assert boundary_colors(state, 0, False)[0] == PAINT_YELLOW
  state.leftSource = 'learnedWidth'
  assert boundary_colors(state, 0, True)[0] is None
  state.enabled = False
  assert boundary_colors(state, 1, True)[0] is None
  assert assist_paint_color(10.0) == PAINT_GREEN
