from functools import partial
from types import SimpleNamespace as NS
from unittest.mock import Mock

import pytest
import raylib_nb as rl

from openpilot.common.params import ParamKeyFlag, Params
from openpilot.selfdrive.ui.onroad import augmented_road_view as road, hud_renderer as hud
from openpilot.system.ui.lib.application import MouseEvent, MousePos
from openpilot.system.ui.widgets import Widget


@pytest.fixture
def readout(monkeypatch, tmp_path):
  car = NS(vEgo=30., vEgoCluster=30., vCruiseCluster=255.)
  state = NS(params=Params(str(tmp_path)), is_metric=True, sm={'carState': car}, started=True, received_since_started=lambda _: True)
  monkeypatch.setattr(hud, 'ui_state', state)
  monkeypatch.setattr(road, 'ui_state', state)
  monkeypatch.setattr(hud.gui_app, 'font', lambda _: rl.Font())
  monkeypatch.setattr(hud.gui_app, '_mouse_events', [])
  monkeypatch.setattr(hud, 'measure_text_cached', lambda _, s, size: rl.Vector2(len(s) * 110 if s.isdigit() else 120, round(size * 1.242)))
  monkeypatch.setattr(road.CameraView, '_render', Mock())
  monkeypatch.setattr(road, 'draw_hood_fade', Mock())
  monkeypatch.setattr(hud, 'draw_header_fade', Mock())
  for draw in ('begin_scissor_mode', 'end_scissor_mode'):
    monkeypatch.setattr(rl, draw, Mock())
  outline = Mock()
  text = Mock()
  monkeypatch.setattr(rl, 'draw_rectangle_rounded_lines_ex', outline)
  monkeypatch.setattr(rl, 'draw_text_ex', text)

  view = road.AugmentedRoadView.__new__(road.AugmentedRoadView)
  Widget.__init__(view)
  view.close = Mock()  # no camera/IPC resource in this test
  view._switch_stream_if_needed = view._update_calibration = view._draw_border = Mock()
  view.model_renderer = NS(render=Mock(), stop_label=None)
  view.alert_renderer = view.driver_state_renderer = NS(render=Mock())
  sidebar = Mock()
  view.set_click_callback(sidebar)

  def new_hud():
    view._hud_renderer = hud.HudRenderer()
    for button in (view._hud_renderer._speed_limit_button, view._hud_renderer._gap_lane_button, view._hud_renderer._e2e_button):
      monkeypatch.setattr(button, 'render', Mock())

  def frame(rect, *events):
    hud.gui_app._mouse_events[:] = events
    text.reset_mock()
    view.render(rect)
    outline.assert_not_called()
    return [call.args[1] for call in text.call_args_list]

  new_hud()
  return NS(state=state, car=car, view=view, sidebar=sidebar, frame=frame, new_hud=new_hud)


def tap(x, y):
  pos = MousePos(x, y)
  return MouseEvent(pos, 0, True, False, True, 100.), MouseEvent(pos, 0, False, True, False, 100.05)


@pytest.mark.parametrize('sidebar_width', [0, 300])
def test_speed_hit_area_owns_only_presses_inside_it(readout, sidebar_width):
  rect = rl.Rectangle(sidebar_width, 0, 2160 - sidebar_width, 1080)
  frame = partial(readout.frame, rect)
  assert frame() == ['108', 'km/h']
  box = readout.view._hud_renderer._current_speed_button.rect
  assert box.y == 0
  assert box.height == pytest.approx(323, abs=1)  # last row of km/h at the C3X font scale
  assert box.width == pytest.approx(330)  # width of three full digits in the test font
  assert box.x + box.width / 2 == rect.x + rect.width / 2

  readout.car.vEgo = readout.car.vEgoCluster = 2.
  assert frame() == ['7', 'km/h']
  # A tap over an unlit outer digit, in the top screen border, still belongs to speed.
  frame(*tap(box.x + 1, 0))
  assert frame() == []
  # A separate press/release at the opposite lower corner restores from hidden.
  down, up = tap(box.x + box.width - 1, box.y + box.height - 1)
  frame(down)
  assert frame(up) == []
  assert frame() == ['7', 'km/h']
  # Cancel even when both the press and the out-of-bounds release arrive in one frame.
  frame(tap(box.x + 1, 0)[0], tap(box.x - 1, 0)[1])
  assert frame() == ['7', 'km/h']
  readout.sidebar.assert_not_called()

  for x, y in ((box.x - 1, 0), (box.x + box.width + 1, 0), (box.x + box.width / 2, box.y + box.height + 1)):
    frame(*tap(x, y))
  assert readout.sidebar.call_count == 3
  assert frame() == ['7', 'km/h']
  # Frame batching must assign each press to the control under that press.
  frame(*tap(box.x + 1, 0), *tap(box.x - 1, 0))
  assert readout.sidebar.call_count == 4
  assert frame() == []


def test_speed_visibility_persists_across_drives(readout, tmp_path):
  rect = rl.Rectangle(0, 0, 2160, 1080)
  readout.frame(rect, *tap(1080, 0))
  assert readout.frame(rect) == []
  for flag in (ParamKeyFlag.CLEAR_ON_OFFROAD_TRANSITION, ParamKeyFlag.CLEAR_ON_MANAGER_START,
               ParamKeyFlag.CLEAR_ON_IGNITION_ON, ParamKeyFlag.CLEAR_ON_ONROAD_TRANSITION):
    readout.state.params.clear_all(flag)
  readout.state.params = Params(str(tmp_path))
  readout.state.is_metric = False
  readout.new_hud()
  assert readout.frame(rect) == []
  readout.frame(rect, *tap(1080, 0))
  assert readout.frame(rect) == ['67', 'mph']
  assert readout.view._hud_renderer._current_speed_button.rect.height == pytest.approx(329, abs=1)
  assert not readout.state.params.get_bool('HudSpeedHidden')
  readout.sidebar.assert_not_called()
