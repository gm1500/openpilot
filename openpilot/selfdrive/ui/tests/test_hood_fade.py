from types import SimpleNamespace
from unittest.mock import Mock

from openpilot.selfdrive.ui.onroad import augmented_road_view as road


def test_hood_fade_covers_lower_quarter_between_road_markers_and_text(monkeypatch):
  calls = []
  view = road.AugmentedRoadView.__new__(road.AugmentedRoadView)
  view.close = Mock()  # no camera/IPC client in this draw-order test
  view._switch_stream_if_needed = Mock()
  view._update_calibration = Mock()
  view._draw_border = lambda _: calls.append('border')
  view.model_renderer = SimpleNamespace(render=lambda _: calls.append('bars'),
                                        stop_label=SimpleNamespace(draw=lambda *_: calls.append('label')))
  view._hud_renderer = SimpleNamespace(render=lambda _: calls.append('hud'))
  view.alert_renderer = SimpleNamespace(render=lambda _: calls.append('alerts'))
  view.driver_state_renderer = SimpleNamespace(render=lambda _: calls.append('driver'))
  monkeypatch.setattr(road, 'ui_state', SimpleNamespace(started=True, sm=None))
  monkeypatch.setattr(road.gui_app, 'font', lambda _: None)
  monkeypatch.setattr(road.CameraView, '_render', lambda *_: calls.append('camera'))
  monkeypatch.setattr(road.rl, 'begin_scissor_mode', lambda *_: calls.append('clip'))
  monkeypatch.setattr(road.rl, 'end_scissor_mode', lambda: calls.append('unclip'))
  gradient = Mock(side_effect=lambda *_: calls.append('hood'))
  monkeypatch.setattr(road.rl, 'draw_rectangle_gradient_v', gradient)

  # A shifted viewport exercises the placement with the sidebar open.
  view._render(road.rl.Rectangle(240, 10, 1500, 1080))
  assert calls == ['clip', 'camera', 'bars', 'hood', 'label', 'hud', 'alerts', 'driver', 'unclip', 'border']
  rect = view._content_rect
  x, y, w, h, start, end = gradient.call_args.args
  assert (x, w, h) == (rect.x, rect.width, rect.height / 4)
  assert y == rect.y + rect.height * .75
  assert start.a == 0
  assert (end.r, end.g, end.b, end.a) == (0, 0, 0, 232)
