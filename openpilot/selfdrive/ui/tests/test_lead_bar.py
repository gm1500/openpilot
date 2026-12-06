import numpy as np
import pytest

from openpilot.selfdrive.ui.onroad.lead_geometry import lead_bar_polygon, lead_fill_alpha


PATH = np.array(((150., 500.), (450., 200.), (650., 200.), (950., 500.)))
RECT = (30., 20., 1080., 540.)


def test_bar_uses_path_width_at_displayed_row_and_preserves_real_lead_position():
  bar = lead_bar_polygon((710., 350.), RECT, PATH, 100.)
  assert np.ptp(bar[:, 0]) == pytest.approx(500.)
  assert bar[:, 0].mean() == pytest.approx(710.)
  assert bar[:, 1].mean() == pytest.approx(350.)
  assert np.ptp(bar[:, 1]) == pytest.approx(10.)


def test_close_lead_width_is_sampled_after_bottom_clamp():
  path = np.array(((100., 560.), (400., 200.), (600., 200.), (1000., 560.)))
  bar = lead_bar_polygon((550., 900.), RECT, path, 100.)
  assert bar[:, 1].mean() == pytest.approx(555.)
  assert np.ptp(bar[:, 0]) == pytest.approx(200. + 700. * 355. / 360.)


def test_second_lead_beyond_shortened_path_uses_projected_width():
  bar = lead_bar_polygon((550., 150.), RECT, PATH, 80.)
  assert np.ptp(bar[:, 0]) == pytest.approx(80.)
  assert bar[:, 1].mean() == pytest.approx(150.)


def test_side_clipping_respects_viewport_origin():
  bar = lead_bar_polygon((40., 350.), RECT, PATH, 100.)
  assert bar[:, 0].min() == RECT[0]
  assert bar[:, 0].max() == pytest.approx(290.)
  assert lead_bar_polygon((-500., 350.), RECT, PATH, 100.) is None


@pytest.mark.parametrize('point,width', [((np.nan, 300.), 100.), ((500., np.inf), 100.), ((500., 150.), 0.), ((500., 0.), 100.)])
def test_invalid_projection_does_not_draw(point, width):
  assert lead_bar_polygon(point, RECT, PATH, width) is None


def test_valid_path_cross_section_does_not_require_a_fallback_projection():
  bar = lead_bar_polygon((710., 350.), RECT, PATH, 0.)
  assert np.ptp(bar[:, 0]) == pytest.approx(500.)


def test_real_lead_keeps_distance_and_closing_speed_red_cue():
  assert lead_fill_alpha(50., 0.) == 0
  assert lead_fill_alpha(30., 0.) < lead_fill_alpha(10., 0.)
  assert lead_fill_alpha(30., -5.) > lead_fill_alpha(30., 0.)


def test_renderer_builds_flat_bar_fans_with_existing_red_cue():
  import raylib_nb as rl
  from openpilot.selfdrive.ui.onroad.model_renderer import ModelPoints, ModelRenderer

  renderer = ModelRenderer.__new__(ModelRenderer)
  renderer._path = ModelPoints(projected_points=PATH)
  lead = renderer._update_lead_vehicle(20., -2., (710., 350.), rl.Rectangle(*RECT), 100.)
  assert len(lead.outline) == len(lead.fill) == 6
  assert np.ptp(np.asarray(lead.outline)[:, 0]) == pytest.approx(500.)
  assert np.ptp(np.asarray(lead.outline)[:, 1]) == pytest.approx(10.)
  assert lead.fill_alpha == lead_fill_alpha(20., -2.)


def test_path_gets_equal_start_and_end_fades_without_fading_lane_tips(monkeypatch):
  import raylib_nb as rl
  from openpilot.selfdrive.ui.onroad import model_renderer

  renderer = model_renderer.ModelRenderer.__new__(model_renderer.ModelRenderer)
  renderer._rect = rl.Rectangle(*RECT)
  renderer._car_space_transform = np.eye(3)
  renderer._path_offset_z = 1.5
  calls = []
  monkeypatch.setattr(model_renderer, 'draw_overlay', lambda *args, **kwargs: calls.append(kwargs))
  monkeypatch.setattr(model_renderer, 'nominal_lane_width', lambda *args: 18.)
  renderer._draw_overlay(PATH, path=True)
  renderer._draw_overlay(PATH)
  assert calls[0]['start_fade'] == calls[0]['end_fade'] == pytest.approx(.12 * RECT[3])
  assert calls[1]['end_fade'] == 0.
