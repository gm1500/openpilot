from types import SimpleNamespace as NS

import numpy as np
import pytest

from openpilot.selfdrive.ui.onroad.lead_bar_geometry import path_bounds_at_y
from openpilot.selfdrive.ui.onroad.lead_geometry import lead_fill_alpha, place_lead_bar, project_lead_bar


PATH = np.array(((150., 500.), (450., 200.), (650., 200.), (950., 500.)))
RECT = (30., 20., 1080., 540.)
CLIP_MARGIN = 500
ROAD = np.array(((0., 0., 0.), (100., 0., 0.)))
CAMERA = np.array(((550., 900., 0.), (250., 0., 900.), (1., 0., 0.)))


def edge_widths(bar):
  return abs(bar[3, 0] - bar[0, 0]), abs(bar[2, 0] - bar[1, 0])


def test_comma_four_ground_projection_interpolates_grade_and_follows_a_curved_road():
  path = np.array(((0., -2., -.5), (20., 4., 1.), (60., 11., 3.)))
  # 20 m is the far edge. The native quarter-range lookback puts the near edge at 15 m.
  far = np.array(((20., -2.9, 2.5), (20., -1.1, 2.5)))
  near = np.array(((15., -4.4, 2.125), (15., -2.6, 2.125)))
  def project(corners):
    camera = corners @ CAMERA.T
    return camera[:, :2] / camera[:, 2:]
  far, near = project(far), project(near)
  length = np.linalg.norm(near.mean(axis=0) - far.mean(axis=0))
  expected_near = far + (near - far) * 10. / length
  bar = project_lead_bar(path, 20., 2., 1.5, CAMERA)
  np.testing.assert_allclose(bar[[0, 3]], far)
  np.testing.assert_allclose(bar[[1, 2]], expected_near)


def test_bar_uses_lowered_row_path_width_preserving_lead_position_and_taper():
  ground = project_lead_bar(ROAD, 15., -2., 1.5, CAMERA)
  bar = place_lead_bar(ground, RECT, PATH, CLIP_MARGIN)
  far_width, near_width = edge_widths(bar)
  assert near_width > far_width
  assert near_width / far_width == pytest.approx(edge_widths(ground)[1] / edge_widths(ground)[0])
  left, right = path_bounds_at_y(PATH, bar[:, 1].mean())
  assert (far_width + near_width) / 2 == pytest.approx(right - left)
  for edge in ([0, 3], [1, 2]):
    assert bar[edge, 0].mean() == pytest.approx(ground[edge, 0].mean())
  np.testing.assert_allclose(bar[:, 1], ground[:, 1] + 11.)
  assert bar[:, 1].min() > 250. + 900. * 1.5 / 15.


def test_close_lead_width_is_sampled_after_bottom_clamp():
  path = np.array(((100., 560.), (400., 200.), (600., 200.), (1000., 560.)))
  bar = place_lead_bar(project_lead_bar(ROAD, 3., 0., 1.5, CAMERA), RECT, path, CLIP_MARGIN)
  assert bar[:, 1].max() == pytest.approx(560.)
  left, right = path_bounds_at_y(path, bar[:, 1].mean())
  assert np.mean(edge_widths(bar)) == pytest.approx(right - left)
  assert edge_widths(bar)[0] < edge_widths(bar)[1]
  assert place_lead_bar(project_lead_bar(ROAD, .5, 0., 1.5, CAMERA), RECT, path, CLIP_MARGIN) is None


def test_second_lead_beyond_shortened_path_uses_ground_perspective_width():
  path = np.array(((300., 500.), (450., 400.), (650., 400.), (800., 500.)))
  ground = project_lead_bar(ROAD, 40., 0., 1.5, CAMERA)
  bar = place_lead_bar(ground, RECT, path, CLIP_MARGIN)
  np.testing.assert_allclose(bar[:, 0], ground[:, 0])
  assert edge_widths(bar)[0] < edge_widths(bar)[1]


def test_partial_side_clip_preserves_taper_for_the_camera_scissor():
  ground = project_lead_bar(ROAD, 15., 8., 1.5, CAMERA)
  bar = place_lead_bar(ground, RECT, PATH, CLIP_MARGIN)
  assert bar[:, 0].min() < RECT[0] < bar[:, 0].max()
  assert place_lead_bar(ground - (1000., 0.), RECT, PATH, CLIP_MARGIN) is None
  assert place_lead_bar(ground - (0., 1000.), RECT, PATH, CLIP_MARGIN) is None


@pytest.mark.parametrize('distance,lateral,transform', [(np.nan, 0., CAMERA), (-1., 0., CAMERA), (0., 0., CAMERA),
                                                      (15., np.inf, CAMERA), (15., 0., -CAMERA), (15., 0., np.zeros((3, 3)))])
def test_invalid_projection_does_not_draw(distance, lateral, transform):
  ground = project_lead_bar(ROAD, distance, lateral, 1.5, transform)
  assert place_lead_bar(ground, RECT, PATH, CLIP_MARGIN) is None


def test_real_lead_keeps_distance_and_closing_speed_red_cue():
  assert lead_fill_alpha(50., 0.) == 0
  assert lead_fill_alpha(30., 0.) < lead_fill_alpha(10., 0.)
  assert lead_fill_alpha(30., -5.) > lead_fill_alpha(30., 0.)


def test_renderer_draws_both_trapezoids_with_existing_palette_and_red_cue(monkeypatch):
  import raylib_nb as rl
  from openpilot.selfdrive.ui.onroad.model_renderer import ModelPoints, ModelRenderer

  renderer = ModelRenderer.__new__(ModelRenderer)
  renderer._rect = rl.Rectangle(*RECT)
  renderer._path = ModelPoints(raw_points=ROAD, projected_points=PATH)
  renderer._car_space_transform = CAMERA
  renderer._path_offset_z = 1.5
  radar = NS(leadOne=NS(present=True, dRel=15., vRel=-2., yRel=-2.), leadTwo=NS(present=True, dRel=45., vRel=0., yRel=0.))
  renderer._update_leads(radar)
  draws = []
  monkeypatch.setattr(rl, 'draw_triangle_fan', lambda vertices, _, c: draws.append((vertices, (c.r, c.g, c.b, c.a))))
  renderer._draw_lead_indicator()
  assert [color for _, color in draws] == [(218, 202, 37, 255), (201, 34, 49, lead_fill_alpha(15., -2.)), (218, 202, 37, 255)]
  first = np.array(draws[0][0])[1:-1]
  assert len(np.unique(first[:, 0])) == 4
  assert first[:, 1].min() > 250. + 900. * 1.5 / 15.


@pytest.mark.parametrize('rect', [RECT, (330., 30., 1800., 1020.), (15., 15., 1050., 510.)])
def test_road_ribbons_fade_at_viewport_boundaries_without_extra_cap_fades(monkeypatch, rect):
  import raylib_nb as rl
  from openpilot.selfdrive.ui.onroad import model_renderer

  renderer = model_renderer.ModelRenderer.__new__(model_renderer.ModelRenderer)
  renderer._rect = rl.Rectangle(*rect)
  renderer._car_space_transform = np.eye(3)
  renderer._path_offset_z = 1.5
  calls = []
  monkeypatch.setattr(model_renderer, 'draw_overlay', lambda *args, **kwargs: calls.append((args, kwargs)))
  monkeypatch.setattr(model_renderer, 'nominal_lane_width', lambda *args: 18.)
  renderer._draw_overlay(PATH, gradient=model_renderer.STOCK_PATH_GRADIENT, path=True)
  assert calls[0][1] == {'gradient': model_renderer.STOCK_PATH_GRADIENT, 'side_feather': 18.,
                         'screen_fade': pytest.approx(64. / 1080. * rect[3]), 'bottom_fade': pytest.approx(.25 * rect[3]),
                         'end_fade': pytest.approx(.12 * rect[3])}

  for color in (rl.Color(255, 255, 255, 178), rl.Color(255, 0, 0, 127)):
    renderer._draw_overlay(PATH, color)
    args, options = calls[-1]
    assert args[2] is color
    assert options == {'gradient': None, 'side_feather': 0., 'screen_fade': pytest.approx(64. / 1080. * rect[3]),
                       'bottom_fade': pytest.approx(.25 * rect[3]), 'end_fade': 0.}
