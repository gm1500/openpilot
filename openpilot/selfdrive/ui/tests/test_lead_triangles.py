from types import SimpleNamespace as NS

import numpy as np
import pytest

PATH = np.array(((150., 500.), (450., 200.), (650., 200.), (950., 500.)))
RECT = (30., 20., 1080., 540.)
ROAD = np.array(((0., 0., 0.), (100., 0., 0.)))
CAMERA = np.array(((550., 900., 0.), (250., 0., 900.), (1., 0., 0.)))


def test_renderer_draws_two_triangles_with_distance_and_closing_speed_cues(monkeypatch):
  import raylib_nb as rl
  from openpilot.selfdrive.ui.onroad.model_renderer import ModelPoints, ModelRenderer

  renderer = ModelRenderer.__new__(ModelRenderer)
  renderer._rect = rl.Rectangle(*RECT)
  renderer._clip_region = renderer._rect
  renderer._path = ModelPoints(raw_points=ROAD, projected_points=PATH)
  renderer._car_space_transform = CAMERA
  renderer._path_offset_z = 1.5
  radar = NS(leadOne=NS(present=True, dRel=15., vRel=-2., yRel=-2.), leadTwo=NS(present=True, dRel=45., vRel=0., yRel=0.))
  renderer._update_leads(radar, ROAD[:, 0])
  draws = []
  monkeypatch.setattr(rl, 'draw_triangle_fan', lambda vertices, _, c: draws.append((vertices, (c.r, c.g, c.b, c.a))))
  renderer._draw_lead_indicator()
  assert [color for _, color in draws] == [(218, 202, 37, 255), (201, 34, 49, 210), (218, 202, 37, 255), (201, 34, 49, 0)]
  for vertices, _ in draws:
    assert len(vertices) == 3
    right, tip, left = vertices
    assert left[0] < tip[0] < right[0]
    assert tip[1] < left[1] == right[1]
  assert draws[1][0][1] == (670., 340.)
  assert draws[3][0][1] == (550., 280.)

  draws.clear()
  radar.leadOne.present = False
  radar.leadTwo.dRel = -10.
  renderer._update_leads(radar, ROAD[:, 0])
  renderer._draw_lead_indicator()
  assert not draws


def test_mici_shares_triangle_geometry_and_uses_only_one_marker_for_duplicate_leads():
  import raylib_nb as rl
  from openpilot.cereal import log
  from openpilot.selfdrive.ui.mici.onroad.model_renderer import ModelRenderer
  from openpilot.selfdrive.ui.tests.helpers import FakeSM

  renderer = ModelRenderer()
  renderer._rect = rl.Rectangle(*RECT)
  renderer._clip_region = renderer._rect
  renderer._path.raw_points = ROAD
  renderer._car_space_transform = CAMERA
  renderer._path_offset_z = 1.5
  renderer._status = NS(weight=lambda _: 0.)
  leads = [NS(prob=.9, x=[15.], y=[2.], v=[13.]), NS(prob=.95, x=[16.], y=[2.], v=[12.])]
  sm = FakeSM(longitudinalPlan=NS(longitudinalPlanSource=log.LongitudinalPlan.LongitudinalPlanSource.e2e),
              modelV2=NS(leadsV3=leads), carState=NS(vEgo=15.), selfdriveState=NS(enabled=True))
  sm.updated = {'modelV2': False}
  renderer._update_markers(sm)
  first, duplicate = renderer._lead_vehicles
  assert len(first.chevron) == len(first.glow) == 3 and first.fill_alpha == 210
  assert first.chevron[1] == (700., 360.)
  assert not duplicate.chevron
  sm['modelV2'].leadsV3 = [NS(prob=0., x=[], y=[])] * 2
  renderer._update_markers(sm)
  assert not renderer.has_lead
  assert not any(lead.chevron for lead in renderer._lead_vehicles)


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
