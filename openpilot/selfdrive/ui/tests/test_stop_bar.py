import math
import sys
from types import SimpleNamespace as NS
from unittest.mock import Mock

import numpy as np
import pytest

from openpilot.selfdrive.modeld.constants import ModelConstants
from openpilot.selfdrive.ui.onroad.model_stop import ModelStop, StopMarker
from openpilot.selfdrive.ui.onroad.stop_bar import bar_colors, draw_stop_bar
from openpilot.selfdrive.ui.onroad.stop_bar_geometry import _flat_fan, _inset_quad, stop_bar_geometry


class Messages(dict):
  def __init__(self):
    t = np.asarray(ModelConstants.T_IDXS)
    zeros = np.zeros_like(t)
    super().__init__(modelV2=NS(position=NS(x=t * 8., y=zeros.copy(), z=zeros.copy()), orientation=NS(y=zeros.copy(), z=zeros.copy())),
                     carState=NS(vEgo=8., gearShifter='drive', brakePressed=False, brakeHoldActive=False, gasPressed=False),
                     selfdriveState=NS(enabled=True), carControl=NS(longActive=True),
                     radarState=NS(leadOne=NS(present=False), leadTwo=NS(present=False)),
                     extrinsicsCalibration=NS(calStatus='calibrated'),
                     longitudinalPlan=NS(stopTarget=NS(active=False, approaching=True, approachDistance=42., distance=-1., holding=False)))
    self.valid = dict.fromkeys(self, True)
    self.recv_frame = dict.fromkeys(self, 10)
    self.recv_time = dict.fromkeys(self, 100.)
    self.logMonoTime = dict.fromkeys(self, 100_000_000_000)


def test_first_green_frame_through_confirmation_and_hold():
  sm, display = Messages(), ModelStop()
  target = sm['longitudinalPlan'].stopTarget
  display.update(sm, 1, 100.)
  assert display.marker.approaching
  assert display.marker.text == 'MODEL WANTS TO STOP IN 42.0 m'
  assert display.marker.position[0] == pytest.approx(43.52)
  assert bar_colors(display.marker, 8.) == ((23, 134, 68), None)

  target.active, target.approaching, target.distance = True, False, 41.2
  display.update(sm, 1, 100.05)
  assert not display.marker.approaching
  assert display.marker.text == 'MODEL WANTS TO STOP IN 41.2 m'
  assert bar_colors(display.marker, 8.) == ((218, 202, 37), None)
  target.distance = 15.
  display.update(sm, 1, 100.1)
  assert bar_colors(display.marker, 8.) == ((218, 202, 37), (201, 34, 49))

  sm['carState'].vEgo = 0.
  target.holding, target.distance = True, 0.
  display.update(sm, 1, 100.15)
  assert display.marker.text == 'BRAKE HOLD  0.0 m'


def test_shorter_path_clips_projection_only_then_green_withdraws_immediately():
  sm, display = Messages(), ModelStop()
  sm['modelV2'].position.x *= .25
  display.update(sm, 1, 100.)
  assert display.marker.position[0] == pytest.approx(21.52)
  assert display.marker.distance == 42.
  sm['longitudinalPlan'].stopTarget.approaching = False
  sm['carState'].brakePressed = True
  display.update(sm, 1, 100.05)
  assert display.marker is None


def test_confirmed_brake_takeover_is_only_visual_and_clears_on_release():
  sm, display = Messages(), ModelStop()
  target = sm['longitudinalPlan'].stopTarget
  target.active, target.approaching, target.distance = True, False, 16.
  display.update(sm, 1, 100.)
  target.active = sm['selfdriveState'].enabled = sm['carControl'].longActive = False
  sm['carState'].brakePressed = True
  display.update(sm, 1, 100.1)
  assert display.marker.text == 'DRIVER BRAKING  15.2 m'
  assert not target.active and not target.approaching and target.distance == 16.
  sm['carState'].brakePressed = False
  display.update(sm, 1, 100.15)
  assert display.marker is None


def test_brake_output_alone_cannot_retain_a_withdrawn_stop():
  sm, display = Messages(), ModelStop()
  target = sm['longitudinalPlan'].stopTarget
  target.active, target.approaching, target.distance = True, False, 16.
  sm['carOutput'] = NS(actuatorsOutput=NS(brake=.25))
  for attr in (sm.valid, sm.recv_frame, sm.recv_time, sm.logMonoTime):
    attr['carOutput'] = attr['carControl']
  display.update(sm, 1, 100.)
  assert display.marker is not None
  target.active = False
  display.update(sm, 1, 100.1)
  assert display.marker is None


@pytest.mark.parametrize('service', list(Messages()))
def test_stale_or_invalid_input_removes_bar(service):
  sm, display = Messages(), ModelStop()
  display.update(sm, 1, 100.)
  assert display.marker is not None
  sm.logMonoTime[service] -= 1_000_000_000
  display.update(sm, 1, 100.01)
  assert display.marker is None
  sm.logMonoTime[service] += 1_000_000_000
  sm.valid[service] = False
  display.update(sm, 1, 100.02)
  assert display.marker is None


@pytest.mark.parametrize('service,field,value', [
  ('carState', 'gearShifter', 'reverse'), ('carState', 'brakePressed', True), ('carState', 'gasPressed', True),
  ('carControl', 'longActive', False), ('selfdriveState', 'enabled', False), ('extrinsicsCalibration', 'calStatus', 'uncalibrated'),
])
def test_green_requires_live_eligible_target(service, field, value):
  sm, display = Messages(), ModelStop()
  setattr(sm[service], field, value)
  display.update(sm, 1, 100.)
  assert display.marker is None


@pytest.mark.parametrize('distance', [-1., math.nan, math.inf, 150.1])
def test_invalid_or_missing_target_never_fabricates_a_range(distance):
  sm, display = Messages(), ModelStop()
  sm['longitudinalPlan'].stopTarget.approachDistance = distance
  display.update(sm, 1, 100.)
  assert display.marker is None
  sm['longitudinalPlan'].stopTarget.approachDistance = 45.
  sm['modelV2'].orientation.y[3] = math.nan
  display.update(sm, 1, 100.05)
  assert display.marker is None


@pytest.mark.parametrize('lead', ['leadOne', 'leadTwo'])
def test_nearer_real_lead_suppresses_green_and_confirmed_stop(lead):
  sm, display = Messages(), ModelStop()
  real = NS(present=True, dRel=35., vLead=18.)
  setattr(sm['radarState'], lead, real)
  display.update(sm, 1, 100.)
  assert display.marker is None
  target = sm['longitudinalPlan'].stopTarget
  target.active, target.approaching, target.distance = True, False, 42.
  display.update(sm, 1, 100.05)
  assert display.marker is None
  real.dRel = 75.
  display.update(sm, 1, 100.1)
  assert display.marker is not None


RECT = NS(x=30., y=30., width=2100., height=1020.)


def project(x, y, z):
  return 1080 + 900 * y / x, 400 + 900 * (z + .1 * y) / x


@pytest.mark.parametrize('approaching', [True, False])
def test_bar_stays_level_and_path_wide_on_banked_road(approaching):
  polygon = np.array([(400., 1000.), (900., 400.), (1100., 400.), (1700., 1000.)])
  marker = StopMarker((30., 0., 0.), 0., 28.48, approaching, False)
  points, docked = stop_bar_geometry(marker, 1.5, project, RECT, projected_path=polygon)
  assert not docked
  assert points[1, 1] == points[0, 1] < points[2, 1] == points[3, 1]
  for index, (x, y) in enumerate(points):
    expected = 900. - (y - 400.) * 500. / 600. if index in (0, 3) else 1100. + y - 400.
    assert x == pytest.approx(expected)
  for vertices in (points, _inset_quad(points, 2.)):
    fan = np.asarray(_flat_fan(vertices))
    a, b = fan[1:-1] - fan[0], fan[2:] - fan[0]
    assert np.all(a[:, 0] * b[:, 1] - a[:, 1] * b[:, 0] < 0.)  # camera-facing triangles


def test_label_below_bar_and_no_green_dock(monkeypatch):
  rl = Mock()
  rl.Vector2 = lambda x, y: (x, y)
  monkeypatch.setitem(sys.modules, 'raylib_nb', rl)
  monkeypatch.setitem(sys.modules, 'openpilot.system.ui.lib.text_measure', NS(measure_text_cached=lambda *args: NS(x=600., y=45.)))
  marker = StopMarker((42., 0., 0.), 0., 40.48, True, False)
  draw_stop_bar(marker, 8., 1.5, project, RECT, None, None, None)
  assert rl.draw_triangle_fan.call_count == 1
  assert rl.draw_text_ex.call_args.args[1] == 'MODEL WANTS TO STOP IN 40.5 m'
  assert rl.draw_text_ex.call_args.args[2][1] > max(y for x, y in rl.draw_triangle_fan.call_args.args[0])
  draw_stop_bar(marker, 8., 1.5, lambda *args: None, RECT, None, None, None)
  assert rl.draw_triangle_fan.call_count == rl.draw_text_ex.call_count == 1
