import numpy as np
import pytest

from openpilot.selfdrive.ui.onroad.lead_bar_geometry import path_bounds_at_y


@pytest.mark.parametrize('reverse', [False, True])
def test_screen_row_interpolates_both_edges_and_end_caps(reverse):
  path = np.array([(100., 500.), (200., 100.), (260., 100.), (500., 500.)])
  if reverse:
    path = path[::-1]
  assert path_bounds_at_y(path, 300.) == pytest.approx((150., 380.))
  assert path_bounds_at_y(path, 100.) == pytest.approx((200., 260.))
  assert path_bounds_at_y(path, 500.) == pytest.approx((100., 500.))
  assert path_bounds_at_y(path, 99.) is None
  assert path_bounds_at_y(path, 501.) is None


def test_curved_path_uses_current_cross_section_including_roll():
  # Paired world-depth endpoints have different screen Y under camera roll.
  path = np.array([(100., 500.), (180., 300.), (400., 100.), (460., 120.), (380., 340.), (500., 540.)])
  assert path_bounds_at_y(path, 320.) == pytest.approx((172., 380. + 80. * 20. / 220.))
  shifted = path + (37., 19.)
  assert path_bounds_at_y(shifted, 339.) == pytest.approx(np.array(path_bounds_at_y(path, 320.)) + 37.)


@pytest.mark.parametrize('path', [None, [], [(0., 0.), (1., 1.)], [(0., 0., 0.)] * 3,
                                  [(0., 0.), (float('nan'), 1.), (2., 2.)],
                                  [(0., 0.), (0., 1.), (0., 2.)], ['invalid']])
def test_missing_invalid_or_zero_width_path_has_no_invented_width(path):
  assert path_bounds_at_y(path, .5) is None


@pytest.mark.parametrize('y', [float('nan'), float('inf'), -float('inf')])
def test_nonfinite_screen_row_has_no_bounds(y):
  assert path_bounds_at_y([(0., 0.), (1., 0.), (1., 1.), (0., 1.)], y) is None
