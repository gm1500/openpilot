from types import SimpleNamespace

import numpy as np
import pytest


@pytest.mark.parametrize("allow_invert", [True, False])
def test_polygon_clips_depth_and_both_edges_before_checking_hills(allow_invert):
  from openpilot.selfdrive.ui.onroad.model_renderer import ModelRenderer

  renderer = ModelRenderer.__new__(ModelRenderer)
  renderer._car_space_transform = np.array([[0, 1, 0], [1, 0, 0], [0, 0, 1]], dtype=np.float32)
  renderer._clip_region = SimpleNamespace(x=-3, y=0, width=6, height=10)
  # At the third point only the left edge is visible. Its low row must not
  # cause the subsequent visible points to disappear when checking hills.
  points = np.array([[0, 0, 0], [7, 0, 1], [2, 2.5, 1], [6, 1, 1], [8, 0, 1], [4, -.5, 1]], dtype=np.float32)
  polygon = renderer._map_line_to_polygon(points, 1., 0., len(points) - 1, 100., allow_invert)
  left, right = [(-1., 7.), (0., 6.)], [(1., 7.), (2., 6.)]
  if allow_invert:
    left.append((-1., 8.))
    right.append((1., 8.))
  left.append((-1.5, 4.))
  right.append((.5, 4.))
  np.testing.assert_array_equal(polygon, left + right[::-1])
