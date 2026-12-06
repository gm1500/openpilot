import unittest
from types import SimpleNamespace
from unittest.mock import patch

import numpy as np
import raylib_nb as rl

from openpilot.selfdrive.ui.onroad.overlay_fade import ribbon_parts
from openpilot.system.ui.lib.polygon import Gradient, draw_faded_polygon, draw_polygon, gradient_y_stops


class TestOverlayRaster(unittest.TestCase):
  WIDTH, HEIGHT = 480, 320

  def setUp(self):
    self.app_patch = patch('openpilot.system.ui.lib.polygon.gui_app', SimpleNamespace(height=self.HEIGHT))
    self.target_patch = patch.object(rl.cpu, 'target_raylib')
    self.app_patch.start()
    self.target_patch.start()
    self.addCleanup(self.app_patch.stop)
    self.addCleanup(self.target_patch.stop)

  def render(self, polygon, rect, *, gradient=None, feather=20., original=False):
    image = np.zeros((self.HEIGHT, self.WIDTH, 4), dtype=np.uint8)
    rl.cpu.target(image, self.WIDTH, self.HEIGHT, image.strides[0])
    color = None if gradient else rl.Color(100, 200, 50, 160)
    if original:
      draw_polygon(rect, polygon, color, gradient)
    else:
      bounds = (rect.x, rect.y, rect.width, rect.height)
      stops = gradient_y_stops(rect, gradient) if gradient else ()
      core, points, opacity = ribbon_parts(polygon, bounds, feather, 32., 24., stops)
      draw_faded_polygon(rect, points, opacity, color, gradient, core)
    return image

  def test_native_side_feather_keeps_footprint_and_centre_alpha(self):
    polygon = np.array([[100., 400.], [100., 20.], [380., 20.], [380., 400.]], dtype=np.float32)
    result = self.render(polygon, rl.Rectangle(0., 0., self.WIDTH, self.HEIGHT))
    self.assertFalse(result[:, :100].any())
    self.assertFalse(result[:, 380:].any())
    row = result[160, :, 3]
    self.assertLess(row[100], 10)
    self.assertTrue(np.all(np.diff(row[100:120].astype(int)) >= 0))
    self.assertEqual(row[120], 160)
    self.assertEqual(row[240], 160)
    self.assertLessEqual(result[:, :, 3].max(), 160)

  def test_native_gradient_core_is_unchanged_in_an_asymmetric_viewport(self):
    rect = rl.Rectangle(20., 45., 440., 250.)
    polygon = np.array([[100., 400.], [100., 10.], [380., 10.], [380., 400.]], dtype=np.float32)
    for gradient in (
      Gradient((0., 1.), (0., 0.), [rl.Color(13, 248, 122, 102), rl.Color(114, 255, 92, 89), rl.Color(114, 255, 92, 0)], [0., .5, 1.]),
      Gradient((0., 1.), (0., 0.), [rl.Color(240, 240, 240, 102), rl.Color(255, 50, 50, 102),
                                  rl.Color(155, 250, 77, 64), rl.Color(255, 90, 90, 0)], [0., .31, .64, 1.]),
    ):
      with self.subTest(stops=gradient.stops):
        original = self.render(polygon, rect, gradient=gradient, original=True)
        faded = self.render(polygon, rect, gradient=gradient)
        np.testing.assert_array_equal(faded[70:250, 130:350], original[70:250, 130:350])

  def test_native_curved_translucent_ribbon_has_no_double_blended_seams(self):
    progress = np.linspace(0., 1., 20)
    y = 350. - 300. * progress
    centre = 240. + 65. * np.sin(2. * np.pi * progress)
    width = 90. - 70. * progress
    polygon = np.concatenate((np.column_stack((centre - width, y)), np.column_stack((centre + width, y))[::-1])).astype(np.float32)
    result = self.render(polygon, rl.Rectangle(0., 0., self.WIDTH, self.HEIGHT))
    self.assertEqual(result[:, :, 3].max(), 160)
    self.assertGreater(np.count_nonzero(result[:, :, 3] == 160), 1000)


if __name__ == '__main__':
  unittest.main()
