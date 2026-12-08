"""Native opacity compositing contracts, independent of the full onroad runtime."""
import ctypes
import importlib.util
import sys
import types
import unittest
from pathlib import Path
from unittest.mock import Mock, patch

import numpy as np
import raylib_nb as rl

from openpilot.selfdrive.ui.onroad.overlay_style import PATH_END_FADE_FRACTION, nominal_lane_width


class TestOverlayLoader(unittest.TestCase):
  def setUp(self):
    # Loading the ABI adapter does not need a window, GUI services or logging IPC.
    modules = {}
    for name, values in {
      'openpilot.common.swaglog': {'cloudlog': types.SimpleNamespace(warning=Mock(), info=Mock())},
      'openpilot.system.ui.lib.application': {'gui_app': types.SimpleNamespace(height=270, scale=1.)},
      'openpilot.system.ui.lib.polygon': {'Gradient': object, '_gradient_ramp': Mock(), '_pack': Mock(), 'draw_polygon': Mock()},
    }.items():
      modules[name] = types.ModuleType(name)
      vars(modules[name]).update(values)
    path = Path(__file__).parents[3] / 'system/ui/lib/overlay.py'
    spec = importlib.util.spec_from_file_location('_overlay_loader_test', path)
    self.module = importlib.util.module_from_spec(spec)
    with patch.dict(sys.modules, modules):
      spec.loader.exec_module(self.module)

  def test_stale_library_without_abi_symbol_falls_back_safely(self):
    old_library = types.SimpleNamespace(overlay_raster=Mock())
    with patch.object(ctypes, 'CDLL', return_value=old_library):
      self.assertIsNone(self.module._raster())
    old_library.overlay_raster.assert_not_called()

  def test_wrong_abi_version_falls_back_safely(self):
    old_library = types.SimpleNamespace(overlay_raster_abi_version=Mock(return_value=1), overlay_raster=Mock())
    with patch.object(ctypes, 'CDLL', return_value=old_library):
      self.assertIsNone(self.module._raster())
    old_library.overlay_raster.assert_not_called()

  def test_current_abi_has_all_thirteen_float_arguments(self):
    library = types.SimpleNamespace(overlay_raster_abi_version=Mock(return_value=2),
                                    overlay_raster_revision=Mock(return_value=1), overlay_raster=Mock())
    with patch.object(ctypes, 'CDLL', return_value=library):
      self.assertIs(self.module._raster(), library.overlay_raster)
    self.assertEqual(library.overlay_raster.argtypes[8:], [ctypes.c_float] * 13)
    self.assertIs(library.overlay_raster.restype, ctypes.c_int)

  def test_compatible_abi_without_cap_fix_revision_falls_back(self):
    old_library = types.SimpleNamespace(overlay_raster_abi_version=Mock(return_value=2), overlay_raster=Mock())
    with patch.object(ctypes, 'CDLL', return_value=old_library):
      self.assertIsNone(self.module._raster())
    old_library.overlay_raster.assert_not_called()

  def test_unknown_revision_falls_back(self):
    library = types.SimpleNamespace(overlay_raster_abi_version=Mock(return_value=2),
                                    overlay_raster_revision=Mock(return_value=0), overlay_raster=Mock())
    with patch.object(ctypes, 'CDLL', return_value=library):
      self.assertIsNone(self.module._raster())
    library.overlay_raster.assert_not_called()

  def test_stale_helper_failure_is_cached(self):
    old_library = types.SimpleNamespace(overlay_raster_abi_version=Mock(return_value=2), overlay_raster=Mock())
    with patch.object(ctypes, 'CDLL', return_value=old_library) as load:
      self.assertIsNone(self.module._raster())
      self.assertIsNone(self.module._raster())
    load.assert_called_once()
    self.module.cloudlog.warning.assert_called_once()

  def test_stale_helper_fallback_keeps_drawing_the_path(self):
    points = np.array([[10, 20], [10, 10], [20, 10], [20, 20]], np.float32)
    rect = object()
    old_library = types.SimpleNamespace(overlay_raster_abi_version=Mock(return_value=2), overlay_raster=Mock())
    for color, gradient in ((object(), None), (None, object())):
      with self.subTest(gradient=gradient is not None):
        with patch.object(ctypes, 'CDLL', return_value=old_library), patch.object(self.module, 'draw_polygon') as draw:
          self.module.draw_overlay(rect, points, color, gradient=gradient, end_fade=100.)
        draw.assert_called_once()
        self.assertIs(draw.call_args.args[0], rect)
        np.testing.assert_array_equal(draw.call_args.args[1], points)
        self.assertIs(draw.call_args.args[2], color)
        self.assertIs(draw.call_args.args[3], gradient)
    old_library.overlay_raster.assert_not_called()


class TestOverlayRaster(unittest.TestCase):
  @classmethod
  def setUpClass(cls):
    suffix = '.dylib' if sys.platform == 'darwin' else '.so'
    library = Path(__file__).parents[3] / 'system/ui/lib' / f'liboverlay_raster{suffix}'
    if not library.exists():
      raise unittest.SkipTest('Build the UI native overlay library before running raster tests')
    cls.library = ctypes.CDLL(library)
    cls.library.overlay_raster_abi_version.argtypes = []
    cls.library.overlay_raster_abi_version.restype = ctypes.c_int
    if cls.library.overlay_raster_abi_version() != 2:
      raise RuntimeError('Rebuild the native overlay library for ABI version 2')
    cls.library.overlay_raster_revision.restype = ctypes.c_int
    if cls.library.overlay_raster_revision() != 1:
      raise RuntimeError('Rebuild the native overlay library for renderer revision 1')
    cls.raster = cls.library.overlay_raster
    cls.raster.argtypes = [ctypes.c_void_p, ctypes.c_int, ctypes.c_int, ctypes.c_int64,
                          ctypes.c_void_p, ctypes.c_int, ctypes.c_void_p, ctypes.c_int] + [ctypes.c_float] * 13
    cls.raster.restype = ctypes.c_int

  def setUp(self):
    self.image = np.zeros((270, 360, 4), dtype=np.uint8)
    self.image[:, :, 3] = 255
    self.points = np.array([[80, 250], [80, 20], [240, 20], [240, 250]], dtype=np.float32)
    self.ramp = np.array([0xffffffff], dtype=np.uint32)

  def draw(self, points=None, *, image=None, ramp=None, gradient=(0., 0., 0.), clip=(0., 0., 360., 270.),
           scale=1., feather=0., screen=0., bottom=0., cap=0., end=0.):
    points = self.points if points is None else np.ascontiguousarray(points, dtype=np.float32)
    image = self.image if image is None else image
    ramp = self.ramp if ramp is None else np.ascontiguousarray(ramp, dtype=np.uint32)
    return self.raster(image.ctypes.data, image.shape[1], image.shape[0], image.strides[0],
                       points.ctypes.data, len(points), ramp.ctypes.data, len(ramp),
                       *gradient, *clip, scale, feather, screen, bottom, cap, end)

  def test_unfaded_solid_matches_native_polygon(self):
    # Fractional positions and bends exercise coverage, not just integer rectangles.
    points = np.array([[20.25, 240.7], [80.8, 170.3], [95.2, 80.4], [130.7, 20.1],
                       [215.4, 20.1], [225.2, 80.4], [230.8, 170.3], [290.25, 240.7]], np.float32)
    baseline = np.full_like(self.image, [19, 31, 47, 255])
    self.image[:] = baseline
    ramp = np.array([0x8945bfe1], np.uint32)
    rl.cpu.target(baseline, baseline.shape[1], baseline.shape[0], baseline.strides[0])
    rl.cpu.polygon(points, ramp)
    self.assertEqual(self.draw(points, ramp=ramp), 0)
    difference = np.abs(baseline.astype(np.int16) - self.image.astype(np.int16))
    # Pixel-center boundary coverage can differ at polygon edges; interior colors cannot.
    np.testing.assert_allclose(self.image[30:235, 140:200], baseline[30:235, 140:200], atol=1)
    self.assertLess(float(np.mean(difference)), .5)

  def test_dynamic_gradient_keeps_color_and_opacity(self):
    # Eleven independently changing RGBA stops, including nonmonotonic brightness/alpha.
    stops = np.linspace(0., 1., 11)
    channels = np.array([[25+i*19, 230-i*13, (i*37)%256, 35+(i*23)%190] for i in range(11)])
    rgba = np.rint(np.stack([np.interp(np.linspace(0., 1., 256), stops, channels[:, i]) for i in range(4)], axis=1)).astype(np.uint8)
    ramp = rgba.view(np.uint32).ravel()
    baseline = np.full_like(self.image, [19, 31, 47, 255])
    self.image[:] = baseline
    coefficients = (.0003, -.003, .87)
    rl.cpu.target(baseline, baseline.shape[1], baseline.shape[0], baseline.strides[0])
    rl.cpu.polygon(self.points, ramp, *coefficients)
    self.assertEqual(self.draw(ramp=ramp, gradient=coefficients), 0)
    np.testing.assert_allclose(self.image[21:249, 81:239], baseline[21:249, 81:239], atol=2)

  def test_side_feather_is_inward_and_center_stays_opaque(self):
    self.assertEqual(self.draw(feather=30.), 0)
    row = self.image[140, :, 0].astype(int)
    self.assertTrue(np.all(row[:80] == 0))
    self.assertTrue(np.all(row[240:] == 0))
    self.assertTrue(np.all(np.diff(row[80:111]) >= 0))
    self.assertTrue(np.all(np.diff(row[209:240]) <= 0))
    self.assertEqual(row[160], 255)
    self.assertLess(row[80], 15)

  def test_bottom_and_near_cap_fade_over_requested_distance(self):
    points = np.array([[80, 270], [80, 20], [240, 20], [240, 270]], np.float32)
    self.assertEqual(self.draw(points, bottom=32.4), 0)  # twelve percent of screen height
    self.assertLess(self.image[269, 160, 0], 10)
    self.assertTrue(110 < self.image[253, 160, 0] < 150)
    self.assertEqual(self.image[236, 160, 0], 255)
    self.image[:, :, :3] = 0
    self.assertEqual(self.draw(cap=40.), 0)
    self.assertLess(self.image[249, 160, 0], 10)
    self.assertTrue(110 < self.image[230, 160, 0] < 150)
    self.assertEqual(self.image[209, 160, 0], 255)

  def test_far_cap_uses_same_requested_distance_as_near_cap(self):
    self.assertEqual(self.draw(end=40.), 0)
    self.assertLess(self.image[20, 160, 0], 10)
    self.assertTrue(120 < self.image[40, 160, 0] < 140)
    self.assertEqual(self.image[60, 160, 0], 255)
    self.assertEqual(self.image[249, 160, 0], 255)
    self.assertTrue(np.all(np.diff(self.image[20:61, 160, 0].astype(int)) >= 0))

  def test_far_fade_measures_perpendicular_distance_to_slanted_cap(self):
    points = np.array([[60, 250], [80, 60], [240, 100], [270, 250]], np.float32)
    self.assertEqual(self.draw(points, end=40.), 0)
    # Far cap is y=.25*x+40. Equal normal distances must have equal opacity.
    normal_length = np.hypot(1., .25)
    for x in (100, 160, 220):
      for distance in (5., 20., 45.):
        y = round(.25*(x+.5) + 40. + distance*normal_length - .5)
        actual_distance = (y+.5 - .25*(x+.5) - 40.) / normal_length
        expected = round(255 * min(actual_distance / 40., 1.))
        self.assertAlmostEqual(int(self.image[y, x, 0]), expected, delta=1)

  def test_duplicate_far_samples_preserve_end_fade(self):
    self.assertEqual(self.draw(end=40., cap=35., feather=20.), 0)
    expected = self.image.copy()
    self.image[:, :, :3] = 0
    points = np.array([[80, 250], [80, 140], [80, 20], [80, 20],
                       [240, 20], [240, 20], [240, 140], [240, 250]], np.float32)
    self.assertEqual(self.draw(points, end=40., cap=35., feather=20.), 0)
    np.testing.assert_array_equal(self.image, expected)

  def test_subpixel_cap_tangent_cannot_reverse_the_fade(self):
    # The adjacent row's center is 0.4 physical pixels beyond the cap even
    # though its left edge still approaches it. This can occur on road crests:
    # choosing that almost-tangent row flips the fade away from the whole path.
    points = np.array([[80, 250], [80, 40.01], [80, 40],
                       [240, 40], [240, 39.19], [240, 250]], np.float32)
    for scale in (.5, 1., 2.):
      for cap in ('near', 'far'):
        with self.subTest(scale=scale, cap=cap):
          self.image[:, :, :3] = 0
          ribbon = points if cap == 'far' else np.concatenate((points[:3][::-1], points[3:][::-1]))
          # Keep the same physical geometry and fade length at each UI scale.
          fades = {'end': 40. / scale} if cap == 'far' else {'cap': 40. / scale}
          self.assertEqual(self.draw(ribbon / scale, scale=scale, clip=(0., 0., 360. / scale, 270. / scale), **fades), 0)
          self.assertLess(self.image[40, 160, 0], 10)
          self.assertTrue(120 < self.image[60, 160, 0] < 140)
          self.assertEqual(self.image[80, 160, 0], 255)
          self.assertEqual(self.image[200, 160, 0], 255)

  def test_overlapping_start_end_fades_do_not_multiply_twice(self):
    points = np.array([[80, 150], [80, 100], [240, 100], [240, 150]], np.float32)
    self.assertEqual(self.draw(points, cap=40., end=40., feather=20.), 0)
    column = self.image[100:150, 160, 0].astype(int)
    self.assertLess(column[0], 5)
    self.assertLess(column[-1], 5)
    self.assertEqual(column[24], column[25])
    self.assertAlmostEqual(column.max(), round(255 * 24.5 / 40.), delta=1)
    self.assertTrue(np.all(np.diff(column[:25]) >= 0))
    self.assertTrue(np.all(np.diff(column[25:]) <= 0))

  def test_far_fade_retains_gradient_beyond_its_band(self):
    rgba = np.array([[80, 20, 200, 90], [120, 230, 30, 160], [240, 150, 40, 220]], np.uint8)
    ramp = rgba.view(np.uint32).ravel()
    self.image[:] = [19, 31, 47, 255]
    self.assertEqual(self.draw(ramp=ramp, gradient=(0., .003, 0.)), 0)
    expected = self.image.copy()
    self.image[:] = [19, 31, 47, 255]
    self.assertEqual(self.draw(ramp=ramp, gradient=(0., .003, 0.), end=40.), 0)
    np.testing.assert_array_equal(self.image[60:250], expected[60:250])
    self.assertLess(np.max(np.abs(self.image[20, 160].astype(int) - [19, 31, 47, 255])), 3)

  def test_both_side_entries_fade_and_clip_is_strict(self):
    points = np.array([[-20, 250], [-20, 20], [380, 20], [380, 250]], np.float32)
    self.assertEqual(self.draw(points, clip=(15., 10., 330., 250.), screen=40.), 0)
    row = self.image[140, :, 0]
    self.assertTrue(np.all(row[:15] == 0))
    self.assertTrue(np.all(row[345:] == 0))
    self.assertLess(row[15], 10)
    self.assertLess(row[344], 10)
    self.assertEqual(row[56], 255)
    self.assertEqual(row[303], 255)

  def test_scale_and_negative_framebuffer_stride(self):
    self.assertEqual(self.draw(feather=24., cap=36., end=36., scale=.5), 0)
    expected = self.image.copy()
    buffer = np.zeros_like(self.image)
    buffer[:, :, 3] = 255
    self.assertEqual(self.draw(image=buffer[::-1], feather=24., cap=36., end=36., scale=.5), 0)
    np.testing.assert_array_equal(buffer[::-1], expected)
    self.assertTrue(np.all(expected[125:, :, :3] == 0))
    self.assertEqual(expected[60, 80, 0], 255)
    self.assertEqual(expected[60, 39, 0], 0)

  def test_narrow_path_has_no_center_seam(self):
    points = np.array([[154, 250], [154, 20], [166, 20], [166, 250]], np.float32)
    self.assertEqual(self.draw(points, feather=30.), 0)
    row = self.image[140, 154:166, 0].astype(int)
    self.assertGreater(row.max(), 0)
    self.assertTrue(np.all(np.diff(row[:6]) >= 0))
    self.assertTrue(np.all(np.diff(row[6:]) <= 0))
    self.assertLessEqual(abs(row[5] - row[6]), 1)

  def test_feather_width_is_perpendicular_on_a_diagonal(self):
    points = np.array([[80, 250], [250, 80], [330, 160], [160, 330]], np.float32)
    self.assertEqual(self.draw(points, feather=30.), 0)
    # At y=180.5 the left side is x=149.5. Horizontal displacement of 21px
    # is about 15px normal to its 45-degree boundary: half the requested fade.
    self.assertTrue(120 <= self.image[180, 170, 0] <= 135)
    self.assertEqual(self.image[180, 210, 0], 255)

  def test_curved_ribbon_center_has_no_joint_seams_or_double_blend(self):
    center = np.array([[125, 250], [180, 200], [120, 140], [190, 80], [165, 20]], np.float32)
    points = np.concatenate((center - [40, 0], (center + [40, 0])[::-1])).astype(np.float32)
    self.assertEqual(self.draw(points, ramp=np.array([0x80808080], np.uint32), feather=12.), 0)
    self.assertLessEqual(self.image[:, :, :3].max(), 64)
    for y in range(21, 249):
      x = int(np.interp(y + .5, center[::-1, 1], center[::-1, 0]))
      self.assertEqual(self.image[y, x, 0], 64, (x, y))

  def test_fractional_scale_offset_clip_on_720p_target(self):
    image = np.zeros((720, 1280, 4), np.uint8)
    image[:, :, 3] = 255
    points = np.array([[-100, 900], [-100, -100], [2000, -100], [2000, 900]], np.float32)
    clip, scale = (19.7, 23.4, 123.2, 111.7), .73
    self.assertEqual(self.draw(points, image=image, clip=clip, scale=scale), 0)
    ys, xs = np.where(image[:, :, 0] != 0)
    left, top = int(clip[0]*scale), int(clip[1]*scale)
    self.assertEqual((xs.min(), ys.min()), (left, top))
    self.assertEqual((xs.max()+1, ys.max()+1),
                     (left+int(np.ceil(clip[2]*scale)), top+int(np.ceil(clip[3]*scale))))

  def test_style_keeps_long_far_end_fade_and_nominal_lane_reference(self):
    for screen_height in (720., 1080.):
      viewport_height = screen_height - 40.
      self.assertGreaterEqual(PATH_END_FADE_FRACTION * viewport_height, .1 * screen_height)
    transform = np.array([[1080., 2000., 0.], [540., 0., 2000.], [1., 0., 0.]])
    rect = (20., 20., 2120., 1040.)
    width = nominal_lane_width(transform, rect, 1.3, .025)
    self.assertGreater(width, 4.)
    # Geometry and the nominal physical stroke are the only inputs: confidence
    # changes in model lane widths cannot change the path's feather reference.
    self.assertAlmostEqual(width, .05 * (1060. - 540.) / 1.3)

  def test_malformed_arguments_do_not_write(self):
    before = self.image.copy()
    cases = [{'scale': 0.}, {'scale': float('nan')}, {'feather': -1.}, {'end': -1.}, {'end': float('nan')},
             {'points': [[0., 0.], [1., 1.], [2., 2.]]},
             {'points': [[0., 0.], [float('nan'), 1.], [2., 2.], [3., 3.]]}]
    for kwargs in cases:
      with self.subTest(kwargs=kwargs):
        self.assertNotEqual(self.draw(**kwargs), 0)
        np.testing.assert_array_equal(self.image, before)


if __name__ == '__main__':
  unittest.main()
