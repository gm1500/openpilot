import unittest

import numpy as np

from openpilot.selfdrive.ui.onroad.overlay_fade import nominal_lane_width, ribbon_mesh, ribbon_parts


def rectangle(left=300., right=700., near=500., far=100.):
  return np.array([[left, near], [left, far], [right, far], [right, near]])


def triangle_weights(points, position):
  triangles = points.reshape(-1, 3, 2)
  if not len(triangles):
    return np.empty((0, 3))
  a, b, c = triangles[:, 0], triangles[:, 1], triangles[:, 2]
  denominator = (b[:, 1] - c[:, 1]) * (a[:, 0] - c[:, 0]) + (c[:, 0] - b[:, 0]) * (a[:, 1] - c[:, 1])
  x, y = position
  first = ((b[:, 1] - c[:, 1]) * (x - c[:, 0]) + (c[:, 0] - b[:, 0]) * (y - c[:, 1])) / denominator
  second = ((c[:, 1] - a[:, 1]) * (x - c[:, 0]) + (a[:, 0] - c[:, 0]) * (y - c[:, 1])) / denominator
  return np.column_stack((first, second, 1. - first - second))


def opacity_at(points, opacity, position):
  weights = triangle_weights(points, position)
  inside = np.all(weights >= -1e-5, axis=1)
  values = (weights[inside] * opacity.reshape(-1, 3)[inside]).sum(axis=1)
  return float(values.max()) if len(values) else 0.


def polygon_area(points):
  return abs(float(np.sum(points[:, 0] * np.roll(points[:, 1], -1) - points[:, 1] * np.roll(points[:, 0], -1)))) / 2.


def mesh_area(points):
  return sum(polygon_area(triangle) for triangle in points.reshape(-1, 3, 2))


def polygon_contains(points, position):
  # An independent ray crossing check for the core polygons returned to the native rasterizer.
  x, y = position
  a, b = points, np.roll(points, -1, axis=0)
  crossed = (a[:, 1] > y) != (b[:, 1] > y)
  intersections = a[crossed, 0] + (y - a[crossed, 1]) * (b[crossed, 0] - a[crossed, 0]) / (b[crossed, 1] - a[crossed, 1])
  return int(np.count_nonzero(intersections > x)) % 2 == 1


class TestOverlayFade(unittest.TestCase):
  def test_path_feather_is_inward_with_unchanged_opaque_centre(self):
    points, alpha = ribbon_mesh(rectangle(), (0., 0., 1000., 600.), feather_px=30.)
    self.assertGreater(len(points), 0)
    self.assertTrue(np.all((points[:, 0] >= 300.) & (points[:, 0] <= 700.)))
    self.assertTrue(np.all((points[:, 1] >= 100.) & (points[:, 1] <= 500.)))
    for x, expected in ((299., 0.), (300., 0.), (315., .5), (330., 1.), (500., 1.), (670., 1.), (685., .5), (700., 0.)):
      with self.subTest(x=x):
        self.assertAlmostEqual(opacity_at(points, alpha, (x, 300.)), expected, places=5)

  def test_start_cap_fades_inside_viewport_without_fading_the_whole_ribbon(self):
    points, alpha = ribbon_mesh(rectangle(), (0., 0., 1000., 600.), feather_px=0.)
    profile = [opacity_at(points, alpha, (500., 500. - distance)) for distance in (0., 12., 24., 48., 100.)]
    self.assertAlmostEqual(profile[0], 0., places=5)
    self.assertTrue(0. < profile[1] < profile[2] < profile[3])
    self.assertAlmostEqual(profile[3], 1., places=5)
    self.assertAlmostEqual(profile[4], 1., places=5)

  def test_bottom_entry_reaches_zero_at_the_offset_viewport_boundary(self):
    for offset in ((0., 0.), (100., 80.)):
      with self.subTest(offset=offset):
        shift = np.array(offset)
        points, alpha = ribbon_mesh(rectangle(near=700.) + shift, (*offset, 1000., 600.))
        profile = [opacity_at(points, alpha, (500. + offset[0], 600. + offset[1] - distance)) for distance in (0., 16., 32., 64.)]
        self.assertAlmostEqual(profile[0], 0., places=5)
        self.assertTrue(0. < profile[1] < profile[2] < profile[3])
        self.assertAlmostEqual(profile[3], 1., places=5)

  def test_slanted_side_entry_is_clipped_at_zero_alpha(self):
    original = np.array([[-500., 1000.], [500., 500.], [1000., 500.], [0., 1000.]])
    points, alpha = ribbon_mesh(original, (0., 0., 2160., 1080.), feather_px=30.)
    border = np.abs(points[:, 0]) < 1e-5
    self.assertTrue(border.any())
    np.testing.assert_allclose(alpha[border], 0., atol=1e-6)
    self.assertGreater(opacity_at(points, alpha, (250., 750.)), .99)
    # A triangle crossing the boundary could interpolate nonzero alpha at x=0.
    triangles = points.reshape(-1, 3, 2)
    self.assertFalse(np.any((triangles[:, :, 0].min(axis=1) < -1e-5) & (triangles[:, :, 0].max(axis=1) > 1e-5)))

  def test_wide_path_with_both_sides_offscreen_keeps_its_visible_centre(self):
    points, alpha = ribbon_mesh(rectangle(-200., 1200.), (0., 0., 1000., 600.), feather_px=30.)
    self.assertAlmostEqual(opacity_at(points, alpha, (500., 300.)), 1., places=5)
    for x, expected in ((0., 0.), (32., .5), (64., 1.), (936., 1.), (968., .5), (1000., 0.)):
      with self.subTest(x=x):
        self.assertAlmostEqual(opacity_at(points, alpha, (x, 300.)), expected, places=5)
    # Tiny zero-alpha corner triangles may be culled, but an offscreen pair of
    # outer edges must not erase a significant part of the visible ribbon.
    self.assertGreater(mesh_area(points), 400000. * .999)
    self.assertLessEqual(mesh_area(points), 400000. + .1)

  def test_large_feather_preserves_a_thin_distant_path(self):
    points, alpha = ribbon_mesh(rectangle(400., 410.), (0., 0., 1000., 600.), feather_px=30.)
    self.assertTrue(np.isfinite(points).all() and np.isfinite(alpha).all())
    self.assertTrue(np.all((alpha >= 0.) & (alpha <= 1.)))
    self.assertAlmostEqual(opacity_at(points, alpha, (405., 300.)), 1., places=5)
    self.assertAlmostEqual(opacity_at(points, alpha, (400., 300.)), 0., places=5)
    self.assertAlmostEqual(opacity_at(points, alpha, (410., 300.)), 0., places=5)

  def test_gradient_breaks_are_not_interpolated_across(self):
    stops = (237., 319., 441.)
    points, _ = ribbon_mesh(rectangle(), (0., 0., 1000., 600.), feather_px=30., gradient_y=stops)
    ys = points.reshape(-1, 3, 2)[:, :, 1]
    for stop in stops:
      with self.subTest(stop=stop):
        self.assertFalse(np.any((ys.min(axis=1) < stop - 1e-4) & (ys.max(axis=1) > stop + 1e-4)))

  def test_invalid_and_degenerate_geometry_draws_nothing(self):
    invalid = ([], [[0., 0.]], np.zeros((3, 2)), np.zeros((4, 3)), np.zeros((4, 2)),
               np.full((4, 2), np.nan), np.full((4, 2), np.inf), rectangle(400., 400.))
    for points in invalid:
      with self.subTest(points=points):
        mesh, alpha = ribbon_mesh(points, (0., 0., 1000., 600.), feather_px=30.)
        self.assertEqual(mesh.shape, (0, 2))
        self.assertEqual(alpha.shape, (0,))
    for rect in ((0., 0., 0., 600.), (0., 0., 1000., -1.), (np.nan, 0., 1000., 600.)):
      with self.subTest(rect=rect):
        mesh, _ = ribbon_mesh(rectangle(), rect)
        self.assertEqual(mesh.shape, (0, 2))

  def test_nominal_stroke_reference_tracks_projection_not_model_confidence(self):
    # X is forward, Y is lateral and Z is down. A 5 cm nominal stroke at the
    # bottom of this view projects to (600-200) * .05 / 1.25 = 16 pixels.
    transform = np.array([[500., -1000., 0.], [200., 0., 1000.], [1., 0., 0.]])
    rect = (0., 0., 1000., 600.)
    self.assertAlmostEqual(nominal_lane_width(transform, rect, 1.25, .025), 16., places=6)
    # Changing focal length changes which ground point meets the screen bottom,
    # but does not make the reference pulse with zoom or painted-line width.
    zoomed = transform.copy()
    zoomed[0, 1] *= 2
    zoomed[1, 2] *= 2
    self.assertAlmostEqual(nominal_lane_width(zoomed, rect, 1.25, .025), 16., places=6)
    scaled = transform.copy()
    scaled[:2] *= 2
    self.assertAlmostEqual(nominal_lane_width(scaled, (0., 0., 2000., 1200.), 1.25, .025), 32., places=6)
    translated = transform.copy()
    translated[0] += 100. * transform[2]
    translated[1] += 80. * transform[2]
    self.assertAlmostEqual(nominal_lane_width(translated, (100., 80., 1000., 600.), 1.25, .025), 16., places=6)
    self.assertAlmostEqual(nominal_lane_width(transform, (100., 80., 1000., 600.), 1.25, .025, (100., 80.)), 16., places=6)

  def test_unprojectable_reference_has_a_finite_scaled_fallback(self):
    for matrix in (np.zeros((3, 3)), np.full((3, 3), np.nan)):
      with self.subTest(matrix=matrix):
        value = nominal_lane_width(matrix, (0., 0., 1000., 600.), 1.25, .025)
        self.assertTrue(np.isfinite(value))
        self.assertGreater(value, 4.)
        self.assertAlmostEqual(value, 18. * 600. / 1080., places=6)

  def test_native_core_partition_preserves_area_and_disjoint_coverage(self):
    ribbons = (rectangle(), rectangle(-200., 1200.),
               np.array([[200., 550.], [300., 380.], [220., 100.], [600., 100.], [750., 380.], [800., 550.]]))
    for original in ribbons:
      with self.subTest(original=original):
        points, _ = ribbon_mesh(original, (0., 0., 1000., 600.), feather_px=30., gradient_y=(237., 441.))
        cores, fringe, fringe_alpha = ribbon_parts(original, (0., 0., 1000., 600.), feather_px=30., gradient_y=(237., 441.))
        self.assertTrue(cores)
        self.assertEqual(len(fringe), len(fringe_alpha))
        self.assertAlmostEqual(sum(polygon_area(p) for p in cores) + mesh_area(fringe), mesh_area(points), delta=.15)
        # Off-grid samples avoid shared edges. The core and remaining feather
        # must neither overlap (double blending) nor leave holes in the ribbon.
        for y in np.linspace(101.373, 549.373, 17):
          for x in np.linspace(1.127, 999.127, 19):
            position = (x, y)
            original_count = np.count_nonzero(np.all(triangle_weights(points, position) > 1e-6, axis=1))
            fringe_count = np.count_nonzero(np.all(triangle_weights(fringe, position) > 1e-6, axis=1))
            core_count = sum(polygon_contains(p, position) for p in cores)
            self.assertLessEqual(original_count, 1)
            self.assertEqual(core_count + fringe_count, original_count)


if __name__ == '__main__':
  unittest.main()
