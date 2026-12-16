"""Native Sentry light-profile contracts without application services or a window."""
import ctypes
import importlib.util
import sys
import types
from pathlib import Path
from unittest.mock import Mock, patch

import numpy as np
import pytest


LIB_PATH = Path(__file__).parents[3] / 'system/ui/lib'


@pytest.fixture(scope='module')
def raster():
  suffix = '.dylib' if sys.platform == 'darwin' else '.so'
  library_path = LIB_PATH / f'libsentry_eye_raster{suffix}'
  if not library_path.exists():
    pytest.skip('Build the UI native Sentry eye library before running raster tests')
  library = ctypes.CDLL(library_path)
  library.sentry_eye_raster_abi_version.argtypes = []
  library.sentry_eye_raster_abi_version.restype = ctypes.c_int
  assert library.sentry_eye_raster_abi_version() == 1
  function = library.sentry_eye_raster
  function.argtypes = [ctypes.c_void_p, ctypes.c_int, ctypes.c_int, ctypes.c_int64] + [ctypes.c_float] * 12
  function.restype = ctypes.c_int
  return function


def image():
  pixels = np.zeros((512, 512, 4), dtype=np.uint8)
  pixels[..., 3] = 255
  return pixels


def draw(raster, pixels, *, clip=(0., 0., 512., 512.), global_scale=1., center=(256.5, 256.5),
         scale=2., fade=1., glow=0., gyro_radius=0., gyro_alpha=0., stride=None):
  return raster(pixels.ctypes.data, pixels.shape[1], pixels.shape[0], pixels.strides[0] if stride is None else stride,
                *clip, global_scale, *center, scale, fade, glow, gyro_radius, gyro_alpha)


def test_center_and_quiet_body_keep_original_colors(raster):
  pixels = image()
  assert draw(raster, pixels) == 0
  np.testing.assert_array_equal(pixels[256, 256], (255, 190, 130, 255))
  np.testing.assert_array_equal(pixels[256, 333], (18, 5, 5, 255))
  assert pixels[256, 400, 0] > 0  # Base red halo outside the lens.
  np.testing.assert_array_equal(pixels[256, 450], (0, 0, 0, 255))


def test_smooth_bloom_declines_without_old_four_pixel_level_jumps(raster):
  quiet, loud = image(), image()
  assert draw(raster, quiet) == draw(raster, loud, glow=1.) == 0
  difference = loud[256, :, 0].astype(int) - quiet[256, :, 0].astype(int)
  band = loud[256, 350:440, 0].astype(int)  # Outside rim, before halo end.
  assert np.all(np.diff(band) <= 0)
  assert np.max(np.abs(np.diff(band))) <= 4
  assert difference[350] > difference[380] > difference[420] > 0
  assert difference[445] == 0


def test_gyro_halo_extends_beyond_base_and_fades_cleanly(raster):
  quiet, active, hidden = image(), image(), image()
  assert draw(raster, quiet) == draw(raster, active, gyro_radius=240., gyro_alpha=225.) == 0
  assert quiet[256, 470, 0] == 0
  assert active[256, 470, 0] > 0
  assert draw(raster, hidden, fade=0.) == 0
  np.testing.assert_array_equal(hidden, image())


def test_original_blank_endpoint_gradients_keep_quadratic_effective_brightness(raster):
  pixels = image()
  assert draw(raster, pixels) == 0
  # Raylib interpolates straight RGB and alpha, both falling toward BLANK.
  for radius in (100, 120, 150, 175):
    expected = 130. * (110. / 255.) * (1. - radius / 190.) ** 2
    assert int(pixels[256, 256 + radius, 0]) == pytest.approx(expected, abs=1.)


def test_complete_profile_is_radially_symmetric(raster):
  pixels = image()
  assert draw(raster, pixels, glow=.8, gyro_radius=240., gyro_alpha=180.) == 0
  for radius in (0, 20, 50, 75, 87, 100, 130, 175, 220):
    np.testing.assert_array_equal(pixels[256, 256 + radius], pixels[256 + radius, 256])
    np.testing.assert_array_equal(pixels[256, 256 + radius], pixels[256, 256 - radius])


def test_clip_nonzero_origin_and_offscreen_bounds_are_respected(raster):
  pixels = image()
  before = pixels.copy()
  assert draw(raster, pixels, clip=(30., 40., 100., 110.), center=(50., 60.)) == 0
  np.testing.assert_array_equal(pixels[:40], before[:40])
  np.testing.assert_array_equal(pixels[150:], before[150:])
  np.testing.assert_array_equal(pixels[:, :30], before[:, :30])
  np.testing.assert_array_equal(pixels[:, 130:], before[:, 130:])
  assert np.any(pixels[40:150, 30:130, 0] > 0)


def test_negative_padded_stride_matches_positive_and_preserves_padding(raster):
  expected = image()
  backing = np.full((512, 519, 4), 123, dtype=np.uint8)
  actual = backing[::-1, :512]
  actual[:] = image()
  assert draw(raster, expected, glow=.6, gyro_radius=230., gyro_alpha=150.) == 0
  assert draw(raster, actual, glow=.6, gyro_radius=230., gyro_alpha=150.) == 0
  np.testing.assert_array_equal(actual, expected)
  assert np.all(backing[:, 512:] == 123)


def test_global_scale_matches_equivalent_physical_coordinates(raster):
  physical, logical = image(), image()
  assert draw(raster, physical, scale=1., glow=.7, gyro_radius=120., gyro_alpha=170.) == 0
  assert draw(raster, logical, clip=(0., 0., 1024., 1024.), global_scale=.5, center=(513., 513.),
              scale=2., glow=.7, gyro_radius=240., gyro_alpha=170.) == 0
  np.testing.assert_array_equal(logical, physical)


@pytest.mark.parametrize('kwargs', [
  {'fade': np.nan}, {'glow': np.inf}, {'fade': -1.}, {'glow': 1.01}, {'scale': 0.},
  {'scale': 1e-40}, {'global_scale': 1e-40}, {'gyro_alpha': 256.}, {'gyro_radius': -1.},
  {'clip': (0., 0., -1., 100.)}, {'center': (1e10, 0.)}, {'stride': 512 * 4 - 4}, {'stride': 2049},
])
def test_invalid_inputs_do_not_touch_framebuffer(raster, kwargs):
  pixels = image()
  assert draw(raster, pixels, **kwargs) == -1
  np.testing.assert_array_equal(pixels, image())


def loader_module():
  modules = {}
  for name, values in {
    'raylib_nb': {},
    'openpilot.common.swaglog': {'cloudlog': types.SimpleNamespace(warning=Mock())},
    'openpilot.system.ui.lib.application': {'gui_app': types.SimpleNamespace(_scale=1.)},
  }.items():
    modules[name] = types.ModuleType(name)
    vars(modules[name]).update(values)
  spec = importlib.util.spec_from_file_location('_sentry_glow_loader_test', LIB_PATH / 'sentry_glow.py')
  module = importlib.util.module_from_spec(spec)
  with patch.dict(sys.modules, modules):
    spec.loader.exec_module(module)
  return module


@pytest.mark.parametrize('version', [None, 2])
def test_missing_or_wrong_abi_falls_back_without_calling_native(version):
  module = loader_module()
  library = types.SimpleNamespace(sentry_eye_raster=Mock())
  if version is not None:
    library.sentry_eye_raster_abi_version = Mock(return_value=version)
  with patch.object(ctypes, 'CDLL', return_value=library):
    assert module.draw_sentry_eye(None, None, 4., 1., 1., 500., 200.) is False
  library.sentry_eye_raster.assert_not_called()


def test_current_loader_uses_documented_abi():
  module = loader_module()
  library = types.SimpleNamespace(sentry_eye_raster_abi_version=Mock(return_value=1), sentry_eye_raster=Mock())
  with patch.object(ctypes, 'CDLL', return_value=library):
    assert module._raster() is library.sentry_eye_raster
  assert library.sentry_eye_raster.argtypes[4:] == [ctypes.c_float] * 12
  assert library.sentry_eye_raster.restype is ctypes.c_int
