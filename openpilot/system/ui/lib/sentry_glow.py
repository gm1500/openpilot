"""Single-pass native rendering of the Sentry eye's concentric light layers."""
import ctypes
import functools
import sys
from pathlib import Path

import numpy as np
import raylib_nb as rl

from openpilot.common.swaglog import cloudlog
from openpilot.system.ui.lib.application import gui_app


@functools.lru_cache(maxsize=1)
def _raster():
  suffix = '.dylib' if sys.platform == 'darwin' else '.so'
  try:
    library = ctypes.CDLL(Path(__file__).with_name(f'libsentry_eye_raster{suffix}'))
    version = library.sentry_eye_raster_abi_version
    version.argtypes, version.restype = [], ctypes.c_int
    if version() != 1:
      raise OSError('Unsupported Sentry eye rasterizer ABI')
    raster = library.sentry_eye_raster
  except (OSError, AttributeError):
    cloudlog.warning('Native Sentry eye renderer unavailable; using original drawing')
    return None
  raster.argtypes = [ctypes.c_void_p, ctypes.c_int, ctypes.c_int, ctypes.c_int64] + [ctypes.c_float] * 12
  raster.restype = ctypes.c_int
  return raster


def draw_sentry_eye(rect, center, scale, fade, glow, gyro_radius, gyro_alpha):
  """Return False only when the native helper is unavailable before a rebuild.

  Coordinates and radii are logical screen pixels; gyro_alpha uses the original
  0..255 opacity. Global screen scale is independent of the eye's design scale.
  A malformed frame is skipped by the native entry point.
  """
  raster = _raster()
  if raster is None:
    return False
  rl.cpu.target_raylib()
  screen = rl.cpu.screen()[::-1]
  if screen.ndim != 3 or screen.shape[2] != 4 or screen.dtype != np.uint8 or screen.strides[1:] != (4, 1):
    raise ValueError('Unexpected raylib framebuffer layout')
  raster(screen.ctypes.data, screen.shape[1], screen.shape[0], screen.strides[0],
         rect.x, rect.y, rect.width, rect.height, gui_app._scale,
         center.x, center.y, scale, fade, glow, gyro_radius, gyro_alpha)
  return True
