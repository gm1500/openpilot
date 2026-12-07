"""Compare the optimized camera fades with Raylib's software rectangle on the same RGBA pixels."""
import math
import sys
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock

import numpy as np
import pytest
import raylib_nb as rl

from openpilot.system.ui.lib import overlay


@pytest.fixture
def hood_raster():
  suffix = '.dylib' if sys.platform == 'darwin' else '.so'
  if not Path(overlay.__file__).with_name(f'liboverlay_raster{suffix}').exists():
    pytest.skip('Build the UI native overlay library before running raster tests')
  function = overlay._fade_raster('hood_fade')
  assert function is not None, 'Rebuild the UI native overlay library with hood_fade'
  return function


@pytest.mark.parametrize(('scale', 'viewport'), [
  (1., (30, 30, 2100, 1020)),
  (.5, (330, 30, 1800, 1020)),   # sidebar open, gradient begins at half a physical pixel
  (.73, (30, 30, 2100, 1020)),   # the rounded scissor cuts off a column of the gradient
  (1., (-13, -5, 285, 128)),     # partially outside the top-left of the framebuffer
  (.5, (1951, 921, 281, 200)),   # partially outside the bottom-right
])
@pytest.mark.parametrize('header', [False, True])
def test_native_fade_matches_raylib_and_respects_camera_clip(monkeypatch, hood_raster, scale, viewport, header):
  width, height = round(2160 * scale), round(1080 * scale)
  # Translucent RGBA also checks source-over in the fourth channel.
  original = np.random.default_rng(42).integers(0, 256, (height, width, 4), dtype=np.uint8)
  expected = original.copy()
  left, top, view_width, view_height = viewport
  fade_height = 300 if header else round(view_height / 4)
  fade_y = top if header else top + view_height - fade_height
  x, y = left * scale, fade_y * scale
  start, end = (rl.Color(0, 0, 0, 114), rl.BLANK) if header else (rl.BLANK, rl.Color(0, 0, 0, 232))
  rl.cpu.target(expected, width, height, expected.strides[0])
  try:
    rl.cpu.rect(x, y, (left + view_width) * scale, (fade_y + fade_height) * scale, start, start, end, end)
  finally:
    if rl.is_window_ready():
      rl.cpu.target_raylib()
  # Raylib's GUI scissor truncates its scaled origin and rounds its size up.
  x0, y0 = int(left * scale), int(top * scale)
  x1, y1 = x0 + math.ceil(view_width * scale), y0 + math.ceil(view_height * scale)
  region = np.s_[max(0, y0):min(height, y1), max(0, x0):min(width, x1)]
  clipped = original.copy()
  clipped[region] = expected[region]

  framebuffer = original[::-1].copy()  # raylib's framebuffer is stored bottom-up
  monkeypatch.setattr(overlay, 'gui_app', SimpleNamespace(scale=scale))
  monkeypatch.setattr(rl.cpu, 'target_raylib', lambda: None)
  monkeypatch.setattr(rl.cpu, 'screen', lambda: framebuffer)
  monkeypatch.setattr(rl, 'draw_rectangle_gradient_v', Mock(side_effect=AssertionError('unexpected fallback')))
  if header:
    overlay.draw_header_fade(rl.Rectangle(*viewport), fade_height)
  else:
    overlay.draw_hood_fade(rl.Rectangle(*viewport))
  np.testing.assert_array_equal(framebuffer[::-1], clipped)


@pytest.mark.parametrize('software', [True, False])
@pytest.mark.parametrize('header', [False, True])
def test_unavailable_blend_uses_original_gradient(monkeypatch, software, header):
  monkeypatch.setattr(rl.cpu, 'software', software)
  loader = Mock(return_value=None)
  monkeypatch.setattr(overlay, '_fade_raster', loader)
  gradient = Mock()
  monkeypatch.setattr(rl, 'draw_rectangle_gradient_v', gradient)
  rect = rl.Rectangle(330, 30, 1800, 1020)
  if header:
    overlay.draw_header_fade(rect, 300)
  else:
    overlay.draw_hood_fade(rect)
  assert loader.call_count == int(software)
  gradient.assert_called_once()
  x, y, w, h, top, bottom = gradient.call_args.args
  assert (x, y, w, h) == ((330, 30, 1800, 300) if header else (330, 795, 1800, 255))
  assert (top.a, bottom.a) == ((114, 0) if header else (0, 232))


def test_invalid_native_stride_or_geometry_leaves_buffer_untouched(hood_raster):
  image = np.full((8, 16, 4), 89, dtype=np.uint8)
  for stride, width, alpha in ((63, 16., 232), (64, float('nan'), 232), (64, 16., 256)):
    assert hood_raster(image.ctypes.data, 16, 8, stride, 0., 0., width, 8., alpha) != 0
    assert (image == 89).all()
