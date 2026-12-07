"""Native pixel parity between the straight-edge shortcut and full rounded outlines."""
import itertools
import math
import os
from pathlib import Path
import subprocess
import sys
from types import SimpleNamespace as NS
from unittest.mock import patch

import numpy as np
import pytest
import raylib_nb as rl

from openpilot.selfdrive.ui.onroad import border_indicators as border
from openpilot.selfdrive.ui.tests.helpers import FakeSM


@pytest.mark.parametrize('scale', [1., .5, .73])
def test_warning_border_matches_full_outline(scale):
  root = Path(__file__).resolve().parents[4]
  result = subprocess.run([sys.executable, str(Path(__file__).resolve()), str(scale)], cwd=root,
                          env=dict(os.environ, RAYLIB_BACKEND='headless', PYTHONPATH=str(root) + os.pathsep + os.environ.get('PYTHONPATH', '')),
                          capture_output=True, text=True, timeout=60)
  assert result.returncode == 0, result.stdout + result.stderr
  assert '256 pixel-identical cases' in result.stdout


def check_raster(scale):
  car = NS(brakePressed=False, leftBlindspot=False, rightBlindspot=False, leftBlinker=False, rightBlinker=False)
  sm = FakeSM(carState=car, carControl=NS(longActive=False), carOutput=NS(actuatorsOutput=NS(brake=0.)))
  rl.set_trace_log_level(rl.TraceLogLevel.LOG_ERROR)
  rl.init_window(round(2160 * scale), round(1080 * scale), 'Warning border parity')
  rl.set_target_fps(0)
  raw_scissor = rl.begin_scissor_mode
  cases = 0
  try:
    rl.begin_drawing()
    rl.rl_push_matrix()
    rl.rl_scalef(scale, scale, 1.)
    screen = rl.cpu.screen()
    background = np.random.default_rng(42).integers(0, 256, screen.shape, dtype=np.uint8)
    # Apply the same scaled scissor as GuiApplication, including fractional rows.
    with patch.object(rl, 'begin_scissor_mode', lambda x, y, w, h: raw_scissor(
      int(x * scale), int(y * scale), math.ceil(w * scale), math.ceil(h * scale))):
      for view in ((0, 0, 2160, 1080), (300, 0, 1860, 1080), (13, 7, 997, 601), (0, 0, 300, 200)):
        rect = rl.Rectangle(*view)
        outline = rl.Rectangle(view[0] + 30, view[1] + 30, view[2] - 60, view[3] - 60)

        def full_outline(_edge, tint, outline=outline):
          # Oracle: the previous renderer tessellated the complete outline in
          # every scissor, including all the straight-edge fade slices.
          rl.draw_rectangle_rounded_lines_ex(outline, .12, 10, 30, tint)

        for flags in itertools.product((False, True), repeat=5):
          car.brakePressed, car.leftBlindspot, car.rightBlindspot, car.leftBlinker, car.rightBlinker = flags
          for now in (100., 100.25):
            for service in sm.services:
              sm.recv_time[service] = now
              sm.logMonoTime[service] = round(now * 1e9)
            screen[:] = background
            with patch.object(rl, 'draw_rectangle_rec', full_outline):
              border.draw_border_indicators(rect, outline, .12, sm, 1, now)
            expected = screen.copy()
            screen[:] = background
            border.draw_border_indicators(rect, outline, .12, sm, 1, now)
            np.testing.assert_array_equal(screen, expected, err_msg=f'{scale=}, {view=}, {flags=}, {now=}')
            cases += 1
    rl.rl_pop_matrix()
    rl.end_drawing()
  finally:
    rl.close_window()
  print(f'{cases} pixel-identical cases')


if __name__ == '__main__':
  check_raster(float(sys.argv[1]))
