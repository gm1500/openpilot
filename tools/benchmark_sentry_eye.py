#!/usr/bin/env python3
"""Compare two Sentry eye renderers using real headless raylib CPU drawing.

Example from the repository root (with its Python dependencies installed):
  RAYLIB_BACKEND=headless python tools/benchmark_sentry_eye.py \
    --baseline-ref 456eec7 --output /tmp/sentry-eye-benchmark --images

Build the UI native libraries first. Timings include black canvas clearing,
Python animation/state updates and all eye drawing. They exclude presentation,
IPC, cameras and recording. Desktop results do not establish device timings.
"""
import argparse
import hashlib
import json
import logging
import math
import os
from pathlib import Path
import platform
import statistics
import subprocess
import sys
import time
import types

os.environ.setdefault('RAYLIB_BACKEND', 'headless')
os.environ.setdefault('SCALE', '1')
logging.disable(logging.CRITICAL)

import numpy as np
import raylib_nb as rl

from openpilot.system.ui.lib.application import gui_app


REPO = Path(__file__).resolve().parents[1]
EYE_RELATIVE = 'openpilot/selfdrive/ui/layouts/sentry_eye.py'
SCENARIOS = ('quiet', 'tracking', 'sound', 'gyro', 'mixed', 'fadeout')


def load_source(name, source, filename):
  module = types.ModuleType(name)
  module.__file__ = str(filename)
  sys.modules[name] = module
  exec(compile(source, str(filename), 'exec'), module.__dict__)
  return module


def load_renderers(baseline_ref):
  before = subprocess.check_output(['git', 'show', f'{baseline_ref}:{EYE_RELATIVE}'], cwd=REPO, text=True)
  after = (REPO / EYE_RELATIVE).read_text()
  modules = {'before': load_source('sentry_benchmark_before', before, f'{baseline_ref}/{EYE_RELATIVE}'),
             'after': load_source('sentry_benchmark_after', after, REPO / EYE_RELATIVE)}
  native_draw = getattr(modules['after'], 'draw_sentry_eye', None)
  if native_draw is None:
    raise RuntimeError('Current renderer does not use the native Sentry eye helper')

  def require_native(*args):
    if native_draw(*args) is not True:
      raise RuntimeError('Native Sentry eye library unavailable; build the UI libraries before benchmarking')
    return True

  modules['after'].draw_sentry_eye = require_native
  hashes = {'before': hashlib.sha256(before.encode()).hexdigest(), 'after': hashlib.sha256(after.encode()).hexdigest()}
  return modules, hashes


def setup(module, clock):
  state = types.SimpleNamespace(motion=False, motionX=.5, motionY=.5, motionCamera=2,
                                recordUntilMonoTime=int(1000e9), soundLevel=0., gyroActive=False)
  device = types.SimpleNamespace(sentry_eye_visible=True, sentry_motion_until=1000.)
  module.ui_state = types.SimpleNamespace(sm={'sentryState': state})
  module.device = device
  module.time = types.SimpleNamespace(monotonic=lambda: clock[0])
  return module.SentryEye(), state, device


def apply_inputs(state, device, scenario, index, now):
  state.motion = scenario in ('tracking', 'mixed')
  state.motionX = .5 + .45 * math.sin(index * .023)
  state.motionY = .5 + .35 * math.cos(index * .017)
  if scenario in ('sound', 'fadeout'):
    state.soundLevel = 1.
  elif scenario == 'mixed':
    state.soundLevel = .65 + .35 * math.sin(index * .035)
  else:
    state.soundLevel = 0.
  state.gyroActive = scenario in ('gyro', 'mixed')
  device.sentry_motion_until = now + (.5 * (1. - (index % 10) / 10.) if scenario == 'fadeout' else 100.)


def statistics_ms(samples):
  return {'median_ms': statistics.median(samples), 'p95_ms': float(np.percentile(samples, 95)),
          'mean_ms': statistics.mean(samples), 'min_ms': min(samples)}


def save_comparison(pictures, scenario, scale, output):
  from PIL import Image, ImageDraw

  height, width = pictures['before'].shape[:2]
  canvas = Image.new('RGB', (width * 2, height + 40))
  labels = ImageDraw.Draw(canvas)
  for column, name in enumerate(('before', 'after')):
    canvas.paste(Image.fromarray(pictures[name]).convert('RGB'), (column * width, 40))
    labels.text((column * width + 12, 10), f'{name}: {scenario}, scale {scale}', fill='white')
  filename = output / f'{scenario}_scale{scale}.png'
  canvas.save(filename)
  return str(filename)


def run_case(modules, scenario, scale, warmup, frames, output, images):
  width, height = int(2160 * scale), int(1080 * scale)
  width += width % 2
  height += height % 2
  gui_app._scale = scale
  clock = [100.]
  states = {name: setup(module, clock) for name, module in modules.items()}
  rect = rl.Rectangle(0, 0, 2160, 1080)
  timings = {name: [] for name in modules}
  first_render = {}
  pictures = {}
  rl.init_window(width, height, 'Sentry eye paired CPU benchmark')
  rl.set_target_fps(0)
  try:
    rl.begin_drawing()
    rl.rl_push_matrix()
    rl.rl_scalef(scale, scale, 1.)
    for index in range(warmup + frames):
      clock[0] = 100. + index / 20.
      for _, state, device in states.values():
        apply_inputs(state, device, scenario, index, clock[0])
      order = list(states)
      if index % 2:
        order.reverse()
      for name in order:
        eye = states[name][0]
        begin = time.perf_counter_ns()
        eye._render(rect)
        duration = (time.perf_counter_ns() - begin) / 1e6
        if index == 0:
          first_render[name] = duration
        if index >= warmup:
          timings[name].append(duration)
        if images and index == warmup + frames // 2:
          pictures[name] = rl.cpu.screen()[::-1].copy()
    rl.rl_pop_matrix()
    rl.end_drawing()
  finally:
    rl.close_window()
  before = statistics_ms(timings['before'])
  after = statistics_ms(timings['after'])
  deltas = np.array(timings['after']) - np.array(timings['before'])
  result = {'scenario': scenario, 'scale': scale, 'physical_resolution': [width, height],
            'warmup_frames': warmup, 'measured_frames': frames, 'first_render_ms': first_render,
            'before': before, 'after': after, 'paired_delta_median_ms': float(np.median(deltas)),
            'median_reduction_percent': 100 * (1. - after['median_ms'] / before['median_ms'])}
  if pictures:
    result['comparison_image'] = save_comparison(pictures, scenario, scale, output)
  return result


def main():
  parser = argparse.ArgumentParser(description=__doc__)
  parser.add_argument('--baseline-ref', required=True, help='Local Git ref containing the previous eye renderer')
  parser.add_argument('--output', type=Path, required=True)
  parser.add_argument('--native-build-description', default='Prebuilt library; compiler flags were not supplied')
  parser.add_argument('--images', action='store_true', help='Save before/after frames as PNGs (requires Pillow)')
  parser.add_argument('--frames', type=int, default=240)
  parser.add_argument('--warmup', type=int, default=60)
  parser.add_argument('--scales', type=float, nargs='+', default=[1., .5])
  parser.add_argument('--scenarios', choices=SCENARIOS, nargs='+', default=list(SCENARIOS))
  args = parser.parse_args()
  if args.frames < 1 or args.warmup < 1 or any(not math.isfinite(s) or not 0. < s <= 2. for s in args.scales):
    parser.error('frames/warmup must be positive; scales must be finite and in (0, 2]')
  args.output.mkdir(parents=True, exist_ok=True)
  rl.set_trace_log_level(rl.TraceLogLevel.LOG_WARNING)
  modules, hashes = load_renderers(args.baseline_ref)
  results = []
  native_directory = REPO / 'openpilot/system/ui/lib'
  native_library = native_directory / ('libsentry_eye_raster.dylib' if sys.platform == 'darwin' else 'libsentry_eye_raster.so')
  native_sources = ('sentry_eye_raster.cc', 'sentry_glow.py')
  if not native_library.is_file():
    raise RuntimeError(f'Native library is missing: {native_library}; build the UI libraries first')
  report = {'scope': __doc__, 'machine': platform.machine(), 'platform': platform.platform(),
            'python_version': platform.python_version(), 'baseline_ref': args.baseline_ref,
            'current_commit': subprocess.check_output(['git', 'rev-parse', 'HEAD'], cwd=REPO, text=True).strip(),
            'source_sha256': hashes,
            'native_source_sha256': {name: hashlib.sha256((native_directory / name).read_bytes()).hexdigest() for name in native_sources},
            'native_library_sha256': hashlib.sha256(native_library.read_bytes()).hexdigest(),
            'native_build_description': args.native_build_description,
            'first_render_note': 'Only the first case includes process-cold library/cache initialization.',
            'cases': results}
  for scale in args.scales:
    for scenario in args.scenarios:
      result = run_case(modules, scenario, scale, args.warmup, args.frames, args.output, args.images)
      results.append(result)
      print(json.dumps(result), flush=True)
      (args.output / 'benchmark.json').write_text(json.dumps(report, indent=2))


if __name__ == '__main__':
  main()
