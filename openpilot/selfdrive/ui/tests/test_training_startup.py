"""Render real onboarding assets and follow its callbacks into the driving UI."""

import os
from pathlib import Path
import subprocess
import sys

import pytest


@pytest.mark.parametrize('big', [False, True], ids=['mici', 'tici'])
@pytest.mark.parametrize('upgrade', [False, True], ids=['fresh', 'upgrade'])
def test_training_startup(big, upgrade):
  root = Path(__file__).resolve().parents[4]
  env = dict(os.environ, RAYLIB_BACKEND='headless', BIG=str(int(big)), SCALE='1')
  env['PYTHONPATH'] = str(root) + os.pathsep + env.get('PYTHONPATH', '')
  result = subprocess.run([sys.executable, str(Path(__file__).resolve()), str(int(upgrade))],
                          cwd=root, env=env, text=True, capture_output=True, timeout=30)
  assert result.returncode == 0, result.stdout + result.stderr
  assert 'training completed and onroad rendered' in result.stdout


def run_training_walkthrough(upgrade):
  import time
  from unittest.mock import patch

  from openpilot.common.swaglog import cloudlog
  cloudlog.handlers.clear()
  from openpilot.common.prefix import OpenpilotPrefix

  with OpenpilotPrefix(), patch('openpilot.system.ui.lib.wifi_manager.open_dbus_connection_threading',
                               side_effect=OSError('No system network service in the UI test')):
    from openpilot.cereal import messaging
    from openpilot.common.version import terms_version, training_version
    from openpilot.selfdrive.ui.ui import gui_app, MainLayout, MiciMainLayout, ui_state
    from openpilot.selfdrive.ui.layouts.main import MainState
    from openpilot.selfdrive.ui.mici.layouts.onboarding import TrainingGuideDMTutorial, TrainingGuideRecordFront

    gui_app.init_window('Training startup regression')
    if upgrade:
      ui_state.params.put('HasAcceptedTerms', terms_version, block=True)
      ui_state.params.put('CompletedTrainingVersion', '0.2.0', block=True)
    # Retraining may appear after ignition, while training still blocks onroad.
    ui_state.ignition = upgrade
    ui_state.started = False
    # Fresh installs must also exercise the actual terms acceptance callback.
    ui_state.params.put_bool('RecordFront', upgrade, block=True)
    layout = MainLayout() if gui_app.big_ui() else MiciMainLayout()
    onboarding = layout._onboarding_window
    assert not onboarding.completed
    assert gui_app.get_active_widget() is onboarding
    frames = gui_app.render()

    def render_until(predicate):
      deadline = time.monotonic() + 8
      while not predicate():
        assert time.monotonic() < deadline, [type(w).__name__ for w in gui_app._nav_stack]
        next(frames)

    def confirm(button):
      button._click_callback()
      next(frames)
      dialog = gui_app.get_active_widget()
      dialog._on_confirm()
      render_until(lambda: not gui_app.widget_in_stack(dialog))

    try:
      next(frames)
      if not upgrade:
        if gui_app.big_ui():
          onboarding._terms._accept_btn._click_callback()
        else:
          confirm(onboarding._terms._accept_button)
        assert ui_state.params.get('HasAcceptedTerms') == terms_version
        assert onboarding._accepted_terms
        assert not onboarding.completed
        next(frames)

      guide = onboarding._training_guide
      if gui_app.big_ui():
        for index, step in enumerate(guide._steps):
          assert guide._step == index
          print(f'rendering training page {index}', flush=True)
          next(frames)  # Includes distracted-driving photo and its speed/alert overlay.
          # Both upload decisions are covered across fresh and upgrade cases.
          control = 0 if index == 9 and upgrade else -1
          step._controls[control][0]._click_callback()
      else:
        assert len(guide._steps) == (4 if upgrade else 7)
        for index, step in enumerate(guide._steps):
          print(f'rendering training page {index}: {type(step).__name__}', flush=True)
          next(frames)
          if isinstance(step, TrainingGuideDMTutorial):
            # The real camera-starting page is rendered. No cabin stream is
            # available in this process; invoke the button's navigation callback.
            step._good_button._click_callback()
          elif isinstance(step, TrainingGuideRecordFront):
            confirm(step._accept_button)
          else:
            step._scroller.items[-1]._click_callback()

      render_until(lambda: gui_app.get_active_widget() is layout)
      assert not gui_app.widget_in_stack(onboarding)
      assert onboarding.completed
      assert ui_state.params.get('CompletedTrainingVersion') == training_version
      assert ui_state.params.get('HasAcceptedTerms') == terms_version
      if gui_app.big_ui() or not upgrade:
        assert ui_state.params.get_bool('RecordFront') == (not upgrade)
      next(frames)  # Render home after onboarding closes, before ignition.

      msgs = {name: messaging.new_message(name, valid=True) for name in ('deviceState', 'carState')}
      msgs['pandaStates'] = messaging.new_message('pandaStates', 1, valid=True)
      msgs['pandaStates'].pandaStates[0].pandaType = 'uno'
      msgs['pandaStates'].pandaStates[0].ignitionLine = True
      msgs['deviceState'].deviceState.started = True
      msgs['carState'].carState.standstill = True
      now = time.monotonic()
      ui_state.sm.update_msgs(now, [msg.as_reader() for msg in msgs.values()])
      ui_state._update_state()
      assert ui_state.started and ui_state.ignition
      next(frames)
      if gui_app.big_ui():
        assert layout._current_mode == MainState.ONROAD
      else:
        render_until(lambda: layout._onroad_time_delay is None)
        render_until(lambda: abs(layout._car_onroad_layout.rect.x) < 1)
      next(frames)
      assert gui_app.get_active_widget() is layout
      assert layout.enabled
      print('training completed and onroad rendered', flush=True)
    finally:
      frames.close()
      gui_app.close()


if __name__ == '__main__':
  run_training_walkthrough(bool(int(sys.argv[1])))
