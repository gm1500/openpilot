import math
import unittest

from opendbc.car.structs import car
from openpilot.common.pid import PIDController
from openpilot.selfdrive.controls.lib.grade_compensation import GradeCompensation
from openpilot.selfdrive.controls.lib.longcontrol import LongCtrlState
from openpilot.selfdrive.controls.lib.sierra_fixed import SierraFixedLongControl, SierraTargetRelease


class TestSierraFixed(unittest.TestCase):
  def setUp(self):
    self.cp = car.CarParams.new_message()
    self.cp.longitudinalTuning.kiBP = [2.0, 5.0, 10.0, 40.0 / 3.6, 60.0 / 3.6, 25.0]
    self.cp.longitudinalTuning.kiV = [0.2, 0.02, 0.005, 0.05, 0.05, 0.02]
    self.cp.stopAccel = -0.37
    self.cs = car.CarState.new_message(vEgo=33.0, canValid=True, gearShifter='drive')
    self.fixed = SierraFixedLongControl(self.cp)

  def step(self, target=0.0, obs=0.30, *, valid=False, enabled=False, active=True, stop=False,
           epoch=1, retain=False, limits=(-4.0, 2.0)):
    out = self.fixed.update(active, self.cs, target, stop, limits, grade_enabled=enabled, grade_valid=valid,
                            grade_accel=obs, grade_epoch=epoch, grade_retain_on_loss=retain)
    self.assertLessEqual(abs(self.fixed.grade_accel), GradeCompensation.MAX_ACCEL + 1e-12)
    if self.fixed.long_control_state == LongCtrlState.pid:
      pid = self.fixed.pid
      self.assertEqual(pid.p, 0.0)
      self.assertAlmostEqual(out, min(limits[1], max(limits[0], pid.p + pid.i + pid.d + pid.f)))
      self.assertEqual(out, pid.control)
    self.assertEqual(out, self.fixed.last_output_accel)
    return out

  def settle(self, n=600, **kwargs):
    for _ in range(n):
      out = self.step(**kwargs)
    return out

  def total(self, **kwargs):
    return self.step(**kwargs) + self.fixed.grade_accel

  def test_release_and_zero_p_at_all_pid_speeds_without_grade(self):
    for kph in (0, 1, 5, 10, 20, 40, 60, 80, 90, 100, 120, 140):
      for enabled, valid in ((False, False), (False, True), (True, False)):
        with self.subTest(kph=kph, enabled=enabled, valid=valid):
          self.fixed = SierraFixedLongControl(self.cp)
          self.cs.vEgo = kph / 3.6
          # Use the serialized Float32 reading for an exactly zero tracking error.
          self.cs.aEgo = 0.7
          self.step(self.cs.aEgo, enabled=enabled, valid=valid)
          self.cs.aEgo = 0.4
          out = self.step(self.cs.aEgo, enabled=enabled, valid=valid)
          self.assertEqual(self.fixed.long_control_state, LongCtrlState.pid)
          self.assertAlmostEqual(self.fixed.pid.target_release, 0.16)
          self.assertAlmostEqual(out, 0.24)
          self.assertEqual(self.fixed.pid.i, 0.0)
          self.assertEqual(self.fixed.grade_accel, 0.0)

  def test_original_ki_schedule_and_one_integral_without_trim_cap(self):
    reference = PIDController(0.0, (self.cp.longitudinalTuning.kiBP, self.cp.longitudinalTuning.kiV), rate=100)
    reference.set_limits(2.0, -4.0)
    for kph in (0, 7.2, 18, 36, 40, 60, 90, 140):
      self.cs.vEgo = kph / 3.6
      self.cs.aEgo = -0.5
      for _ in range(50):
        self.step(0.0)
        reference.update(0.5, speed=self.cs.vEgo, feedforward=0.0)
        self.assertEqual(self.fixed.pid.i, reference.i)
        self.assertEqual(self.fixed.pid.k_i, reference.k_i)
    self.assertGreater(self.fixed.pid.i, 0.06)
    self.assertFalse(hasattr(self.fixed, 'trim'))
    self.assertFalse(hasattr(self.fixed, '_base_i'))
    self.fixed.pid.i = -0.089
    self.cs.aEgo = 0.0
    self.step()
    self.assertEqual(self.fixed.pid.i, -0.089)

  def test_release_cannot_boost_or_reverse_and_resets_for_negative_target(self):
    drive = SierraTargetRelease()
    for target in [0.1, 0.5] + [0.7] * 100:
      self.assertEqual(drive.release(target), 0.0)
    self.assertEqual(drive.release(0.4), 0.16)
    self.assertEqual(drive.release(0.01), 0.01)
    for target in (0.0, -0.2, -1.0):
      self.assertEqual(drive.release(target), 0.0)
      self.assertIsNone(drive._filtered_target)
    self.assertEqual(drive.release(0.01), 0.0)

  def test_negative_targets_keep_original_error_and_feedforward(self):
    self.cs.aEgo = 0.7
    self.step(0.7)
    for target in (0.0, -0.01, -0.1, -0.3, -1.0):
      self.cs.aEgo = target + 0.1
      previous_i = self.fixed.pid.i
      self.step(target)
      self.assertEqual(self.fixed.pid.f, target)
      self.assertAlmostEqual(self.fixed.pid.i, previous_i - 0.00002)
      self.assertEqual(self.fixed.pid.target_release, 0.0)
      self.assertIsNone(self.fixed.drive._filtered_target)

  def test_release_uses_original_error_not_reduced_feedforward(self):
    self.cs.aEgo = 0.7
    self.step(self.cs.aEgo)
    self.fixed.pid.i = 0.1
    self.cs.aEgo = 0.4
    out = self.step(self.cs.aEgo)
    self.assertAlmostEqual(out, 0.34)
    self.assertEqual(self.fixed.pid.i, 0.1)
    self.assertAlmostEqual(self.fixed.pid.f, 0.24)

  def test_release_is_included_before_saturation_antiwindup(self):
    self.cp.longitudinalTuning.kiBP = [0.0]
    self.cp.longitudinalTuning.kiV = [0.5]
    self.fixed = SierraFixedLongControl(self.cp)
    self.cs.aEgo = 0.7
    self.step(0.7, limits=(-0.5, 0.5))
    self.fixed.pid.i = 0.2
    self.cs.aEgo = -0.6
    out = self.step(0.4, limits=(-0.5, 0.5))
    # Raw target + I exceeds the limit, but released feedforward has headroom.
    self.assertAlmostEqual(self.fixed.pid.i, 0.205)
    self.assertAlmostEqual(out, 0.445)

  def test_saturation_prevents_windup_and_allows_immediate_unwind(self):
    self.cp.longitudinalTuning.kiBP = [0.0]
    self.cp.longitudinalTuning.kiV = [0.5]
    for sign in (-1.0, 1.0):
      self.fixed = SierraFixedLongControl(self.cp)
      self.step()
      self.fixed.pid.i = sign * 0.2
      self.cs.aEgo = -sign * 0.6
      for _ in range(100):
        out = self.step(sign * 0.4, limits=(-0.5, 0.5))
        self.assertAlmostEqual(out, sign * 0.5)
        self.assertAlmostEqual(self.fixed.pid.i, sign * 0.2)
      self.cs.aEgo = sign * 1.0
      self.step(sign * 0.4, limits=(-0.5, 0.5))
      self.assertAlmostEqual(self.fixed.pid.i, sign * 0.197)

  def test_fixed_reference_does_not_depend_on_acquisition_observation(self):
    for acquisition in (0.23, 0.48):
      self.fixed = SierraFixedLongControl(self.cp)
      self.settle(obs=acquisition, enabled=True, valid=True)
      self.assertAlmostEqual(self.fixed.grade_accel, acquisition - 0.30)
      self.settle(obs=0.34, enabled=True, valid=True)
      self.assertAlmostEqual(self.fixed.grade_accel, 0.04)
      self.assertEqual(self.fixed.grade_compensation.reference, 0.30)
      self.assertEqual(self.fixed.pid.i, 0.0)

  def test_default_grade_reference_behavior_remains_unchanged(self):
    grade = GradeCompensation(0.01)
    for _ in range(600):
      command = grade.update(enabled=True, available=True, accel=0.48, speed=33, epoch=1)
    self.assertEqual(grade.reference, 0.48)
    self.assertEqual(command.accel, 0.0)
    self.assertIsNone(grade.reference_accel)

  def test_grade_handoff_preserves_total_force_and_does_not_create_second_i(self):
    for sign in (-1.0, 1.0):
      self.fixed = SierraFixedLongControl(self.cp)
      obs = 0.30 + sign * 0.2
      self.settle(obs=obs, enabled=True, valid=True)
      for _ in range(600):
        out = self.total(obs=obs, enabled=True, valid=False, retain=True)
        self.assertAlmostEqual(out, sign * 0.2)
      self.assertAlmostEqual(self.fixed.pid.i, sign * 0.2)
      self.assertAlmostEqual(self.fixed.grade_compensation.integral_credit, sign * 0.2)
      for _ in range(600):
        out = self.total(obs=obs, enabled=True, valid=True)
        self.assertAlmostEqual(out, sign * 0.2)
      self.assertAlmostEqual(self.fixed.pid.i, 0.0)
      self.assertAlmostEqual(self.fixed.grade_compensation.integral_credit, 0.0)

  def test_grade_speed_loss_preserves_force_but_core_remains_active(self):
    self.settle(obs=0.5, enabled=True, valid=True)
    self.cs.vEgo = 60 / 3.6
    self.assertAlmostEqual(self.total(enabled=True, retain=True), 0.2)
    self.assertEqual(self.fixed.grade_accel, 0.0)
    self.assertAlmostEqual(self.fixed.pid.i, 0.2)
    self.cs.aEgo = 0.7
    self.step(0.7, enabled=True, retain=True)
    self.cs.aEgo = 0.4
    self.step(0.4, enabled=True, retain=True)
    self.assertAlmostEqual(self.fixed.pid.f, 0.24)
    self.assertAlmostEqual(self.fixed.pid.i, 0.2)

  def test_epoch_and_invalid_observation_withdraw_grade_before_reacquiring(self):
    for fault in ('epoch', 'observation'):
      with self.subTest(fault=fault):
        self.fixed = SierraFixedLongControl(self.cp)
        self.settle(obs=0.5, enabled=True, valid=True)
        self.settle(enabled=True, retain=True)
        self.assertAlmostEqual(self.fixed.pid.i, 0.2)
        previous = self.fixed.pid.i
        for _ in range(250):
          out = self.total(obs=0.3 if fault == 'epoch' else math.nan, enabled=True, valid=True,
                           retain=True, epoch=2 if fault == 'epoch' else 1)
          self.assertLessEqual(abs(out - previous), 0.001 + 1e-12)
          previous = out
        self.assertAlmostEqual(previous, 0.0)
        self.assertAlmostEqual(self.fixed.grade_compensation.integral_credit, 0.0)
        self.settle(obs=0.34, enabled=True, valid=True, epoch=2)
        self.assertEqual(self.fixed.grade_compensation.reference, 0.30)
        self.assertAlmostEqual(self.fixed.grade_accel, 0.04)
        self.assertAlmostEqual(self.fixed.pid.i, 0.0)

  def test_driver_gates_clear_release_history_before_reenable(self):
    for field, value in (('gasPressed', True), ('brakePressed', True), ('espActive', True),
                         ('vehicleSensorsInvalid', True), ('canValid', False), ('gearShifter', 'reverse')):
      with self.subTest(field=field):
        self.fixed = SierraFixedLongControl(self.cp)
        self.cs.aEgo = 0.7
        self.step(0.7)
        self.cs.aEgo = 0.4
        self.step(0.4)
        self.assertGreater(self.fixed.pid.target_release, 0.0)
        old = getattr(self.cs, field)
        setattr(self.cs, field, value)
        self.step(0.3)
        self.assertFalse(self.fixed.pid.feedback_enabled)
        self.assertEqual(self.fixed.pid.target_release, 0.0)
        self.assertIsNone(self.fixed.drive._filtered_target)
        setattr(self.cs, field, old)
        self.step(0.2)
        self.assertEqual(self.fixed.pid.target_release, 0.0)

  def test_original_stopping_ramp_reset_and_reengagement(self):
    self.settle(obs=0.5, enabled=True, valid=True)
    self.cs.aEgo = 0.7
    self.step(0.7)
    self.cs.aEgo = 0.4
    self.step(0.4)
    out = self.step(stop=True)
    self.assertEqual(self.fixed.long_control_state, LongCtrlState.stopping)
    self.assertAlmostEqual(out, -0.01)
    for _ in range(36):
      out = self.step(stop=True)
    self.assertAlmostEqual(out, -0.37)
    self.assertEqual(self.fixed.pid.i, 0.0)
    self.assertEqual(self.fixed.grade_accel, 0.0)
    self.assertIsNone(self.fixed.grade_compensation.reference)
    self.assertIsNone(self.fixed.drive._filtered_target)
    self.assertEqual(self.step(active=False), 0.0)
    self.assertEqual(self.fixed.long_control_state, LongCtrlState.off)
    self.cs.aEgo = 0.1
    self.assertAlmostEqual(self.step(0.1), 0.1)
    self.assertEqual(self.fixed.long_control_state, LongCtrlState.pid)
    self.assertEqual(self.fixed.pid.target_release, 0.0)


if __name__ == '__main__':
  unittest.main()
