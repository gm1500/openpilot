import math
import unittest

from opendbc.car.structs import car
from openpilot.selfdrive.controls.lib.grade_longcontrol import GradeLongControl
from openpilot.selfdrive.controls.lib.longcontrol import LongCtrlState
from openpilot.selfdrive.controls.lib.sierra_longcontrol import SierraLongControl, SierraPIDController


class TestSierraLongControl(unittest.TestCase):
  @staticmethod
  def control(ki=0.0):
    cp = car.CarParams.new_message()
    cp.longitudinalTuning.kiBP = [0.0]
    cp.longitudinalTuning.kiV = [ki]
    cp.stopAccel = -0.39
    cs = car.CarState.new_message(vEgo=33.0, aEgo=0.0, canValid=True, gearShifter='drive')
    return SierraLongControl(cp), cs

  @staticmethod
  def tick(control, cs, *, target=0.0, active=True, stop=False, limits=(-4.0, 2.0), **grade_options):
    return control.update(active, cs, target, stop, limits, **grade_options)

  def settle(self, control, cs, **options):
    for _ in range(600):
      output = self.tick(control, cs, **options)
    return output

  def assert_accounting(self, control, output, limits=(-4.0, 2.0)):
    requested = control.pid.p + control.pid.i + control.pid.d + control.pid.f
    expected = max(limits[0], min(requested, limits[1]))
    self.assertAlmostEqual(output, expected)
    self.assertEqual(output, control.pid.control)
    self.assertEqual(output, control.last_output_accel)

  def test_proportional_feedback_has_both_signs_and_preserves_target_logging(self):
    for measured, proportional, expected in ((0.3, -0.05, 0.05), (-0.1, 0.05, 0.15)):
      with self.subTest(measured=measured):
        control, cs = self.control()
        cs.aEgo = measured
        output = self.settle(control, cs, target=0.1)
        self.assertAlmostEqual(control.pid.p, proportional, places=7)
        self.assertAlmostEqual(control.pid.f, 0.1)
        self.assertEqual(control.pid.i, 0.0)
        self.assertAlmostEqual(output, expected, places=7)
        self.assert_accounting(control, output)

  def test_feedback_cap_and_speed_blend(self):
    for speed, cap in ((0.0, 0.0), (4.99, 0.0), (5.0, 0.0), (7.5, 0.1), (10.0, 0.2), (33.0, 0.2)):
      for sign in (-1.0, 1.0):
        with self.subTest(speed=speed, sign=sign):
          control, cs = self.control()
          cs.vEgo = speed
          cs.aEgo = -sign * 3.0
          output = self.settle(control, cs)
          self.assertAlmostEqual(control.pid.p, sign * cap)
          self.assert_accounting(control, output)

  def test_feedback_filter_smooths_onset_without_exceeding_cap(self):
    control, cs = self.control()
    cs.aEgo = -3.0
    previous = 0.0
    for _ in range(20):
      output = self.tick(control, cs)
      self.assertGreater(control.pid.p, previous)
      self.assertLess(control.pid.p - previous, 0.01)
      self.assertLess(control.pid.p, 0.2)
      self.assert_accounting(control, output)
      previous = control.pid.p
    self.assertGreater(control.pid.p, 0.12)
    self.assertLess(control.pid.p, 0.13)
    cs.aEgo = 3.0
    for _ in range(600):
      output = self.tick(control, cs)
      self.assertGreaterEqual(control.pid.p, -0.2)
      self.assertLessEqual(control.pid.p, previous)
      self.assert_accounting(control, output)
      previous = control.pid.p
    self.assertAlmostEqual(control.pid.p, -0.2)

  def test_feedback_filter_time_constant_uses_configured_rate(self):
    for rate in (50, 100, 200):
      with self.subTest(rate=rate):
        pid = SierraPIDController(0.0, rate=rate)
        pid.feedback_enabled = True
        for _ in range(round(pid.P_FILTER_TAU * rate)):
          pid.update(1.0, speed=33.0)
        # About 63% of a bounded step after one time constant at every rate.
        self.assertGreater(pid.p, 0.12)
        self.assertLess(pid.p, 0.13)

  def test_speed_gate_clears_filter_and_blend_bounds_output_immediately(self):
    control, cs = self.control()
    cs.aEgo = -3.0
    self.settle(control, cs)
    cs.vEgo = 7.5
    self.tick(control, cs)
    self.assertAlmostEqual(control.pid.p, 0.1)
    cs.vEgo = 5.0
    self.tick(control, cs)
    self.assertEqual(control.pid.p, 0.0)
    self.assertEqual(control.pid._filtered_p, 0.0)
    cs.vEgo = 33.0
    self.tick(control, cs)
    self.assertGreater(control.pid.p, 0.0)
    self.assertLess(control.pid.p, 0.01)

  def test_zero_error_keeps_existing_integral(self):
    control, cs = self.control(0.05)
    self.tick(control, cs)
    control.pid.i = -0.12
    for _ in range(100):
      output = self.tick(control, cs)
      self.assertEqual(control.pid.p, 0.0)
      self.assertEqual(control.pid.i, -0.12)
      self.assertAlmostEqual(output, -0.12)

  def test_carparams_integral_gain_is_used_without_another_integrator(self):
    control, cs = self.control(0.05)
    for _ in range(100):
      output = self.tick(control, cs, target=-0.1)
    self.assertAlmostEqual(control.pid.i, -0.005, places=7)
    self.assertGreater(control.pid.p, -0.025)
    self.assertLess(control.pid.p, -0.024)
    self.assertAlmostEqual(output, -0.105 + control.pid.p, places=7)
    self.assert_accounting(control, output)

  def test_saturation_includes_proportional_term_and_allows_unwind(self):
    limits = (-0.5, 0.5)
    for sign in (-1.0, 1.0):
      with self.subTest(sign=sign):
        control, cs = self.control(0.5)
        self.tick(control, cs)
        control.pid.i = sign * 0.2
        cs.aEgo = -sign * 0.6
        for _ in range(100):
          output = self.tick(control, cs, target=sign * 0.4, limits=limits)
          self.assertAlmostEqual(output, sign * 0.5)
          self.assertAlmostEqual(control.pid.i, sign * 0.2)
          self.assert_accounting(control, output, limits)
        cs.aEgo = sign * 1.0
        output = self.tick(control, cs, target=sign * 0.4, limits=limits)
        self.assertLess(abs(control.pid.i), 0.2)
        self.assertAlmostEqual(control.pid.i, sign * 0.197, places=7)
        # I unwinds immediately while the smoothed P term changes direction.
        self.assertLessEqual(abs(output), 0.5)
        self.assert_accounting(control, output, limits)
        for _ in range(100):
          output = self.tick(control, cs, target=sign * 0.4, limits=limits)
        self.assertLess(abs(output), 0.5)
        self.assert_accounting(control, output, limits)

  def test_feedback_requires_trustworthy_vehicle_inputs(self):
    for field, value in (('canValid', False), ('vehicleSensorsInvalid', True), ('espActive', True),
                         ('gasPressed', True), ('brakePressed', True), ('gearShifter', 'reverse'),
                         ('vEgo', math.nan), ('aEgo', math.nan)):
      with self.subTest(field=field):
        control, cs = self.control()
        self.tick(control, cs, target=0.1)
        self.assertGreater(control.pid.p, 0.0)
        setattr(cs, field, value)
        self.tick(control, cs, target=0.1)
        self.assertFalse(control.pid.feedback_enabled)
        self.assertEqual(control.pid.p, 0.0)
        self.assertEqual(control.pid._filtered_p, 0.0)

  def test_disabling_feedback_clears_filter_before_reenable(self):
    control, cs = self.control()
    self.settle(control, cs, target=0.1)
    self.assertAlmostEqual(control.pid.p, 0.025)
    cs.canValid = False
    self.tick(control, cs, target=0.1)
    self.assertEqual(control.pid._filtered_p, 0.0)
    cs.canValid = True
    self.tick(control, cs, target=0.1)
    self.assertGreater(control.pid.p, 0.0)
    self.assertLess(control.pid.p, 0.002)

  def test_feedback_still_works_when_grade_feature_is_disabled(self):
    control, cs = self.control()
    output = self.settle(control, cs, target=-0.1, grade_enabled=False, grade_valid=True, grade_accel=0.8)
    self.assertAlmostEqual(output, -0.125)
    self.assertEqual(control.grade_accel, 0.0)
    self.assertIsNone(control.grade_compensation.filtered_accel)
    self.assertEqual(control.grade_compensation.reference, 0.32)
    self.assert_accounting(control, output)

  def test_below_feedback_speed_matches_grade_wrapper_through_stopping(self):
    control, cs = self.control(0.05)
    baseline = GradeLongControl(control.CP)
    cs.vEgo = 4.9
    for i in range(500):
      cs.aEgo = math.sin(i * 0.03) * 0.2
      target = math.cos(i * 0.02) * 0.2
      active, stopping = i < 450, 300 <= i < 400
      expected = baseline.update(active, cs, target, stopping, (-4.0, 2.0))
      output = self.tick(control, cs, target=target, active=active, stop=stopping)
      self.assertEqual(output, expected)
      self.assertEqual(control.pid.i, baseline.pid.i)
      self.assertEqual(control.long_control_state, baseline.long_control_state)
      self.assertEqual(control.pid.p, 0.0)

  def test_feedback_consumes_transferred_grade_credit_before_changed_terrain_recovery(self):
    for sign in (-1.0, 1.0):
      with self.subTest(sign=sign):
        control, cs = self.control(0.05)
        for observation in (0.32, 0.32 + sign * 0.2):
          for _ in range(1000):
            self.tick(control, cs, grade_enabled=True, grade_valid=True, grade_accel=observation)
        control.pid.i = sign * 0.1
        for _ in range(600):
          self.tick(control, cs, grade_enabled=True, grade_valid=False, grade_retain_on_loss=True)
        self.assertAlmostEqual(control.pid.i, sign * 0.3)
        self.assertAlmostEqual(control.grade_compensation.integral_credit, sign * 0.2)

        cs.aEgo = sign * 1.0
        for _ in range(200):
          output = self.tick(control, cs, grade_enabled=True, grade_valid=False, grade_retain_on_loss=True)
          self.assertGreater(-sign * control.pid.p, 0.0)
          self.assertLessEqual(-sign * control.pid.p, 0.2)
          self.assert_accounting(control, output)
        self.assertGreater(-sign * control.pid.p, 0.199)
        self.assertAlmostEqual(control.pid.i, sign * 0.2)
        self.assertAlmostEqual(control.grade_compensation.integral_credit, sign * 0.1)

        cs.aEgo = 0.0
        for _ in range(600):
          output = self.tick(control, cs, grade_enabled=True, grade_valid=True, grade_accel=0.32 - sign * 0.1)
        self.assertAlmostEqual(control.pid.i, sign * 0.1)
        self.assertAlmostEqual(control.grade_accel, -sign * 0.1)
        self.assertAlmostEqual(control.grade_compensation.integral_credit, 0.0)
        self.assertAlmostEqual(output + control.grade_accel, 0.0)

  def test_stopping_reset_and_reengagement_leave_no_feedback_or_grade_carryover(self):
    control, cs = self.control(0.05)
    for observation in (0.32, 0.52):
      for _ in range(600):
        self.tick(control, cs, grade_enabled=True, grade_valid=True, grade_accel=observation)
    self.tick(control, cs, target=0.2, grade_enabled=True, grade_valid=True, grade_accel=0.52)
    self.assertGreater(control.pid.p, 0.0)
    self.assertGreater(control.grade_accel, 0.0)
    output = self.tick(control, cs, stop=True)
    self.assertEqual(control.long_control_state, LongCtrlState.stopping)
    self.assertAlmostEqual(output, -0.01)
    self.assertEqual(control.pid.p, 0.0)
    self.assertEqual(control.pid.i, 0.0)
    self.assertEqual(control.pid._filtered_p, 0.0)
    self.assertEqual(control.grade_accel, 0.0)
    self.assertIsNone(control.grade_compensation.filtered_accel)
    self.assertEqual(control.grade_compensation.reference, 0.32)
    self.assertFalse(control.pid.feedback_enabled)

    self.assertEqual(self.tick(control, cs, active=False), 0.0)
    self.assertEqual(control.long_control_state, LongCtrlState.off)
    output = self.tick(control, cs, grade_enabled=True, grade_valid=True, grade_accel=0.9)
    self.assertEqual(control.long_control_state, LongCtrlState.pid)
    self.assertEqual(output, 0.0)
    self.assertAlmostEqual(control.grade_accel, 0.001 * 0.002)
    self.assertAlmostEqual(control.grade_compensation.filtered_accel, 0.9)
    self.assertEqual(control.grade_compensation.reference, 0.32)


if __name__ == '__main__':
  unittest.main()
