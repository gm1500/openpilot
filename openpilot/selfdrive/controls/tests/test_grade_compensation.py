import math
import unittest

from opendbc.car.structs import car
from openpilot.selfdrive.controls.lib.grade_compensation import GradeCompensation
from openpilot.selfdrive.controls.lib.grade_gps_clock import GradeGPSClock
from openpilot.selfdrive.controls.lib.longcontrol import LongControl, LongCtrlState


class TestGradeCompensation(unittest.TestCase):
  def control(self, ki=0.0):
    cp = car.CarParams.new_message()
    cp.longitudinalTuning.kiBP = [0.0]
    cp.longitudinalTuning.kiV = [ki]
    cp.stopAccel = -0.39
    cs = car.CarState.new_message()
    cs.vEgo = 33.0
    return LongControl(cp), cs

  @staticmethod
  def tick(control, cs, *, enabled=True, valid=True, grade=0.2, active=True, stop=False, target=0.0, retain=True):
    return control.update(active, cs, target, stop, (-4.0, 2.0), grade_enabled=enabled, grade_valid=valid, grade_accel=grade,
                          grade_retain_on_loss=retain)

  def test_shadow_is_identical(self):
    shadow, cs = self.control(0.05)
    baseline, _ = self.control(0.05)
    for i in range(2500):
      cs.aEgo = math.sin(i * 0.01) * 0.2
      active, stop = i < 1500, 1000 <= i < 1500
      expected = baseline.update(active, cs, 0.1, stop, (-4.0, 2.0))
      actual = self.tick(shadow, cs, enabled=False, valid=i % 31 != 0, grade=math.sin(i) * 0.5,
                         active=active, stop=stop, target=0.1)
      self.assertEqual(actual, expected)
      self.assertEqual(shadow.pid.i, baseline.pid.i)
      self.assertEqual(shadow.grade_accel, 0.0)

  def test_late_availability_does_not_assume_integral_contains_grade(self):
    control, cs = self.control()
    self.tick(control, cs, valid=False)
    control.pid.i = 0.12
    for _ in range(600):
      out = self.tick(control, cs)
      self.assertAlmostEqual(out, 0.12, places=9)
    self.assertAlmostEqual(control.grade_accel, 0.2)
    self.assertAlmostEqual(control.pid.i, 0.12)

  def test_false_grade_rejection_returns_to_original_integral(self):
    for late in (False, True):
      control, cs = self.control()
      self.tick(control, cs, valid=not late, grade=0.0)
      control.pid.i = 0.1
      for _ in range(600):
        self.tick(control, cs, grade=0.3)
      self.assertAlmostEqual(control.pid.i, 0.1)
      for _ in range(600):
        out = self.tick(control, cs, valid=False, grade=0.3, retain=False)
      self.assertAlmostEqual(control.pid.i, 0.1)
      self.assertAlmostEqual(out + control.grade_accel, 0.1)
      self.assertAlmostEqual(control.grade_compensation.integral_credit, 0.0)

  def test_engagement_and_terrain_change_reach_actuator(self):
    control, cs = self.control()
    for _ in range(600):
      out = self.tick(control, cs)
    self.assertAlmostEqual(out, 0.0)
    self.assertAlmostEqual(control.grade_accel, 0.2)
    for _ in range(400):
      out = self.tick(control, cs, grade=-0.1)
    self.assertAlmostEqual(control.pid.i, 0.0)
    self.assertAlmostEqual(out + control.grade_accel, -0.1)

  def test_dropout_and_recovery_keep_static_total(self):
    control, cs = self.control()
    for _ in range(600):
      self.tick(control, cs)
    control.pid.i = 0.12
    for valid in [False] * 600 + [True] * 600:
      out = self.tick(control, cs, valid=valid)
      self.assertAlmostEqual(out + control.grade_accel, 0.32, places=9)

  def test_hard_speed_gate_and_reentry(self):
    control, cs = self.control()
    for _ in range(600):
      self.tick(control, cs, grade=-0.2)
    control.pid.i = 0.12
    cs.vEgo = 24.99
    out = self.tick(control, cs, grade=-0.2)
    self.assertEqual(control.grade_accel, 0.0)
    self.assertAlmostEqual(out, -0.08)
    cs.vEgo = 25.0
    for _ in range(600):
      out = self.tick(control, cs, grade=-0.2)
      self.assertAlmostEqual(out + control.grade_accel, -0.08, places=9)

  def test_changed_terrain_recovery_repays_old_credit(self):
    for speed_gate in (False, True):
      control, cs = self.control()
      for _ in range(600):
        self.tick(control, cs)
      control.pid.i = 0.1
      if speed_gate:
        cs.vEgo = 24.99
      for _ in range(600):
        self.tick(control, cs, valid=False)
      self.assertAlmostEqual(control.pid.i, 0.3)
      self.assertAlmostEqual(control.grade_compensation.integral_credit, 0.2)
      cs.vEgo = 33.0
      for _ in range(600):
        out = self.tick(control, cs, grade=-0.1)
      self.assertAlmostEqual(control.pid.i, 0.1)
      self.assertAlmostEqual(control.grade_accel, -0.1)
      self.assertAlmostEqual(out + control.grade_accel, 0.0)
      self.assertAlmostEqual(control.grade_compensation.integral_credit, 0.0)

  def test_hard_rejection_unwinds_partially_retained_force(self):
    control, cs = self.control()
    for _ in range(600):
      self.tick(control, cs, grade=0.3)
    control.pid.i = 0.1
    for _ in range(200):
      self.tick(control, cs, valid=False, grade=0.3)
    self.assertGreater(control.grade_compensation.integral_credit, 0.0)
    self.assertGreater(control.grade_accel, 0.0)
    previous = control.last_output_accel + control.grade_accel
    for _ in range(600):
      out = self.tick(control, cs, valid=False, grade=0.3, retain=False)
      total = out + control.grade_accel
      self.assertLessEqual(abs(total - previous), 0.001000001)
      previous = total
    self.assertAlmostEqual(control.pid.i, 0.1)
    self.assertAlmostEqual(out + control.grade_accel, 0.1)
    self.assertAlmostEqual(control.grade_compensation.integral_credit, 0.0)

  def test_credit_tracks_actual_clipped_integral_transfer(self):
    control, cs = self.control()
    for _ in range(600):
      self.tick(control, cs, grade=0.5)
    control.pid.i = 1.99
    for _ in range(600):
      self.tick(control, cs, valid=False, grade=0.5)
    self.assertAlmostEqual(control.pid.i, 2.0)
    self.assertAlmostEqual(control.grade_compensation.integral_credit, 0.01)
    for _ in range(600):
      self.tick(control, cs, grade=0.5)
    self.assertAlmostEqual(control.pid.i, 1.99)
    self.assertAlmostEqual(control.grade_compensation.integral_credit, 0.0)

  def test_feedback_unwinds_credit_before_recovery(self):
    control, cs = self.control(ki=0.1)
    for _ in range(600):
      self.tick(control, cs)
    control.pid.i = 0.1
    for _ in range(600):
      self.tick(control, cs, valid=False)
    cs.aEgo = 1.0
    for _ in range(100):
      self.tick(control, cs, valid=False)
    self.assertAlmostEqual(control.pid.i, 0.2)
    self.assertAlmostEqual(control.grade_compensation.integral_credit, 0.1)
    cs.aEgo = 0.0
    for _ in range(600):
      self.tick(control, cs, grade=-0.1)
    self.assertAlmostEqual(control.pid.i, 0.1)
    self.assertAlmostEqual(control.grade_compensation.integral_credit, 0.0)

  def test_total_force_changes_are_bounded_through_recovery(self):
    control, cs = self.control()
    previous = 0.0
    for valid, grade, retain in [(True, 0.5, True), (False, 0.5, True), (True, -0.5, True), (False, -0.5, False)]:
      for _ in range(1200):
        out = self.tick(control, cs, valid=valid, grade=grade, retain=retain)
        total = out + control.grade_accel
        self.assertLessEqual(abs(total - previous), 0.001000001)
        previous = total
    self.assertAlmostEqual(control.pid.i, 0.0)
    self.assertAlmostEqual(control.grade_accel, 0.0)

  def test_stopping_and_disengagement_clear_grade(self):
    for stopping in (True, False):
      control, cs = self.control()
      for _ in range(600):
        self.tick(control, cs)
      self.tick(control, cs, active=stopping, stop=stopping)
      self.assertEqual(control.grade_accel, 0.0)
      self.assertEqual(control.pid.i, 0.0)
      self.assertEqual(control.long_control_state, LongCtrlState.stopping if stopping else LongCtrlState.off)

  def test_invalid_and_clipped_transfers_stay_finite(self):
    control, cs = self.control()
    self.tick(control, cs, valid=False)
    control.pid.i = 1.99
    for _ in range(600):
      out = self.tick(control, cs, grade=-0.5)
      self.assertLessEqual(out, 2.0)
      self.assertLessEqual(control.pid.i, 2.0)
    for grade in (math.nan, math.inf, 0.51, -0.51):
      out = self.tick(control, cs, grade=grade)
      self.assertTrue(math.isfinite(out + control.grade_accel))
    self.assertLessEqual(abs(control.grade_accel), 0.5)

  def test_disabled_hard_gate_transfers_only_existing_force(self):
    g = GradeCompensation(0.01)
    first = g.update(enabled=False, available=True, accel=math.nan, speed=33.0)
    self.assertEqual(first.accel, 0.0)
    self.assertEqual(first.integral_transfer, 0.0)
    for i in range(600):
      g.update(enabled=True, available=True, accel=0.3, speed=33.0, engaging=i == 0)
    off = g.update(enabled=False, available=True, accel=0.3, speed=33.0)
    self.assertEqual(off.accel, 0.0)
    self.assertAlmostEqual(off.integral_transfer, -0.3)


class TestGradeGPSClock(unittest.TestCase):
  def test_republication_does_not_refresh_fix(self):
    clock = GradeGPSClock()
    self.assertEqual(clock.update('internal', 1000, 10.0), 10.0)
    self.assertEqual(clock.update('internal', 1000, 11.0), 10.0)
    self.assertEqual(clock.update('internal', 2000, 12.0), 12.0)
    self.assertTrue(math.isnan(clock.update('internal', 1500, 13.0)))
    self.assertEqual(clock.update('external', 1000, 13.0), 13.0)


if __name__ == '__main__':
  unittest.main()
