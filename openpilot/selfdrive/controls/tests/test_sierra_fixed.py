import math
import unittest

from opendbc.car.structs import car
from openpilot.selfdrive.controls.lib.sierra_fixed import (
  SierraFixedLongControl,
  SierraHighwayDrive,
)
from openpilot.selfdrive.controls.lib.sierra_longcontrol import SierraLongControl


class TestSierraFixed(unittest.TestCase):
  def setUp(self):
    cp = car.CarParams.new_message()
    cp.longitudinalTuning.kiBP = [0.0]
    cp.longitudinalTuning.kiV = [0.02]
    cp.stopAccel = -0.39
    self.cs = car.CarState.new_message(vEgo=33.0, canValid=True, gearShifter='drive')
    self.base, self.fixed = SierraLongControl(cp), SierraFixedLongControl(cp)

  def step(self, target=0.0, obs=0.30, *, valid=True, enabled=True, active=True, stop=False, epoch=1, limits=(-4.0, 2.0)):
    def tick(c):
      return c.update(active, self.cs, target, stop, limits, grade_enabled=enabled, grade_valid=valid,
                      grade_accel=obs, grade_epoch=epoch, grade_retain_on_loss=not valid)

    a, b = tick(self.base), tick(self.fixed)
    self.assertAlmostEqual(self.fixed._base_i, self.base.pid.i, places=9)
    self.assertAlmostEqual(self.fixed._base_output, a, places=9)
    self.assertLessEqual(abs(self.fixed.trim), 0.06)
    self.assertLessEqual(abs(self.fixed.grade_accel), 0.50000001)
    if active and not stop:
      pid = self.fixed.pid
      self.assertAlmostEqual(b, min(limits[1], max(limits[0], pid.p + pid.i + pid.f)))
    return a + self.base.grade_accel, b + self.fixed.grade_accel

  def settle(self, n=600, **kwargs):
    for _ in range(n):
      a, b = self.step(**kwargs)
    return a, b

  def test_different_capture_points_converge_without_learning_torque(self):
    for obs in (0.23, 0.48):
      self.step(active=False)
      self.settle(obs=obs)
      _, fixed = self.settle(obs=0.34)
      self.assertAlmostEqual(fixed, 0.04)
      self.assertAlmostEqual(self.fixed.trim, 0.0)
      self.assertAlmostEqual(self.fixed.grade_compensation.reference, obs)

  def test_highway_zero_p_and_bounded_ki_with_prompt_unwind(self):
    self.settle()
    self.cs.aEgo = -1.0
    self.step()
    self.assertAlmostEqual(self.fixed.pid.p, 0.0)
    self.assertAlmostEqual(self.fixed.pid.i, 0.0002)
    self.settle()
    self.assertAlmostEqual(self.fixed.pid.i, 0.06)
    self.cs.aEgo = 1.0
    self.step()
    self.assertAlmostEqual(self.fixed.pid.i, 0.0598)
    self.settle(n=1200)
    self.assertAlmostEqual(self.fixed.pid.i, -0.06)

  def test_release_cannot_boost_or_reverse(self):
    drive = SierraHighwayDrive()
    for t in [0.1, 0.5] + [0.7] * 100:
      self.assertEqual(drive.release(t), 0.0)
    self.assertEqual(drive.release(0.4), 0.16)
    self.assertEqual(drive.release(0.01), 0.01)
    self.assertEqual(drive.release(-0.2), 0.0)
    self.assertEqual(drive.release(0.01), 0.0)

  def test_city_and_disabled_match_each_frame(self):
    for speed, enabled in ((16.67, True), (33.33, False)):
      self.cs.vEgo = speed
      for j in range(1000):
        self.cs.aEgo = math.cos(j * 0.1)
        a, b = self.step(math.sin(j * 0.03), enabled=enabled)
        self.assertEqual(a, b)

  def test_deceleration_and_stopping_use_untouched_state(self):
    self.cs.aEgo = -0.8
    self.settle(obs=0.48)
    for j in range(60):
      a, b = self.step(-0.15 - j * 0.01)
      self.assertEqual(a, b)
    self.step(0.3)
    self.assertEqual(*self.step(stop=True))
    self.assertEqual(self.fixed.trim, 0.0)
    self.assertEqual(*self.step(active=False))
    self.assertIsNone(self.fixed.drive._filtered_target)

  def test_blend_edges(self):
    drive = SierraHighwayDrive()
    for v, target, expected in ((25, 0, 0), (26, 0, 0.5), (27, 0, 1), (33, -0.10, 0.5), (33, -0.15, 0)):
      w, _, _ = drive.calculate(v, target, 0, 0.4, 1.0)
      self.assertAlmostEqual(w, expected)

  def test_grade_transfers_do_not_accumulate_trim(self):
    self.settle(obs=0.39)
    self.settle(obs=0.54)
    self.settle(valid=False, obs=0.54)
    self.assertAlmostEqual(self.fixed.trim, 0.0)
    _, out = self.settle(obs=0.54)
    self.assertAlmostEqual(out, 0.24)
    self.assertAlmostEqual(self.fixed.trim, 0.0)
    self.assertAlmostEqual(self.fixed.grade_compensation.integral_credit, 0.0)

  def test_driver_gates_and_saturation(self):
    for field, value in (('gasPressed', True), ('brakePressed', True), ('espActive', True),
                         ('vehicleSensorsInvalid', True), ('canValid', False), ('gearShifter', 'reverse')):
      self.settle(obs=0.43)
      old = getattr(self.cs, field)
      setattr(self.cs, field, value)
      self.assertEqual(*self.step(0.1))
      setattr(self.cs, field, old)
    self.assertEqual(*self.step(0.7, limits=(-0.3, 0.4)))


if __name__ == '__main__':
  unittest.main()
