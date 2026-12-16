import math
import unittest

from openpilot.cereal import log
from openpilot.selfdrive.controls.lib.gm.grade_estimator import GradeEstimate
from openpilot.selfdrive.controls.lib.gm.grade_shadow import ShadowSample, SierraGradeShadow


class TestSierraGradeShadow(unittest.TestCase):
  def setUp(self):
    self.shadow = SierraGradeShadow(0.01)
    self.calibration = log.ExtrinsicsCalibration.new_message(calStatus='calibrated', rpyCalib=[-0.0024, 0.1425, -0.012])
    self.sensor = log.SensorEventData.new_message(source='lsm6ds3trc')

  def sample(self, accel=0.33, *, speed=30.0, active=True, epoch=0, valid=True, ready=True, reason='valid'):
    out = ShadowSample()
    estimate = GradeEstimate(accel=accel, valid=valid, ready=ready, reason=reason, epoch=epoch)
    self.shadow.publish(out, estimate, speed=speed, active=active,
                        calibration=self.calibration, source=self.sensor.source)
    return out

  def test_first_hill_does_not_set_the_reference(self):
    for epoch, hill in enumerate((0.15, -0.12, 0.0)):
      for _ in range(500):
        out = self.sample(0.33 + hill, epoch=epoch)
      self.assertTrue(out.shadowValid)
      self.assertAlmostEqual(out.shadowReferenceAccel, 0.33)
      self.assertAlmostEqual(out.shadowAccel, hill)

  def test_filter_and_reseed(self):
    self.sample(0.33)
    self.assertAlmostEqual(self.sample(0.84).shadowFilteredAccel, 0.34)
    self.assertFalse(self.sample(valid=False, reason='stale_accel').shadowValid)
    self.assertAlmostEqual(self.sample(0.13).shadowFilteredAccel, 0.13)
    self.assertAlmostEqual(self.sample(0.48, epoch=1).shadowAccel, 0.001 * 0.002)

  def test_blend_slew_and_cap(self):
    for _ in range(250):
      out = self.sample(1.5)
    self.assertAlmostEqual(out.shadowAccel, 0.25 * 0.5)
    previous = out.shadowAccel
    for accel in (1.5, -1.5):
      for _ in range(1500):
        current = self.sample(accel).shadowAccel
        self.assertLessEqual(abs(current - previous), 0.001001)
        self.assertLessEqual(abs(current), 0.5)
        previous = current
      self.assertAlmostEqual(previous, math.copysign(0.5, accel))

  def test_speed_permission_and_data_quality(self):
    self.assertTrue(self.sample(speed=25.0).shadowValid)
    for kwargs in ({'active': False}, {'speed': 24.99}, {'speed': math.nan}, {'accel': 2.1}, {'accel': math.inf},
                   {'accel': math.nan}, {'ready': False}, {'valid': False, 'reason': 'invalid_pose'}):
      self.sample(0.6)
      out = self.sample(**kwargs)
      self.assertFalse(out.shadowValid)
      self.assertEqual(out.shadowAccel, 0.0)
      self.assertEqual(out.shadowFilteredAccel, 0.0)
      self.assertAlmostEqual(self.sample(0.1).shadowFilteredAccel, 0.1)

  def test_speed_crossing_waits_for_estimator_and_restarts_blend(self):
    for _ in range(600):
      self.sample(0.53)
    self.assertFalse(self.sample(0.53, speed=24.99, valid=False, reason='low_speed').shadowValid)
    self.assertFalse(self.sample(0.53, speed=25.01, valid=False, ready=False, reason='qualifying').shadowValid)
    out = self.sample(0.43, speed=25.01)
    self.assertTrue(out.shadowValid)
    self.assertAlmostEqual(out.shadowFilteredAccel, 0.43)
    self.assertAlmostEqual(out.shadowAccel, 0.199 * 0.002)

  def test_mount_or_sensor_mismatch(self):
    self.assertTrue(self.sample().shadowProfileValid)
    for rpy in ([], [0.004, 0.1425, -0.012], [0., 0.135, -0.012], [0., 0.1425, 0.], [0., math.nan, -0.012]):
      self.calibration.rpyCalib = rpy
      out = self.sample()
      self.assertFalse(out.shadowProfileValid)
      self.assertFalse(out.shadowValid)
    self.calibration.rpyCalib = [-0.002, 0.143, -0.011]
    self.calibration.calStatus = 'recalibrating'
    self.assertFalse(self.sample().shadowProfileValid)
    self.calibration.calStatus = 'calibrated'
    self.sensor.source = 'bmx055'
    self.assertFalse(self.sample().shadowProfileValid)
    self.sensor.source = 'lsm6ds3trc'
    self.assertAlmostEqual(self.sample(0.52).shadowFilteredAccel, 0.52)
