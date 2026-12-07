import math
import unittest
from types import SimpleNamespace

from openpilot.cereal import log
from opendbc.car.structs import car
from openpilot.selfdrive.controls.lib.grade_control import GradeControl


class Messages(dict):
  def __init__(self):
    super().__init__({
      'deviceMotion': log.DeviceMotion.new_message(),
      'extrinsicsCalibration': log.ExtrinsicsCalibration.new_message(),
      'gpsLocation': log.GpsLocationData.new_message(),
      'gpsLocationExternal': log.GpsLocationData.new_message(),
    })
    self.valid = dict.fromkeys(self, True)
    self.logMonoTime = dict.fromkeys(self, 0)


class TestGradeControl(unittest.TestCase):
  def setUp(self):
    self.control = GradeControl()
    self.sm = Messages()
    self.cs = car.CarState.new_message(vEgo=30.0, aEgo=0.0, canValid=True)
    self.pose = SimpleNamespace(orientation=SimpleNamespace(pitch=math.atan(0.02) + 0.03),
                                angular_velocity=SimpleNamespace(pitch=0.0))
    motion = self.sm['deviceMotion']
    motion.inputsOK = motion.posenetOK = motion.sensorsOK = True
    motion.orientationNED.valid = True
    motion.orientationNED.yStd = 0.02
    self.sm['extrinsicsCalibration'].rpyCalib = [0.0, 0.14, 0.0]
    gps = self.sm['gpsLocation']
    gps.hasFix = True
    gps.vNED = [30.0, 0.0, -0.6]
    gps.speedAccuracy = 0.5

  def sample(self, now, repeated_fix=False, valid_calibration=True):
    second = math.floor(now)
    self.sm['deviceMotion'].timestamp = int((now - 0.02) * 1e9)
    self.sm.logMonoTime['deviceMotion'] = int((now - 0.01) * 1e9)
    self.sm.logMonoTime['extrinsicsCalibration'] = int((now - 0.05) * 1e9)
    self.sm.logMonoTime['gpsLocation'] = int((second - 0.02) * 1e9)
    if not repeated_fix:
      self.sm['gpsLocation'].unixTimestampMillis = 1700000000000 + second * 1000
    return self.control.update(self.sm, self.pose, valid_calibration, now, self.cs)

  def qualify(self):
    for i in range(2001):
      result = self.sample(1000 + i * 0.01)
    self.assertTrue(result.valid)
    return result

  def test_qualified_capnp_messages_and_logging_schema(self):
    result = self.qualify()
    self.assertAlmostEqual(result.pitch_bias, 0.03, places=5)
    self.assertAlmostEqual(result.accel, 9.81 * math.sin(math.atan(0.02)), places=5)
    cc = car.CarControl.new_message()
    self.assertEqual(cc.gradeCompensation.accel, 0.0)
    self.assertFalse(cc.gradeCompensation.valid)
    logged = log.ControlsState.new_message()
    logged.gradeCompensation.estimateAccel = result.accel
    logged.gradeCompensation.reason = result.reason
    self.assertEqual(logged.gradeCompensation.reason, 'valid')

  def test_republished_fix_does_not_keep_grade_available(self):
    self.qualify()
    for i in range(401):
      result = self.sample(1020 + i * 0.01, repeated_fix=True)
    self.assertFalse(result.valid)
    self.assertEqual(result.reason, 'stale_gps')

  def test_bad_pose_or_calibration_rejects_cached_pose(self):
    self.qualify()
    self.sm.valid['deviceMotion'] = False
    self.assertFalse(self.sample(1020.01).valid)
    self.sm.valid['deviceMotion'] = True
    self.assertFalse(self.sample(1020.02, valid_calibration=False).valid)

  def test_bad_can_or_driver_intervention_rejects_estimate(self):
    self.qualify()
    self.cs.canValid = False
    self.assertFalse(self.sample(1020.01).valid)
    self.cs.canValid = True
    self.cs.gasPressed = True
    self.assertFalse(self.sample(1020.02).valid)

  def test_invalid_uncertainty_rejects_estimate(self):
    self.qualify()
    self.sm['deviceMotion'].orientationNED.yStd = -0.01
    self.assertFalse(self.sample(1020.01).valid)


if __name__ == '__main__':
  unittest.main()
