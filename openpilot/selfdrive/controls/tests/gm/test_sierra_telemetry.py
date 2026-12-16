import math
import unittest
from unittest.mock import patch

from opendbc.car.structs import car
from openpilot.cereal import log
from openpilot.cereal.services import SERVICE_LIST
from openpilot.selfdrive.controls.lib.gm.grade_estimator import GradeEstimate
from openpilot.selfdrive.controls.lib.gm.telemetry import SERVICE, SierraTelemetry, decode


class TestSierraTelemetry(unittest.TestCase):
  def setUp(self):
    self.sm = {
      'carState': car.CarState.new_message(vEgo=30., canValid=True),
      'extrinsicsCalibration': log.ExtrinsicsCalibration.new_message(calStatus='calibrated', rpyCalib=[-0.0024, 0.1425, -0.012]),
      'accelerometer': log.SensorEventData.new_message(source='lsm6ds3trc'),
      'deviceMotion': log.DeviceMotion.new_message(),
    }
    self.sm['deviceMotion'].orientationNED.valid = True
    self.cc = car.CarControl.new_message(longActive=True, orientationNED=[0., math.asin(0.1 / 9.81), 0.])
    self.cc.gradeCompensation.valid = True
    self.cc.gradeCompensation.accel = -0.23
    self.estimate = GradeEstimate(0.53, True, True, 0.51, 'valid', 400, 2)
    with patch('openpilot.selfdrive.controls.lib.gm.telemetry.messaging.PubMaster'):
      self.recorder = SierraTelemetry()

  def sample(self, enabled=True):
    self.recorder.publish(self.sm, self.cc.as_reader(), 5180000000, self.estimate, enabled, 0.4, 0.001)
    service, event = self.recorder.pm.send.call_args.args
    self.assertEqual(service, SERVICE)
    with log.Event.from_bytes(event.to_bytes()) as msg:
      self.assertEqual(msg.which(), SERVICE)
      self.assertEqual(msg.logMonoTime, 5180000000)
      return decode(msg.customReservedRawData1)

  def test_live_and_two_comparisons_are_separate(self):
    before = self.cc.to_dict()
    for _ in range(510):
      row = self.sample()
    self.assertEqual(self.cc.to_dict(), before)
    self.assertTrue(row['pitchValid'] and row['imuValid'])
    self.assertAlmostEqual(row['imuReference'], 0.33)
    self.assertAlmostEqual(row['pitchReference'], 0.25)
    self.assertAlmostEqual(row['pitchAccel'], -0.15)
    self.assertAlmostEqual(row['imuAccel'], 0.2)
    self.assertAlmostEqual(row['applied'], -0.23)
    self.assertAlmostEqual(row['integralTransfer'], 0.001)
    self.assertEqual(row['reason'], 'valid')

  def test_faults_and_permission(self):
    self.assertFalse(self.sample(enabled=False)['pitchValid'])
    self.cc.gradeCompensation.valid = False
    self.assertFalse(self.sample()['pitchValid'])
    self.cc.gradeCompensation.valid = True
    self.sm['deviceMotion'].orientationNED.valid = False
    row = self.sample()
    self.assertFalse(row['pitchValid'])
    self.assertTrue(row['imuValid'])
    self.sm['deviceMotion'].orientationNED.valid = True
    self.cc.orientationNED = []
    self.assertFalse(self.sample()['pitchValid'])
    self.cc.orientationNED = [0., 0.02, 0.]
    self.sm['extrinsicsCalibration'].rpyCalib = [0., 0., 0.]
    self.assertFalse(self.sample()['pitchValid'])
    self.sm['extrinsicsCalibration'].rpyCalib = [-0.0024, 0.1425, -0.012]
    self.estimate = GradeEstimate(reason='stale_pose')
    row = self.sample()
    self.assertEqual(row['reason'], 'stale_pose')
    self.assertFalse(row['pitchValid'] or row['imuValid'])

  def test_service_and_version(self):
    self.assertTrue(SERVICE_LIST[SERVICE].should_log)
    self.assertEqual(SERVICE_LIST[SERVICE].decimation, 10)
    self.sample()
    _, event = self.recorder.pm.send.call_args.args
    with self.assertRaises(ValueError):
      decode(b'xxxx' + event.customReservedRawData1[4:])
