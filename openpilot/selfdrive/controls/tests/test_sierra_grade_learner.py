import json
import math
import unittest
from types import SimpleNamespace

from openpilot.selfdrive.controls.lib.sierra_grade_learner import SierraGradeLearner


RPY = (0., 0.14, -0.01)
PROFILE = {'mass': 2586., 'radius': 0.419, 'drag_factor': 0.5 * 1.225 * (0.3 * 3.61), 'rolling_accel': 0.004 * 9.81, 'max_torque': 2450.}


class Store:
  def __init__(self):
    self.saved = None
    self.writes = 0

  def get(self, key):
    return self.saved

  def put(self, key, data, *, block):
    assert key == SierraGradeLearner.KEY and not block
    self.saved = json.loads(json.dumps(data, allow_nan=False))
    self.writes += 1


def torque(speed, accel=0.):
  return PROFILE['radius'] * (PROFILE['mass'] * (accel + PROFILE['rolling_accel']) + PROFILE['drag_factor'] * speed ** 2)


class TestSierraGradeLearner(unittest.TestCase):
  def setUp(self):
    self.store = Store()
    self.restart()

  def restart(self):
    self.learner = SierraGradeLearner(self.store, **PROFILE)
    self.frame = 0

  def send(self, count=1, *, speed=25., grade=0.32, **kw):
    values = {'eligible': True, 'grade': grade, 'speed': speed, 'torque': torque(speed), 'lateral_accel': 0., 'rpy': RPY}
    values.update(kw)
    for _ in range(count):
      self.learner.update(now=self.frame / 100., **values)
      self.frame += 1

  def test_exact_threshold_and_cold_start(self):
    self.send(6000, speed=24.9999)
    self.assertEqual(self.learner.blocks, 0)
    self.send(6000)
    self.assertIsNone(self.learner.reference)
    self.assertEqual(self.store.writes, 0)
    self.send()
    self.assertEqual(self.learner.blocks, 12)
    self.assertAlmostEqual(self.learner.reference, 0.32)
    self.assertAlmostEqual(self.store.saved['reference'], 0.32)

  def test_subthreshold_on_boundary_cannot_update(self):
    self.send(500)
    self.send(speed=24.999)
    self.send(500)
    self.assertEqual(self.learner.blocks, 0)

  def test_highway_to_city_restart_and_relearning(self):
    self.send(6001, grade=0.3)
    self.restart()
    log = SimpleNamespace()
    self.send(100, rpy=None)
    self.learner.publish(log)
    self.assertFalse(log.learnedValid)
    self.send(5900, speed=60 / 3.6, grade=-0.2)
    self.learner.publish(log)
    self.assertTrue(log.learnedValid and log.learnedFromPrior)
    self.assertEqual(log.learnedBlocks, 0)
    self.assertAlmostEqual(log.learnedReference, 0.3)
    self.assertEqual(self.store.writes, 1)
    self.restart()
    self.send(3001, grade=0.4)
    self.assertAlmostEqual(self.learner.reference, 0.35)
    self.assertEqual(self.store.writes, 1)
    self.send(3000, grade=0.4)
    self.learner.publish(log)
    self.assertFalse(log.learnedFromPrior)
    self.assertAlmostEqual(log.learnedReference, 0.4)
    self.send(4000, grade=0.2)
    self.assertAlmostEqual(self.learner.reference, 0.2)
    self.assertAlmostEqual(self.store.saved['reference'], 0.4)
    self.assertEqual(self.store.saved['blocks'], 20)

  def test_no_fitting_to_acceleration_or_hill(self):
    for i in range(501):
      v = 25.0 + 0.04 * i / 100
      self.send(speed=v, torque=torque(v, 0.04 + 0.12), grade=0.32 + 0.12)
    self.assertAlmostEqual(self.learner.last_block, 0.32)

  def test_one_bad_frame_rejects_a_whole_block(self):
    for fault in ({'speed': 24.99}, {'eligible': False}, {'grade': math.nan}, {'speed': math.inf},
                  {'torque': 2450.}, {'torque': 0.}, {'torque': -540.}, {'torque': math.nan},
                  {'lateral_accel': -0.801}, {'speed': 25.56}, {'rpy': None}):
      with self.subTest(fault=fault):
        self.restart()
        self.send(**fault)
        self.send(500)
        self.assertEqual(self.learner.blocks, 0)
        self.send(500)
        self.assertEqual(self.learner.blocks, 1)

  def test_gap_and_reversal_discard_incomplete_blocks(self):
    for jump in (25, -5):
      self.restart()
      self.send(200)
      self.frame += jump
      self.send(501 - self.frame)
      self.assertEqual(self.learner.blocks, 0)

  def test_reject_excessive_acceleration_or_implausible_estimate(self):
    for i in range(500):
      self.send(speed=25.0 + i * 0.0011)
    self.send(501, grade=0.6)
    self.assertEqual(self.learner.blocks, 0)

  def test_invalid_storage_or_profile_cannot_seed(self):
    self.send(6001)
    original = self.store.saved
    for bad in [None, [], {}, 'bad', 0.34, *[dict(original, **kw) for kw in (
        {'reference': math.nan}, {'reference': 0.51}, {'reference': True}, {'reference': 10**500},
        {'profile': []}, {'version': 0}, {'rpy': [0, 0]}, {'rpy': [0, None, 0]}, {'blocks': 11})]]:
      self.store.saved = bad
      self.restart()
      self.send()
      self.assertIsNone(self.learner.reference)

  def test_recalibration_does_not_walk_the_anchor_across_drives(self):
    self.send(6001)
    self.restart()
    self.send(6001, rpy=(0., 0.146, -0.01))
    self.restart()
    self.send(speed=0., rpy=(0., 0.152, -0.01))
    self.assertIsNone(self.learner.reference)
    self.assertEqual(self.store.saved, {})
    self.restart()
    self.assertIsNone(self.learner.prior)

  def test_failed_write_does_not_interrupt_observations(self):
    def fail(*args, **kwargs):
      raise OSError
    self.store.put = fail
    self.send(6501)
    self.assertTrue(self.learner.storage_error)
    self.assertEqual(self.learner.blocks, 13)

  def test_observer_rejects_stale_commands_and_unavailable_calibration(self):
    class Messages(dict):
      pass
    out = SimpleNamespace(gas=torque(25.), brake=0.)
    sm = Messages(carState=SimpleNamespace(canTimeout=False, stockAeb=False, vEgo=25.),
                  carOutput=SimpleNamespace(actuatorsOutput=out), extrinsicsCalibration=SimpleNamespace(rpyCalib=RPY))
    sm.valid = dict.fromkeys([*sm, 'selfdriveState'], True)
    estimate = SimpleNamespace(valid=True, reason='valid', accel=0.32)
    for i in range(1001):
      sm.logMonoTime = dict.fromkeys(sm.valid, i * 10_000_000)
      if i == 40:
        sm.logMonoTime['carOutput'] = 0
      self.learner.observe(sm, i / 100., True, estimate, True, 0.)
    self.assertEqual(self.learner.blocks, 1)
    self.learner.observe(sm, 10.01, False, estimate, True, 0.)
    self.assertEqual(self.learner.blocks, 0)
