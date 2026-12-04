import unittest
from types import SimpleNamespace as NS
import numpy as np
from openpilot.common.transformations.camera import DEVICE_CAMERAS, view_frame_from_device_frame
from openpilot.common.transformations.orientation import rot_from_euler
from openpilot.selfdrive.ui.tests.helpers import FakeSM
from openpilot.selfdrive.ui.onroad.camera_zoom import CameraZoom, camera_inputs_valid


class TestCameraZoom(unittest.TestCase):
  def test_speed_transition_works_in_every_mode_and_engagement_state(self):
    for mode, enabled in (('chill', True), ('conditional', True), ('experimental', True),
                          ('aol', False), ('disengaged', False)):
      z = CameraZoom()
      sm = FakeSM(selfdriveState=NS(enabled=enabled, experimentalMode=mode == 'experimental'), carState=NS(vEgo=4.))
      with self.subTest(mode=mode):
        z.request(camera_inputs_valid(sm, 1, 100.), sm['carState'].vEgo, True, 100.)
        self.assertTrue(z.wide_requested)
        z.update(True, 100.)
        for t in np.arange(100.05, 101.1, .05):
          z.update(True, t)
        self.assertEqual(z.transition, 0.)
        z.request(True, 7., True, 101.1)
        self.assertTrue(z.wide_requested)
        z.request(True, 11., True, 101.2)
        self.assertFalse(z.wide_requested)
        self.assertTrue(z.use_wide_stream(True, True))
        for t in np.arange(101.25, 102.4, .05):
          z.update(True, t)
        self.assertEqual(z.transition, 1.)
        self.assertFalse(z.use_wide_stream(True, True))
        z.request(True, 7., True, 102.4)
        self.assertFalse(z.wide_requested)

  def test_low_speed_view_and_grace(self):
    z = CameraZoom()
    z.request(False, 0., True, 100.)
    self.assertFalse(z.wide_requested)
    z.request(True, 4., True, 100.)
    z.request(True, 7., True, 100.1)
    self.assertTrue(z.wide_requested)
    z.request(False, 7., True, 100.5)
    self.assertTrue(z.wide_requested)
    z.request(False, 7., True, 101.2)
    self.assertFalse(z.wide_requested)
    z.request(True, 4., False, 101.3)
    self.assertFalse(z.wide_requested)

  def test_engagement_or_mode_changes_do_not_reverse_an_animation(self):
    z = CameraZoom()
    sm = FakeSM(selfdriveState=NS(enabled=False, experimentalMode=False), carState=NS(vEgo=4.))
    z.request(camera_inputs_valid(sm, 1, 100.), sm['carState'].vEgo, True, 100.)
    z.update(True, 100.)
    z.update(True, 100.1)
    previous = z.transition
    for enabled, experimental in ((True, False), (True, True), (False, False)):
      sm['selfdriveState'].enabled, sm['selfdriveState'].experimentalMode = enabled, experimental
      z.request(camera_inputs_valid(sm, 1, 100.2), 7., True, 100.2)
      self.assertTrue(z.wide_requested)
    z.update(True, 100.2)
    self.assertLess(z.transition, previous)

  def test_only_fresh_current_drive_speed_is_required(self):
    sm = FakeSM(selfdriveState=NS(enabled=True), carState=NS())
    self.assertTrue(camera_inputs_valid(sm, 1, 100.))
    sm.valid['selfdriveState'] = False
    sm.recv_time['selfdriveState'] = 0.
    self.assertTrue(camera_inputs_valid(sm, 1, 100.))
    self.assertFalse(camera_inputs_valid(sm, 11, 100.))
    self.assertFalse(camera_inputs_valid(sm, 1, 101.))
    sm.valid['carState'] = False
    self.assertFalse(camera_inputs_valid(sm, 1, 100.))
    sm = FakeSM(carState=NS())
    self.assertTrue(camera_inputs_valid(sm, 1, 100.))
    sm.logMonoTime['carState'] = int(99e9)
    self.assertFalse(camera_inputs_valid(sm, 1, 100.))

  def test_nonfinite_speed_cannot_start_or_extend_a_wide_request_forever(self):
    for speed in (float('nan'), float('inf'), -float('inf')):
      z = CameraZoom()
      z.request(True, speed, True, 100.)
      self.assertFalse(z.wide_requested)
      z.request(True, 4., True, 100.1)
      z.request(True, speed, True, 100.5)
      self.assertTrue(z.wide_requested)
      z.request(True, speed, True, 101.2)
      self.assertFalse(z.wide_requested)

  def test_lost_wide_stream_and_new_drive_reset_to_narrow(self):
    z = CameraZoom()
    z.request(True, 4., True, 100.)
    z.update(True, 100.)
    z.update(True, 100.1)
    z.request(True, 4., False, 100.2)
    self.assertFalse(z.wide_requested)
    self.assertFalse(z.use_wide_stream(True, False))
    z.reset()
    self.assertEqual(z.transition, 1.)
    z.request(False, 4., True, 100.3)
    self.assertFalse(z.wide_requested)

  def test_calibrated_crop_matches_at_sensor_handoff(self):
    for device, width, height, narrow_zoom, wide_zoom in (('tici', 2160, 1080, 1.1, 2.), ('mici', 420, 960, .8, 1.05)):
      for sensor in ('ar0231', 'os04c10'):
        config = DEVICE_CAMERAS[device, sensor]
        z = CameraZoom()
        nc = view_frame_from_device_frame @ rot_from_euler([.01, .02, -.015])
        wc = view_frame_from_device_frame @ rot_from_euler([.01, .025, -.01])
        nz, nx, ny = z.framing(False, config, nc, wc, narrow_zoom, wide_zoom, width, height)
        wz, wx, wy = z.framing(True, config, nc, wc, narrow_zoom, wide_zoom, width, height)
        self.assertAlmostEqual(nz * config.narrow_road.focal_length, wz * config.wide_road.focal_length)
        narrow_pixel = np.append(config.narrow_road.intrinsics[:2, 2] + np.array([nx, ny]) / nz, 1.)
        ray = config.wide_road.intrinsics @ wc @ nc.T @ config.narrow_road.intrinsics_inv @ narrow_pixel
        expected = (ray[:2] / ray[2] - config.wide_road.intrinsics[:2, 2]) * wz
        self.assertTrue(np.allclose(expected, [wx, wy], atol=1e-6))
