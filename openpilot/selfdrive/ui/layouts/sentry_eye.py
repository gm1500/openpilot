import math
import time
from functools import lru_cache
import raylib_nb as rl

from openpilot.selfdrive.ui.ui_state import ui_state, device
from openpilot.system.ui.lib.sentry_glow import draw_sentry_eye
from openpilot.system.ui.widgets import Widget


def draw_glow(center, radius, inner, outer):
  rl.draw_circle_gradient(center, radius, inner, outer)


def draw_sentry_bloom(center, scale, glow):
  # Source-only previews remain usable before the native SCons target is built.
  for i in range(12):
    rl.draw_ring(center, (44+4*i)*scale, (48+4*i)*scale, 0, 360, 96,
                 rl.Color(255, 0, 0, int(145*glow*(1-i/12)**2)))


@lru_cache(maxsize=32)
def ellipse_vertices(radius_x, radius_y):
  # Raylib's screen-space fans use counterclockwise winding. The geometry only
  # changes with display scale; tracking rotates/translates these cached points.
  return tuple((radius_x * math.cos(math.tau * i / 32), radius_y * math.sin(math.tau * i / 32)) for i in range(32, -1, -1))


def draw_ellipse(center, radius_x, radius_y, angle, color):
  """Rounded glass highlights with reusable geometry."""
  rotation = math.radians(angle)
  c, s = math.cos(rotation), math.sin(rotation)
  points = [center]
  for x, y in ellipse_vertices(radius_x, radius_y):
    points.append(rl.Vector2(center.x + c*x - s*y, center.y + s*x + c*y))
  rl.draw_triangle_fan(points, len(points), color)


def eye_target(x, y, camera):
  # Mirror the inward camera. Side windows occupy the outer quarters of its
  # fisheye image, so they should already aim toward the display's edges.
  x = 1-x if camera == 1 else x
  gain = 2.2 if camera == 1 else 1.5
  return max(0., min(1., .5+(x-.5)*gain)), max(0., min(1., .5+(y-.5)*1.4))


class SentryEye(Widget):
  def __init__(self):
    super().__init__()
    self.x = self.y = .5
    self.last = time.monotonic()
    self.was_visible = False
    self.record_until = 0
    self.sound_level = 0.
    self.pulse_phase = 0.
    self.gyro_level = 0.
    self.gyro_phase = 0.

  def _render(self, rect):
    rl.draw_rectangle_rec(rect, rl.BLACK)
    now = time.monotonic()
    elapsed, self.last = now-self.last, now
    dt = min(.1, elapsed)
    if not device.sentry_eye_visible:
      self.was_visible = False
      self.x = self.y = .5
      self.sound_level = 0.
      self.pulse_phase = 0.
      self.gyro_level = 0.
      self.gyro_phase = 0.
      return
    state = ui_state.sm['sentryState']
    motion = state.motion and state.motionCamera in (1, 2)
    new_event = self.record_until <= now*1e9 < state.recordUntilMonoTime
    self.record_until = state.recordUntilMonoTime
    # Sleeping screens may stop rendering entirely, so also detect a render gap.
    # A sound/IMU hit has no bearing: begin at the exact center, not the previous
    # subject's location. Once a subject appears, retain normal smooth tracking.
    if not self.was_visible or elapsed > 1. or (new_event and not motion):
      self.x = self.y = .5
      self.sound_level = 0.
      self.pulse_phase = 0.
      self.gyro_level = 0.
      self.gyro_phase = 0.
    self.was_visible = True
    if motion:
      x, y = eye_target(state.motionX, state.motionY, state.motionCamera)
      self.x += (x-self.x)*min(1., dt*5)
      self.y += (y-self.y)*min(1., dt*5)
    fade = max(0., min(1., (device.sentry_motion_until-now)/.5))
    level = state.soundLevel if math.isfinite(state.soundLevel) else 0.
    level = max(0., min(1., level))
    self.sound_level += (level-self.sound_level)*(1-math.exp(-max(0., dt)/(.04 if level > self.sound_level else .25)))
    self.pulse_phase = (self.pulse_phase+max(0., dt)*math.tau*(1.4+1.6*self.sound_level)) % math.tau
    pulse = .75+.25*math.sin(self.pulse_phase)
    gyro = float(state.gyroActive)
    self.gyro_level += (gyro-self.gyro_level)*(1-math.exp(-max(0., dt)/(.04 if gyro > self.gyro_level else .2)))
    self.gyro_phase = (self.gyro_phase+max(0., dt)*math.tau*4.) % math.tau
    gyro_pulse = .65+.35*math.sin(self.gyro_phase)
    glow = max(self.sound_level*pulse, self.gyro_level*gyro_pulse)*fade
    scale = min(4., rect.width/190, rect.height/190)
    # The gyro halo nearly spans the screen's short dimension. Clamp to its
    # maximum extent, independent of pulse phase, so the eye does not wobble.
    margin = 95*scale+self.gyro_level*max(0., .48*min(rect.width, rect.height)-95*scale)
    center = rl.Vector2(rect.x+margin+self.x*max(0, rect.width-2*margin), rect.y+margin+self.y*max(0, rect.height-2*margin))
    gyro_radius = margin*(.82+.18*gyro_pulse) if self.gyro_level > .005 else 0.
    gyro_alpha = int(225*self.gyro_level*gyro_pulse*fade) if gyro_radius else 0
    if not draw_sentry_eye(rect, center, scale, fade, glow, gyro_radius, gyro_alpha):
      if gyro_radius:
        draw_glow(center, gyro_radius, rl.Color(255, 0, 0, gyro_alpha), rl.BLANK)
      draw_glow(center, 95*scale, rl.Color(130, 0, 0, int(110*fade)), rl.BLANK)
      if glow > .005:
        draw_sentry_bloom(center, scale, glow)
      rl.draw_circle_v(center, 44*scale, rl.Color(18, 5, 5, int(255*fade)))
      rl.draw_ring(center, 42*scale, 44*scale, 0, 360, 64,
                   rl.Color(int(110+145*glow), int(40*(1-glow)), int(40*(1-glow)), int(180*fade+75*glow)))
      draw_glow(center, 35*scale, rl.Color(255, 65, 25, int(255*fade)), rl.Color(75, 0, 0, int(255*fade)))
      draw_glow(center, 16*scale, rl.Color(255, 190, 130, int(255*fade)), rl.Color(220, 0, 0, int(120*fade)))
    # Rotate three lights together along the upper glass. A fixed radius and
    # angular spacing make them sweep around the lens rather than slide over it.
    # The virtual overhead light changes the arc's angle with screen position.
    light_x = .5-(center.x-rect.x)/max(rect.width, 1)
    light_y = 1.+.6*(.5-(center.y-rect.y)/max(rect.height, 1))
    rotation = max(-6., min(6., .3*math.degrees(math.atan2(light_x, light_y))))
    for base_angle, rx, ry in ((-36., 4.4, 2.2), (0., 5.2, 2.4), (36., 4.4, 2.2)):
      angle = base_angle+rotation
      offset_x = 29.*math.sin(math.radians(angle))
      offset_y = -29.*math.cos(math.radians(angle))
      highlight = rl.Vector2(center.x+offset_x*scale, center.y+offset_y*scale)
      draw_ellipse(highlight, (rx+1.3)*scale, (ry+1.)*scale, angle, rl.Color(255, 185, 170, int(40*fade)))
      draw_ellipse(highlight, rx*scale, ry*scale, angle, rl.Color(255, 235, 230, int(170*fade)))
