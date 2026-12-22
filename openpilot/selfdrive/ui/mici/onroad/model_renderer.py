import time
import numpy as np
import raylib_nb as rl
from openpilot.cereal import log
from openpilot.common.filter_simple import FirstOrderFilter
from openpilot.selfdrive.controls.radard import RADAR_TO_CAMERA
from openpilot.selfdrive.locationd.calibrationd import HEIGHT_INIT
from openpilot.selfdrive.ui.ui_state import ui_state, UIStatus
from openpilot.selfdrive.ui.mici.onroad import blend_colors
from openpilot.selfdrive.ui.mici.onroad.status import StatusFade
from openpilot.selfdrive.ui.onroad.model_renderer import ModelRenderer as BaseModelRenderer, LeadVehicle, CLIP_MARGIN, MAX_DRAW_DISTANCE, STOCK_PATH_GRADIENT
from openpilot.selfdrive.ui.onroad.overlay_style import STOCK_ORANGE, PAINT_GREEN, lane_policy_colors
from openpilot.system.ui.lib.application import gui_app
from openpilot.system.ui.lib.polygon import Gradient, draw_polygon

STOP_BAR_LENGTH = 10.0  # px
LANE_EDGES = (-1.8, 1.8)  # m, a 3.6 m lane for a stop bar without lane lines
LANE_LINE_PROB = 0.5

STOP_SPEED = 1.0  # m/s, planned speed that counts as stopping
STOP_APPEAR_DISTANCE = (8.0, 50.0)  # m
STOP_LEAD_MARGIN = 15.0  # m, a lead this close past the stop is what it's stopping for

LANE_LINE_COLORS = {
  UIStatus.DISENGAGED: rl.Color(200, 200, 200, 255),
  UIStatus.OVERRIDE: rl.Color(255, 255, 255, 255),
  UIStatus.ENGAGED: rl.Color(0, 255, 64, 255),
}


def _faded(gradient: Gradient, alpha: float) -> Gradient:
  if alpha >= 1:
    return gradient
  return Gradient(gradient.start, gradient.end, [rl.Color(c.r, c.g, c.b, round(c.a * alpha)) for c in gradient.colors], gradient.stops)


class StopPoint:
  """Where the model plans to stop with no lead to stop behind, e.g. at a stop sign or red light"""
  def __init__(self):
    self.bar = np.empty((0, 2), dtype=np.float32)
    self.d = 0.0
    self.planned_d: float | None = None
    self.visible = False
    # the planned stop comes and goes frame to frame, so it needs to persist before showing and before hiding
    self._planning, self._planning_filter = False, FirstOrderFilter(0.0, 0.3, 1 / gui_app.target_fps)
    self._behind_lead, self._behind_lead_filter = False, FirstOrderFilter(0.0, 0.3, 1 / gui_app.target_fps)
    # lateral offsets of the bar's edges from the path, at the lane lines
    self.edges = [FirstOrderFilter(y, 0.2, 1 / gui_app.target_fps, initialized=False) for y in LANE_EDGES]
    self.fade_filter = FirstOrderFilter(0.0, 0.1, 1 / gui_app.target_fps)

  def update(self, model, model_updated: bool, v_ego: float, lead_distances: list[float]) -> bool:
    # the stop point is fixed on the road, so move it with the car between model frames
    self.d = max(self.d - v_ego / gui_app.target_fps, 0.0)
    if model_updated:
      self.planned_d = self._get_planned_stop(model)
      if self.planned_d is not None:
        self.d = self.d + 0.3 * (self.planned_d - self.d) if self.visible else self.planned_d

    self._planning = hysteresis(self._planning_filter.update(self.planned_d is not None), self._planning, 0.6, 0.2)
    # A real lead takes precedence over the planned stop.
    behind_lead = any(d < self.d + RADAR_TO_CAMERA + STOP_LEAD_MARGIN for d in lead_distances)
    self._behind_lead = hysteresis(self._behind_lead_filter.update(behind_lead), self._behind_lead, 0.6, 0.1)
    # appear out ahead, not right in front of the car while creeping or stopped,
    # and not so far out that a lead to stop behind may not be detected yet
    appear = STOP_APPEAR_DISTANCE[0] < self.d < STOP_APPEAR_DISTANCE[1]
    self.visible = self._planning and not self._behind_lead and (self.visible or appear)
    return self.visible

  @staticmethod
  def _get_planned_stop(model) -> float | None:
    vx, px = np.array(model.velocity.x), np.array(model.position.x)
    stopped = np.flatnonzero(vx < STOP_SPEED)
    if not stopped.size or len(vx) != len(px):
      return None
    i = stopped[0]
    return 0.0 if i == 0 else float(np.interp(STOP_SPEED, vx[[i, i - 1]], px[[i, i - 1]]))


def hysteresis(x: float, state: bool, on: float, off: float) -> bool:
  return x > on or (state and x > off)


class ModelRenderer(BaseModelRenderer):
  LANE_LINE_WIDTHS = (0.12, 0.16, 0.16, 0.16)
  ROAD_EDGE_WIDTH = 0.16

  def __init__(self):
    super().__init__()
    self._stop_point = StopPoint()
    self.has_lead = False
    self._torque_filter = FirstOrderFilter(0, 0.1, 1 / gui_app.target_fps)
    self._status = StatusFade(0.1)
    self._visible = 0.0

  def _draw_offset(self) -> np.ndarray:
    # car space transform maps to rect-origin space
    return np.array([self._rect.x, self._rect.y], dtype=np.float32)

  def _render(self, rect: rl.Rectangle):
    sm = ui_state.sm
    self.has_lead = False

    self._torque_filter.update(-ui_state.sm['carOutput'].actuatorsOutput.torque)

    # Check if data is up-to-date
    if not ui_state.received_since_started("extrinsicsCalibration") or not ui_state.received_since_started("modelV2"):
      return

    # Set up clipping region
    self._clip_region = rl.Rectangle(
      rect.x - CLIP_MARGIN, rect.y - CLIP_MARGIN, rect.width + 2 * CLIP_MARGIN, rect.height + 2 * CLIP_MARGIN
    )

    # Update state
    extrinsics_calibration = sm['extrinsicsCalibration']
    self._path_offset_z = extrinsics_calibration.height[0] if extrinsics_calibration.height else HEIGHT_INIT[0]

    model = sm['modelV2']
    radar_state = sm['radarState'] if sm.valid['radarState'] else None
    lead_one = radar_state.leadOne if radar_state else None
    render_lead_indicator = ui_state.has_longitudinal_control and radar_state is not None

    # Update model data when needed
    model_updated = sm.updated['modelV2']
    if model_updated or sm.updated['radarState'] or self._transform_dirty:
      if model_updated:
        self._update_raw_points(model)

      path_x_array = self._path.raw_points[:, 0]
      if path_x_array.size == 0:
        return

      self._update_model(lead_one, path_x_array)
      self._transform_dirty = False

    # lane lines and path fade out while disengaged
    self._visible = 1 - self._status.weight(UIStatus.DISENGAGED)
    if self._visible > 1e-2:
      self._draw_lane_lines()
      self._draw_path()

    if render_lead_indicator:
      self._update_markers(sm)
      self._draw_lead_indicator()
    else:
      self._stop_point = StopPoint()

  def _update_markers(self, sm):
    plan = sm['longitudinalPlan']
    ss, cs = sm['selfdriveState'], sm['carState']
    if plan.longitudinalPlanSource == log.LongitudinalPlan.LongitudinalPlanSource.e2e and len(sm['modelV2'].leadsV3) > 1:
      leads = [(lead.prob > 0.5, lead.x[0], -lead.y[0], lead.v[0] - cs.vEgo if lead.v else 0.)
               if lead.x and lead.y else (False, 0., 0., 0.) for lead in list(sm['modelV2'].leadsV3)[:2]]
    else:
      radar = sm['radarState']
      leads = [(lead.present, lead.dRel + RADAR_TO_CAMERA, lead.yRel, lead.vRel) for lead in (radar.leadOne, radar.leadTwo)]

    # both leads can be the same vehicle
    if leads[0][0] and abs(leads[1][1] - leads[0][1]) < 3.0:
      leads[1] = (False, 0.0, 0.0, 0.0)
    # braking disengages without making openpilot unavailable
    available = ss.enabled or ss.engageable or cs.brakePressed
    self.has_lead = available and (leads[0][0] or leads[1][0])

    lane = self._path.raw_points
    opacity = 0.8 - 0.4 * self._status.weight(UIStatus.DISENGAGED)
    self._lead_vehicles = [LeadVehicle(), LeadVehicle()]
    for i, (present, d_rel, y_rel, v_rel) in enumerate(leads):
      if available and present and 0. < d_rel < MAX_DRAW_DISTANCE and len(lane):
        z = np.interp(d_rel, lane[:, 0], lane[:, 2]) + self._path_offset_z
        point = self._map_to_screen(d_rel, -y_rel, z)
        if point is not None:
          # Keep the indicator above Mici's lower fade and steering torque bar.
          x, y = point + self._draw_offset()
          y = min(y, self._rect.y + self._rect.height - 72.)
          self._lead_vehicles[i] = self._update_lead_vehicle(d_rel, v_rel, (x, y), self._rect, scale=.5)

    # the radar is at the front of the car, which is what stops at the planned stop
    lead_distances = [d_rel for present, d_rel, _, _ in leads if present]
    planning_stop = self._stop_point.update(sm['modelV2'], sm.updated['modelV2'], cs.vEgo, lead_distances)
    d_stop = self._stop_point.d + RADAR_TO_CAMERA
    visible = available and planning_stop and d_stop < MAX_DRAW_DISTANCE and len(lane) > 0
    self._stop_point.fade_filter.update(opacity + 0.2 if visible else 0.0)
    if visible:
      # a planned stop spans the lane instead of a car
      path_y = np.interp(d_stop, lane[:, 0], lane[:, 1])
      edges = []
      for f, ll, prob, default in zip(self._stop_point.edges, self._lane_lines[1:3], self._lane_line_probs[1:3], LANE_EDGES, strict=True):
        line = ll.raw_points
        y = np.interp(d_stop, line[:, 0], line[:, 1]) - path_y if prob > LANE_LINE_PROB and len(line) else default
        edges.append(f.update(y))
      self._stop_point.bar = self._get_stop_bar(lane, d_stop, edges)

  def _get_stop_bar(self, lane, d_rel, edges):
    x = np.array([d_rel, d_rel - min(6.0, 0.25 * d_rel)])
    y = np.interp(x, lane[:, 0], lane[:, 1]) - np.interp(d_rel, lane[:, 0], lane[:, 1])
    z = np.interp(x, self._path.raw_points[:, 0], self._path.raw_points[:, 2]) + self._path_offset_z
    corners = np.vstack((np.column_stack((x, y + edges[0], z)), np.column_stack((x, y + edges[1], z))[::-1]))
    pts = self._car_space_transform @ corners.T
    bar = (pts[:2] / pts[2]).T

    far, near = bar[[0, 3]], bar[[1, 2]]
    length = np.linalg.norm(near.mean(axis=0) - far.mean(axis=0))
    bar[[1, 2]] = far + (near - far) * np.clip(length, 3.0, STOP_BAR_LENGTH) / length
    return bar.astype(np.float32)

  def _get_ll_color(self, prob: float, adjacent: bool, left: bool, paint=None):
    alpha = np.clip(prob, 0.0, 0.7) * self._visible
    if adjacent:
      base = self._status.color(LANE_LINE_COLORS)
      color = rl.Color(*(paint or (base.r, base.g, base.b)), int(alpha * 255))

      # turn adjacent lls orange if torque is high
      torque = self._torque_filter.x
      high_torque = abs(torque) > 0.6
      if high_torque and (left == (torque > 0)):
        color = blend_colors(
          color,
          rl.Color(*STOCK_ORANGE, int(alpha * 255)),
          np.interp(abs(torque), [0.6, 0.8], [0.0, 1.0])
        )
    else:
      color = rl.Color(255, 255, 255, int(alpha * 255))

    return color

  def _draw_lane_lines(self):
    """Keep high-torque warnings above lane-centering colors."""
    colors, edge_colors = lane_policy_colors(ui_state, time.monotonic())
    offset = self._draw_offset()

    for i, lane_line in enumerate(self._lane_lines):
      if lane_line.projected_points.size == 0:
        continue

      adjacent = i in (1, 2)
      # Don't apply Mici's engaged green to paint beside a selected road edge.
      paint = (255, 255, 255) if adjacent and edge_colors[i - 1] else colors[i]
      color = self._get_ll_color(float(self._lane_line_probs[i]), adjacent, i in (0, 1), paint)
      self._draw_overlay(lane_line.projected_points + offset, color)

    for i, road_edge in enumerate(self._road_edges):
      if road_edge.projected_points.size == 0:
        continue

      adjacent = edge_colors[i] is not None or self._lane_line_probs[i + 1] < 0.25
      paint = (255, 255, 255) if colors[i + 1] == PAINT_GREEN else edge_colors[i]
      color = self._get_ll_color(float(1.0 - self._road_edge_stds[i]), adjacent, i == 0, paint)
      self._draw_overlay(road_edge.projected_points + offset, color)

  def _draw_path(self):
    if not self._path.projected_points.size:
      return

    path_pts = self._path.projected_points + self._draw_offset()

    if not ui_state.has_longitudinal_control:
      self._draw_overlay(path_pts, gradient=_faded(STOCK_PATH_GRADIENT, self._visible), path=True)
    elif len(self._path_gradient.colors) > 1:
      self._draw_overlay(path_pts, gradient=_faded(self._path_gradient, self._visible), path=True)
    else:
      self._draw_overlay(path_pts, rl.Color(255, 255, 255, round(30 * self._visible)), path=True)

  def _draw_lead_indicator(self):
    super()._draw_lead_indicator()
    stop = self._stop_point
    draw_polygon(self._rect, stop.bar + self._draw_offset(), rl.Color(255, 255, 255, int(255 * stop.fade_filter.x)))
