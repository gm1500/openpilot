from openpilot.cereal import log
from openpilot.common.constants import CV
from openpilot.common.realtime import DT_MDL

LaneChangeState = log.LaneChangeState
LaneChangeDirection = log.LaneChangeDirection

LANE_CHANGE_SPEED_MIN = 20 * CV.MPH_TO_MS
LANE_CHANGE_TIME_MAX = 10.
LANE_CHANGE_START_TIME = 0.5

class DesireHelper:
  def __init__(self):
    self.lane_change_state = LaneChangeState.off
    self.lane_change_direction = LaneChangeDirection.none
    self.lane_change_timer = 0.0
    self.prev_one_blinker = False
    self.nudgeless_armed = False
    self.nudgeless_start = False
    self.prev_steering_pressed = False
    self.steering_pressed = False
    self.desire = log.Desire.none

  @staticmethod
  def get_lane_change_direction(CS):
    return LaneChangeDirection.left if CS.leftBlinker else LaneChangeDirection.right

  @staticmethod
  def _enabled(lateral_active, cruise_enabled, nudgeless, aol_nudgeless):
    return lateral_active and (cruise_enabled or (nudgeless and aol_nudgeless))

  @staticmethod
  def _blocked(carstate):
    blindspot = carstate.leftBlindspot if carstate.leftBlinker else carstate.rightBlindspot
    opposing = carstate.steeringPressed and (carstate.steeringTorque < 0 if carstate.leftBlinker else carstate.steeringTorque > 0)
    return blindspot, opposing

  def prepare_model_desire(self, carstate, lateral_active, *, cruise_enabled, nudgeless=False, aol_nudgeless=False):
    # Clear permission before inference too, including frames without a model
    # output, so a disabled maneuver cannot leave a stale desire pulse behind.
    allowed = self._enabled(lateral_active, cruise_enabled, nudgeless, aol_nudgeless)
    if self.nudgeless_start:
      # The first model pulse is one frame after the decision. Recheck this
      # frame's signal and blind spot before sending it.
      allowed = (allowed and nudgeless and carstate.vEgo >= LANE_CHANGE_SPEED_MIN and
                 carstate.leftBlinker != carstate.rightBlinker and self.get_lane_change_direction(carstate) == self.lane_change_direction and
                 not any(self._blocked(carstate)))
    if not allowed:
      self.update(carstate, False, 1.)
    return self.desire

  def update(self, carstate, lateral_active, lane_change_prob, *, cruise_enabled=True, nudgeless=False, aol_nudgeless=False):
    v_ego = carstate.vEgo
    one_blinker = carstate.leftBlinker != carstate.rightBlinker
    above_min_speed = v_ego >= LANE_CHANGE_SPEED_MIN

    lane_change_enabled = self._enabled(lateral_active, cruise_enabled, nudgeless, aol_nudgeless)
    self.nudgeless_start = False

    # Only count steering presses that start after lane changes become available.
    self.steering_pressed = lane_change_enabled and carstate.steeringPressed and (self.steering_pressed or not self.prev_steering_pressed)
    self.prev_steering_pressed = carstate.steeringPressed

    # A signal already on at engagement, a mode change, or the end of a
    # maneuver is never permission for a new automatic lane change.
    if not lane_change_enabled or not nudgeless or (carstate.leftBlinker and carstate.rightBlinker):
      self.nudgeless_armed = False
    elif not one_blinker:
      self.nudgeless_armed = True

    direction = self.get_lane_change_direction(carstate)
    blindspot_detected, opposing = self._blocked(carstate)

    if not lane_change_enabled or self.lane_change_timer > LANE_CHANGE_TIME_MAX:
      self.lane_change_state = LaneChangeState.off
      self.lane_change_direction = LaneChangeDirection.none
      self.lane_change_timer = 0.0
    else:
      if (self.lane_change_state == LaneChangeState.off and one_blinker and not self.prev_one_blinker and above_min_speed
          and (not nudgeless or self.nudgeless_armed)):
        self.lane_change_state = LaneChangeState.preLaneChange
        self.lane_change_timer = 0.0
        # Initialize lane change direction to prevent UI alert flicker
        self.lane_change_direction = direction
        if blindspot_detected or opposing:
          self.nudgeless_armed = False

      elif self.lane_change_state == LaneChangeState.preLaneChange:
        # Keep showing the blocked warning while occupied, but do not queue
        # an automatic merge for later when the blind spot clears.
        if one_blinker and (blindspot_detected or opposing or direction != self.lane_change_direction):
          self.nudgeless_armed = False
        self.lane_change_direction = direction

        torque_applied = self.steering_pressed and \
                         ((carstate.steeringTorque > 0 and self.lane_change_direction == LaneChangeDirection.left) or
                          (carstate.steeringTorque < 0 and self.lane_change_direction == LaneChangeDirection.right))

        if not one_blinker or not above_min_speed or (nudgeless and not self.nudgeless_armed and not blindspot_detected):
          self.lane_change_state = LaneChangeState.off
          self.lane_change_direction = LaneChangeDirection.none
          self.lane_change_timer = 0.0
        elif (torque_applied or self.nudgeless_armed) and not blindspot_detected:
          self.nudgeless_start = self.nudgeless_armed
          self.nudgeless_armed = False
          self.lane_change_state = LaneChangeState.laneChangeStarting
          self.lane_change_timer = 0.0

      elif self.lane_change_state == LaneChangeState.laneChangeStarting:
        self.lane_change_timer += DT_MDL

        if lane_change_prob < 0.02 and self.lane_change_timer >= LANE_CHANGE_START_TIME:
          self.lane_change_timer = 0.0
          if one_blinker and not nudgeless:
            self.lane_change_state = LaneChangeState.preLaneChange
            self.lane_change_direction = direction
          else:
            self.lane_change_state = LaneChangeState.off
            self.lane_change_direction = LaneChangeDirection.none

    self.prev_one_blinker = one_blinker and lane_change_enabled

    self.desire = log.Desire.none
    if self.lane_change_state == LaneChangeState.laneChangeStarting:
      if self.lane_change_direction == LaneChangeDirection.left:
        self.desire = log.Desire.laneChangeLeft
      elif self.lane_change_direction == LaneChangeDirection.right:
        self.desire = log.Desire.laneChangeRight
