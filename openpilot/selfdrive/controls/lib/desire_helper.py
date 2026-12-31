from openpilot.cereal import log, custom
from openpilot.common.constants import CV
from openpilot.common.realtime import DT_MDL
from openpilot.sunnypilot.selfdrive.controls.lib.auto_lane_change import AutoLaneChangeController, AutoLaneChangeMode
from openpilot.sunnypilot.selfdrive.controls.lib.lane_turn_desire import LaneTurnController

LaneChangeState = log.LaneChangeState
LaneChangeDirection = log.LaneChangeDirection
TurnDirection = custom.ModelDataV2SP.TurnDirection

# The same blinker means a turn in town and a lane change on faster roads. In between it is only a light, so that neither is taken for the other
TURN_SPEED_MAX = 40 * CV.KPH_TO_MS
LANE_CHANGE_SPEED_MIN = 50 * CV.KPH_TO_MS
ROUTE_SIGNAL_SPEED = TURN_SPEED_MAX        # our own signal for a turn of the route
LANE_CHANGE_TIME_MAX = 10.
LANE_CHANGE_START_TIME = 0.5
NAV_TURN_HOLD = 4.  # s that a turn of the route goes on after the route counts the next one, while the blinker is still on

TURN_DESIRES = {
  TurnDirection.none: log.Desire.none,
  TurnDirection.turnLeft: log.Desire.turnLeft,
  TurnDirection.turnRight: log.Desire.turnRight,
}

class DesireHelper:
  def __init__(self):
    self.lane_change_state = LaneChangeState.off
    self.lane_change_direction = LaneChangeDirection.none
    self.lane_change_timer = 0.0
    self.prev_one_blinker = False
    self.prev_steering_pressed = False
    self.steering_pressed = False
    self.desire = log.Desire.none
    self.alc = AutoLaneChangeController(self)
    self.lane_turn_controller = LaneTurnController(self)
    self.lane_turn_direction = TurnDirection.none
    self.turn_frames = 0
    self.turn_repulse = 98
    self.nav_turn = None
    self.nav_turn_timer = 0.0
    self.overtaking = False

  @staticmethod
  def get_lane_change_direction(CS):
    return LaneChangeDirection.left if CS.leftBlinker else LaneChangeDirection.right

  def update(self, carstate, lateral_active, lane_change_prob, left_edge_detected=False, right_edge_detected=False, nav_turn=None, route_signal=None,
             left_rear=False, right_rear=False, overtake=False):
    """nav_turn: 'left' or 'right' where the route turns, see selfdrive/navigation/route.py
    route_signal: 'left' or 'right' while openpilot itself signals at that turn. It counts for the turn only, never for a lane change
    left_rear, right_rear: a car comes up from behind in that lane. It holds a lane change back like one in the blind spot, but not a turn
    overtake: openpilot changes to the left lane by itself, after its own signal, see auto_overtake.py. It ends when this goes off"""
    self.alc.update_params()
    self.lane_turn_controller.update_params()
    v_ego = carstate.vEgo
    one_blinker = carstate.leftBlinker != carstate.rightBlinker
    below_lane_change_speed = v_ego < LANE_CHANGE_SPEED_MIN
    turn_speed = v_ego < TURN_SPEED_MAX

    # only count steering presses that start after engaging
    self.steering_pressed = lateral_active and carstate.steeringPressed and (self.steering_pressed or not self.prev_steering_pressed)
    self.prev_steering_pressed = carstate.steeringPressed

    # Lane turn controller update
    self.lane_turn_controller.update_lane_turn(blindspot_left=carstate.leftBlindspot, blindspot_right=carstate.rightBlindspot,
                                               left_blinker=carstate.leftBlinker, right_blinker=carstate.rightBlinker, v_ego=v_ego)
    self.lane_turn_direction = self.lane_turn_controller.get_turn_direction()
    # The route only asks for a turn. The go-ahead is the driver's blinker, or our own where he switched on the automatic turn signals
    blinker = ('left' if carstate.leftBlinker else 'right') if one_blinker and lateral_active and turn_speed else None
    if route_signal is not None and lateral_active and v_ego < ROUTE_SIGNAL_SPEED and not (carstate.leftBlinker or carstate.rightBlinker):
      blinker = route_signal
    if nav_turn is not None and nav_turn == blinker:
      self.nav_turn, self.nav_turn_timer = nav_turn, 0.0
    elif nav_turn is not None or blinker != self.nav_turn or self.nav_turn_timer > NAV_TURN_HOLD:
      self.nav_turn = None
    self.nav_turn_timer += DT_MDL
    if self.nav_turn is not None and self.lane_turn_direction == TurnDirection.none:
      if self.nav_turn == 'left' and not carstate.leftBlindspot:
        self.lane_turn_direction = TurnDirection.turnLeft
      elif self.nav_turn == 'right' and not carstate.rightBlindspot:
        self.lane_turn_direction = TurnDirection.turnRight
    if self.lane_change_state == LaneChangeState.laneChangeStarting:
      self.lane_turn_direction = TurnDirection.none  # braking during a lane change does not make a turn of it

    if not lateral_active or self.lane_change_timer > LANE_CHANGE_TIME_MAX or self.alc.lane_change_set_timer == AutoLaneChangeMode.OFF:
      self.lane_change_state = LaneChangeState.off
      self.lane_change_direction = LaneChangeDirection.none
      self.lane_change_timer = 0.0
    else:
      if self.overtaking and self.lane_change_state == LaneChangeState.laneChangeStarting and not overtake:
        self.lane_change_state = LaneChangeState.off
        self.lane_change_direction = LaneChangeDirection.none
        self.lane_change_timer = 0.0

      elif (overtake and not self.overtaking and self.lane_change_state == LaneChangeState.off and not (carstate.leftBlinker or carstate.rightBlinker) and
            not below_lane_change_speed):
        self.lane_change_state = LaneChangeState.laneChangeStarting
        self.lane_change_direction = LaneChangeDirection.left
        self.lane_change_timer = 0.0
        self.overtaking = True

      elif self.lane_change_state == LaneChangeState.off and one_blinker and not self.prev_one_blinker and not below_lane_change_speed:
        self.lane_change_state = LaneChangeState.preLaneChange
        self.lane_change_timer = 0.0
        # Initialize lane change direction to prevent UI alert flicker
        self.lane_change_direction = self.get_lane_change_direction(carstate)

      elif self.lane_change_state == LaneChangeState.preLaneChange:
        # Update lane change direction
        self.lane_change_direction = self.get_lane_change_direction(carstate)

        torque_applied = self.steering_pressed and \
                         ((carstate.steeringTorque > 0 and self.lane_change_direction == LaneChangeDirection.left) or
                          (carstate.steeringTorque < 0 and self.lane_change_direction == LaneChangeDirection.right))

        blindspot_detected = (((carstate.leftBlindspot or left_rear) and self.lane_change_direction == LaneChangeDirection.left) or
                              ((carstate.rightBlindspot or right_rear) and self.lane_change_direction == LaneChangeDirection.right))

        edge_detected = ((left_edge_detected and self.lane_change_direction == LaneChangeDirection.left) or
                         (right_edge_detected and self.lane_change_direction == LaneChangeDirection.right))

        self.alc.update_lane_change(blindspot_detected, edge_detected, carstate.brakePressed, torque_applied)

        if not one_blinker or below_lane_change_speed:
          self.lane_change_state = LaneChangeState.off
          self.lane_change_direction = LaneChangeDirection.none
          self.lane_change_timer = 0.0
        elif (torque_applied or self.alc.auto_lane_change_allowed) and not self.alc.lane_change_blocked:
          self.lane_change_state = LaneChangeState.laneChangeStarting
          self.lane_change_timer = 0.0

      elif self.lane_change_state == LaneChangeState.laneChangeStarting:
        self.lane_change_timer += DT_MDL

        if lane_change_prob < 0.02 and self.lane_change_timer >= LANE_CHANGE_START_TIME:
          self.lane_change_timer = 0.0
          if one_blinker:
            self.lane_change_state = LaneChangeState.preLaneChange
            self.lane_change_direction = self.get_lane_change_direction(carstate)
          else:
            self.lane_change_state = LaneChangeState.off
            self.lane_change_direction = LaneChangeDirection.none

    self.overtaking = self.overtaking and (overtake or self.lane_change_state == LaneChangeState.laneChangeStarting)
    self.prev_one_blinker = one_blinker and lateral_active

    if self.lane_turn_direction != TurnDirection.none:
      self.turn_frames += 1
      self.desire = TURN_DESIRES[self.lane_turn_direction] if self.turn_frames % self.turn_repulse else log.Desire.none
    else:
      self.turn_frames = 0
      self.desire = log.Desire.none
      if self.lane_change_state == LaneChangeState.laneChangeStarting:
        if self.lane_change_direction == LaneChangeDirection.left:
          self.desire = log.Desire.laneChangeLeft
        elif self.lane_change_direction == LaneChangeDirection.right:
          self.desire = log.Desire.laneChangeRight

    self.alc.update_state()
