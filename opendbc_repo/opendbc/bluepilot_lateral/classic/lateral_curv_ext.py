"""
BluePilot Ford lateral curvature extension.

Implements Ford's 4-signal lateral control (curvature, curvature_rate, path_offset, path_angle)
using predicted curvature from modelV2, PID-based lane centering, and laneline-aware path offset.
Held by BluePilotLateral (carcontroller_ext.py) as LateralCurvExt.

Ford uses four signals to control steering:
  - curvature: primary steering command (also used in upstream, limited to 0.02 m^-1)
  - curvature_rate: always 0, like upstream and stock Ford
  - path_offset: lateral offset for lane centering (blends model + laneline data)
  - path_angle: heading angle correction via PID controller

A detailed explanation of Ford's control protocol:
https://www.f150gen14.com/forum/threads/introducing-bluepilot-a-ford-specific-fork-for-comma3x-openpilot.24241/#post-457706
"""

from collections import namedtuple, deque  # a fixed record type, and a fixed-length buffer
from enum import IntEnum  # numbered choices

import numpy as np  # math on arrays
from numpy import clip, interp  # clamp, and table interpolation

from ...car.common.pid import PIDController  # openpilot's PID controller
from ...car import ACCELERATION_DUE_TO_GRAVITY  # gravity
from ...car.lateral import ISO_LATERAL_ACCEL, apply_std_steer_angle_limits  # ISO lateral acceleration, and comma's rate limiter for curvature
from ...car.ford.values import CarControllerParams, FordFlags  # Ford's controller constants and car flags
# BluePilot's rate limits, signal max, and lane-change factor table
from .values import BP_ANGLE_LIMITS, CURVATURE_MAX, LANE_CHANGE_FACTOR_BP, LANE_CHANGE_FACTOR_LOW
from .values import MODEL_T_IDXS  # the model's time axis (0 to 10 s, 33 points)
from ..params.manifest import default, value  # read a setting (or its default)


# the settings curvature mode reads from the UI
# the settings curvature mode reads (params/manifest.py), each kept as an attribute of the same name
CURV_SETTINGS = ("enable_human_turn_detection_curv", "lane_change_factor_high_curv", "pc_blend_ratio_high_C_UI_curv",
                 "pc_blend_ratio_low_C_UI_curv", "enable_lane_positioning_curv", "custom_path_offset_curv",
                 "enable_lane_full_mode_curv", "custom_profile_curv", "LC_PID_gain_UI_curv")


# which mode the user picked
class PrimaryLateralControl(IntEnum):
  curvature = 0  # curvature mode
  angle = 1  # angle mode


# CAN FD lateral-accel cap (match opendbc/car/ford/carcontroller.py apply_ford_curvature_limits)
# road bank assumed: about 3.4 degrees
AVERAGE_ROAD_ROLL = 0.06  # ~3.4 degrees, 6% superelevation
MAX_LATERAL_ACCEL = ISO_LATERAL_ACCEL - (ACCELERATION_DUE_TO_GRAVITY * AVERAGE_ROAD_ROLL)  # CAN FD lateral acceleration cap: 3.0 - 9.81 x 0.06 = ~2.4 m/s^2


# what this strategy returns each frame
# Result namedtuple returned by LateralCurvExt.update()
LateralResult = namedtuple('LateralResult', [
  'apply_curvature',  # the curvature to send (1/m)
  'curvature_rate',  # curvature rate (always 0 here)
  'path_offset',  # path offset (m)
  'path_angle',  # path angle (rad)
  'ramp_type',  # ramp type bits
  'precision_type',  # precision bit (1 precise, 0 comfort)
  'lateralUncertainty',  # requested / achievable curvature, for the torque bar
])


# BluePilot's curvature limits: (1) stay near measured curvature, (2) rate limit, (3) CAN FD lateral accel cap
def apply_ford_curvature_limits_ext(apply_curvature, apply_curvature_last, current_curvature,
                                     v_ego_raw, steering_angle, lat_active, CP):
  """Extended version of apply_ford_curvature_limits that returns
  (apply_curvature, max_curvature, curvature_deviation_limited).

  The max_curvature value is used by _calculate_lateral_uncertainty() for the steering
  torque bar visualization. Stock version returns only apply_curvature.

  curvature_deviation_limited (BluePilot): True when the current_curvature +- CURVATURE_ERROR
  clip below actually constrained the commanded curvature this frame -- i.e. the desired
  maneuver was limited by deviation from measured current curvature, not by rate-of-change
  (apply_std_steer_angle_limits below is a separate limiter with its own telemetry).
  """
  # start with a big number
  max_curvature = 1  # large initial value
  curvature_deviation_limited = False  # start: not clipped

  # No blending at low speed due to lack of torque wind-up and inaccurate current curvature
  if v_ego_raw > 9:  # above 9 m/s (~20 mph) only
    apply_curvature_pre_error_clip = apply_curvature  # remember the value before the clip
    # clamp the command to within CURVATURE_ERROR of the measured curvature
    apply_curvature = np.clip(apply_curvature, current_curvature - CarControllerParams.CURVATURE_ERROR,
                              current_curvature + CarControllerParams.CURVATURE_ERROR)
    curvature_deviation_limited = bool(abs(apply_curvature - apply_curvature_pre_error_clip) > 1e-9)  # did the clamp change it?
    max_curvature = abs(current_curvature) + CarControllerParams.CURVATURE_ERROR  # the most curvature allowed by that clamp, for the torque bar

  # Curvature rate limit after driver torque limit (same inputs/order as apply_ford_curvature_limits)
  apply_curvature_before_std = apply_curvature  # remember the value before the rate limit
  # comma's rate limiter: how fast curvature may change per frame (BluePilot's tables), at this speed
  apply_curvature = apply_std_steer_angle_limits(apply_curvature_before_std, apply_curvature_last, v_ego_raw,
                                                  steering_angle, lat_active, BP_ANGLE_LIMITS)

  # Max one-step envelope for UI: steer_up must use pre-limit curvature (see apply_std_steer_angle_limits)
  # was this frame steering further out (needs the "up" limit) or back in (the "down" limit)?
  steer_up = (apply_curvature_last * apply_curvature_before_std >= 0.0
              and abs(apply_curvature_before_std) > abs(apply_curvature_last))
  rate_limits = BP_ANGLE_LIMITS.ANGLE_RATE_LIMIT_UP if steer_up else BP_ANGLE_LIMITS.ANGLE_RATE_LIMIT_DOWN  # pick the up or down rate table
  std_steer_angle_rate_limit = np.interp(v_ego_raw, rate_limits[0], rate_limits[1])  # the rate limit at this speed
  std_steer_angle_limit = abs(apply_curvature_last) + abs(std_steer_angle_rate_limit)  # the most curvature reachable this frame
  max_curvature = np.minimum(max_curvature, std_steer_angle_limit)  # keep the smaller of the two maxima (for the torque bar)

  # Ford CAN FD lateral acceleration limit (more torque available than CAN)
  if CP.flags & FordFlags.CANFD:  # CAN FD trucks only:
    curvature_accel_limit = MAX_LATERAL_ACCEL / (max(v_ego_raw, 1) ** 2)  # curvature cap from lateral acceleration: a_lat / v^2
    apply_curvature = float(np.clip(apply_curvature, -curvature_accel_limit, curvature_accel_limit))  # clamp to it
    max_curvature = np.minimum(max_curvature, abs(curvature_accel_limit))  # keep the smallest maximum (for the torque bar)

  return apply_curvature, max_curvature, curvature_deviation_limited  # the result, the max (for the UI), and the clip flag


class LateralCurvExt:
  """
  BluePilot lateral control extension for Ford vehicles.

  Held by BluePilotLateral (carcontroller_ext.py), which calls
  update() during the lateral control loop (20Hz) to get the full
  4-signal steering command instead of the upstream curvature-only approach.
  """

  # CURV_SETTINGS, set by name from the manifest in __init__ and update_lateral_params (types as in params/manifest.py)
  enable_human_turn_detection_curv: bool
  lane_change_factor_high_curv: float
  pc_blend_ratio_high_C_UI_curv: float
  pc_blend_ratio_low_C_UI_curv: float
  enable_lane_positioning_curv: bool
  custom_path_offset_curv: float
  enable_lane_full_mode_curv: bool
  custom_profile_curv: int
  LC_PID_gain_UI_curv: float

  # set up the strategy's state and tuning constants
  def __init__(self, inputs, shared):
    # BluePilotLateral's LateralInputs (read) and SharedLateralState (read and written), common to both strategies
    self.inputs = inputs  # shared measurement/inputs tracker
    self.shared = shared  # shared state with angle mode

    # Primary lateral control variable: consumed by BluePilotLateral's lateral dispatch.
    self.primary_lateral_control = PrimaryLateralControl.curvature  # this strategy is "curvature" mode

    # Settings (updated from the host's params each frame), at their defaults until then
    for key in CURV_SETTINGS:  # each setting...
      setattr(self, key, default(key))  # ...starts at its default

    # Precision/ramp control (precision_type is in the shared state)
    self.lateralUncertainty = 0.0  # torque-bar value

    # Predicted curvature blending
    # look 0.2 s ahead in the model's predicted path
    self.curvature_lookup_time = 0.2  # seconds into the future for curvature extraction
    self.pc_blend_ratio = 0.5  # share of predicted vs desired curvature (set every frame)
    # blend breakpoints: straight (0) to gentle curve (0.001 1/m)
    self.pc_blend_ratio_bp = [0.0, 0.001]  # curvature breakpoints (1/m)
    self.pc_blend_ratio_low = 0.40  # blend share on straights (default)
    self.pc_blend_ratio_high = 0.40  # blend share in curves (default)
    # blend share on straights (in use)
    self.pc_blend_ratio_low_C = 0.40   # from UI when custom_profile_curv == 1
    # blend share in curves (in use)
    self.pc_blend_ratio_high_C = 0.40  # from UI when custom_profile_curv == 1

    # Lane change smoothing
    self.lane_change = False  # is a lane change in progress
    self.lane_change_last = False  # was one in progress last frame

    # Post lane change transition
    self.post_lane_change_timer = 0  # frames since the lane change ended
    self.post_lane_change_active = False  # smoothing after a lane change is active
    self.pre_lane_change_values = {'path_angle': 0.0, 'path_offset': 0.0}  # where the smoothed signals start from
    self.max_path_angle_change = 0.00125  # path angle may move this much per frame during post-lane-change smoothing
    self.max_path_offset_change = 0.00125  # path offset may move this much per frame then

    # Human turn detection (the detector is in the shared state, used by both modes)
    self.human_turn = False  # driver's-turn latch output (copied from the shared detector)
    self.post_reset_ramp_active = False  # ramping curvature back in after a reset
    self.reset_steering_last = False  # was steering reset last frame

    # Path offset
    # look 0.2 s ahead for the path offset
    self.path_offset_lookup_time = 0.2  # seconds
    self.min_laneline_confidence_bp = [0.6, 0.8]  # lane line confidence: 0.6 = ignore lane lines, 0.8 = trust them fully

    # PID-based path angle for lane centering
    self.path_angle_filter_samples = 3  # filter length (not used now)
    self.path_angle_deque = deque(maxlen=self.path_angle_filter_samples)  # filter buffer (cleared on reset)
    self.LC_PID_k_p = 0.25  # lane-centering PID proportional gain
    self.LC_PID_k_i = 0.05  # lane-centering PID integral gain
    self.LC_PID_controller = PIDController(k_p=self.LC_PID_k_p, k_i=self.LC_PID_k_i, rate=20)  # the PID loop, running at 20 Hz
    # speed breakpoints for the PID: off below 9 m/s, fully on at 15 m/s
    self.LC_PID_speed_bp = [0.0, 9.0, 15.0]  # m/s
    self.LC_PID_speed_v = [0.0, 0.0, 1.0]  # PID multiplier at those speeds
    # speed breakpoints for the path angle rate limit
    self.LC_path_angle_ROC_bp = [5, 15, 25]  # m/s
    # path angle may change this much per frame (rad) at those speeds
    self.LC_path_angle_ROC_v = [0.003, 0.0015, 0.002]  # match panda limits
    self.LC_path_angle_reset_counter = 0  # frames the driver has been pressing the wheel
    # after 1.5 s of steady driver pressure, reset the PID
    self.LC_path_angle_reset_duration = 1.5  # seconds

    # DBC signal max limits
    self.path_angle_max = 0.5  # path angle signal end of range, rad
    self.path_offset_max = 2.0  # path offset limit, m
    # curvature signal end of range, 1/m
    self.curvature_max = CURVATURE_MAX  # 0.02

    # Previous frame values
    self.path_offset_last = 0.0  # last path offset sent

  # read the settings (every frame)
  def update_lateral_params(self, params):
    """Read lateral-related Params from the UI. Called each frame."""
    for key in CURV_SETTINGS:  # each curvature-mode setting...
      setattr(self, key, value(params, key))  # ...copy its current value

    try:  # read which mode is selected...
      self.primary_lateral_control = PrimaryLateralControl(value(params, "FordPrefLateralControl"))  # ...curvature or angle
    # an unknown value...
    except ValueError:  # a mode other than 0 or 1: curvature mode, the default (#66)
      self.primary_lateral_control = PrimaryLateralControl.curvature  # ...falls back to curvature mode

  # ===== the curvature strategy, every steering frame (20 Hz) =====
  def update(self, CC, CS, actuators, apply_curvature_last, CP):
    """
    Compute lateral steering signals for the current frame.

    Called at 20Hz from BluePilotLateral.step_lateral() when inside the STEER_STEP block.

    Args:
      CC: CarControl with latActive, hudControl
      CS: CarState with vEgoRaw, yawRate, steeringPressed, steeringAngleDeg
      actuators: CC.actuators with desired curvature from planner
      apply_curvature_last: previous frame's applied curvature
      CP: CarParams with flags for CANFD etc.

    Returns:
      LateralResult namedtuple with all signals needed for CAN message construction.
    """
    apply_curvature = 0.0  # defaults for a frame where we don't steer
    path_offset = 0.0  # path offset 0
    path_angle = 0.0  # path angle 0
    reset_steering = 0  # no reset
    ramp_type = 2  # ramp type 2 (fast)
    lateralUncertainty = 0.0  # torque-bar value 0
    curvature_deviation_limited = False  # not clipped

    if CC.latActive:  # ===== openpilot wants to steer =====
      self.shared.precision_type = 1  # precise mode by default
      steeringPressed = CS.out.steeringPressed  # is the driver pressing the wheel
      steeringAngleDeg_PV = CS.out.steeringAngleDeg  # steering wheel angle, degrees

      # user picked the custom tuning profile...
      # Select tuning profile
      if self.custom_profile_curv == 1:
        self.pc_blend_ratio_low_C = self.pc_blend_ratio_low_C_UI_curv  # ...use the UI's blend share on straights
        self.pc_blend_ratio_high_C = self.pc_blend_ratio_high_C_UI_curv  # ...and in curves

      self.pc_blend_ratio_v = [self.pc_blend_ratio_low_C, self.pc_blend_ratio_high_C]  # the two blend shares as a table

      # Current and desired curvature
      current_curvature = self.inputs.get_current_curvature(CS)  # measured curvature now (yaw rate or pinion)
      desired_curvature = actuators.curvature  # openpilot's desired curvature (setpoint)

      # the model output is there and complete...
      # Extract predicted curvature from modelV2
      # ...the model's predicted yaw rate along the path / speed = predicted curvature at each time point
      if self.inputs.model is not None and len(self.inputs.model.orientationRate.z) >= 17:
        curvatures = np.array(self.inputs.model.orientationRate.z) / max(0.01, CS.out.vEgoRaw)  # ...read it 0.2 s ahead
        predicted_curvature = interp(self.curvature_lookup_time, MODEL_T_IDXS, curvatures)  # no model...
      else:  # ...no predicted curvature
        predicted_curvature = 0.0

      # blend share for this much curvature
      # Blend predicted and desired curvature
      # requested = share x predicted + (1 - share) x desired
      self.pc_blend_ratio = interp(abs(desired_curvature), self.pc_blend_ratio_bp, self.pc_blend_ratio_v)
      requested_curvature = (predicted_curvature * self.pc_blend_ratio) + (desired_curvature * (1 - self.pc_blend_ratio))

      # model available...
      # Lane change detection
      if self.inputs.model is not None:  # ...lane change states 1-3 = starting / changing / finishing
        self.lane_change = self.inputs.model.meta.laneChangeState in (1, 2, 3)  # (no model)
      else:  # ...no lane change
        self.lane_change = False

      # lane-change factor: 0.95 at low speed, the UI's value at highway speed
      # Lane change curvature smoothing
      lane_change_factor = interp(CS.out.vEgoRaw, LANE_CHANGE_FACTOR_BP,
                                   [LANE_CHANGE_FACTOR_LOW, self.lane_change_factor_high_curv])
# lane change in progress:

      if self.lane_change and self.inputs.model is not None:  # changing left and the request is to the left...
        if self.inputs.model.meta.laneChangeDirection == 1 and requested_curvature < 0:  # ...soften it by the factor
          requested_curvature *= lane_change_factor  # ...comfort mode
          self.shared.precision_type = 0  # changing right and the request is to the right...
        elif self.inputs.model.meta.laneChangeDirection == 2 and requested_curvature > 0:  # ...soften it
          requested_curvature *= lane_change_factor  # ...comfort mode
          self.shared.precision_type = 0

      # driver's-turn latch: hands on past 45 degrees for 1.5 s (if the toggle is on)
      # Human turn: sustained hands-on + large angle (not just a nudge) — see HumanTurnDetector
      self.human_turn = self.shared.human_turn_detector.update(
        self.enable_human_turn_detection_curv, steeringPressed, steeringAngleDeg_PV)

      # driver's turn, or stopped...
      # Steering reset logic
      if self.human_turn or (CS.out.vEgoRaw < 0.1):  # ...reset steering
        reset_steering = 1  # resetting...
      if reset_steering == 1:  # ...ask for zero curvature
        requested_curvature = 0.0

      # apply the three limits (near-measured clamp, rate limit, CAN FD cap)
      # Apply curvature limits (extended version returning max_curvature)
      apply_curvature, max_curvature, curvature_deviation_limited = apply_ford_curvature_limits_ext(
        requested_curvature, apply_curvature_last, current_curvature,
        CS.out.vEgoRaw, 0, CC.latActive, CP)

      # torque-bar value
      # Lateral uncertainty for torque bar visualization
      lateralUncertainty = self._calculate_lateral_uncertainty(requested_curvature, apply_curvature, max_curvature)

      # Human turn / standstill reset: after apply_ford_curvature_limits_ext (for torque-bar max_curvature),
      # force κ=0 and (below) path_angle=0 on the bus. ford.h accepts that frame (curvature 0 skips the
      # curvature checks), but checks the frames after it as usual: a ramp back that exceeds the rate
      # limit or sits outside the curvature error band is blocked.
      if reset_steering == 1:  # resetting...
        apply_curvature = 0.0  # ...send zero curvature
        self.post_reset_ramp_active = False  # ...and cancel any ramp in progress
      else:  # not resetting:
        # Detect transition from reset to normal
        if self.reset_steering_last and not reset_steering:  # reset just ended...
          self.post_reset_ramp_active = True  # ...start the ramp back in...
          # ...from zero
          apply_curvature_last = 0.0  # Reset to ensure clean ramp from 0

      # ramping back in after a reset:
      # Post-reset ramp: gradually ramp from 0 to avoid safety limit trips
      if self.post_reset_ramp_active:
        apply_curvature = apply_std_steer_angle_limits(  # rate-limit from the last value toward the request (no near-measured clamp during the ramp)
          requested_curvature, apply_curvature_last,
          CS.out.vEgoRaw, 0, CC.latActive, BP_ANGLE_LIMITS)

        curvature_error = abs(requested_curvature - apply_curvature)  # how far from the request we still are
        curvature_threshold = max(abs(requested_curvature) * 0.1, 0.001)  # "close enough" = within 10% of the request or 0.001 1/m
        if curvature_error < curvature_threshold:  # close enough...
          self.post_reset_ramp_active = False  # ...ramp done

      self.reset_steering_last = (reset_steering == 1)  # remember the reset state for next frame

      # model available:
      # Path offset: blend model position with laneline data
      if self.inputs.model is not None:  # the model's lateral position 0.2 s ahead (m)
        # the midpoint between the left and right lane lines right now
        path_offset_position = interp(self.path_offset_lookup_time, MODEL_T_IDXS, self.inputs.model.position.y)
        path_offset_lanelines = (self.inputs.model.laneLines[1].y[0] + self.inputs.model.laneLines[2].y[0]) / 2

        # lane width (right line minus left line)
        # Laneline width tolerance (prevents jumps when lanes merge/diverge)
        # confidence factor from width: 0.81 at 3.75 m wide, 0.59 at 4.25 m
        laneline_width = self.inputs.model.laneLines[2].y[0] + (-self.inputs.model.laneLines[1].y[0])
        laneline_width_tolerance = interp(laneline_width, [3.75, 4.25], [0.81, 0.59])

        # trust in lane lines = lowest of left prob, right prob, width factor
        # Laneline confidence
        laneline_confidence = min(self.inputs.model.laneLineProbs[1], self.inputs.model.laneLineProbs[2], laneline_width_tolerance)  # Lane Full mode off...
        if not self.enable_lane_full_mode_curv:  # ...ignore lane lines
          laneline_confidence = 0.0
# 0..1 scale from confidence (0.6 -> 0, 0.8 -> 1)

        # path offset = blend of model position and lane center, plus the user's in-lane offset
        laneline_path_offset_scale = interp(laneline_confidence, self.min_laneline_confidence_bp, [0.0, 1.0])
        path_offset = ((path_offset_position * (1 - laneline_path_offset_scale)) +
                       (path_offset_lanelines * laneline_path_offset_scale)) + self.custom_path_offset_curv
# lane change...

      # ...no path offset
      # No path offset during lane changes
      if self.lane_change:
        path_offset = 0
# lane-centering PID (ALP): error = path offset x the UI gain / 100

      # PID-based path angle for lane centering
      path_offset_error = path_offset * (self.LC_PID_gain_UI_curv / 100)  # speed factor: off below 9 m/s, full at 15 m/s
      LC_PID_speed_factor = interp(CS.out.vEgoRaw, self.LC_PID_speed_bp, self.LC_PID_speed_v)  # scaled error
      path_offset_error_adj = path_offset_error * LC_PID_speed_factor
# Lane Positioning off...

      if not self.enable_lane_positioning_curv:  # ...no error
        path_offset_error_adj = 0.0
# run the PID: its output is a path angle (rad)

      path_angle_low_c = self.LC_PID_controller.update(path_offset_error_adj)
# Lane Positioning off...

      if not self.enable_lane_positioning_curv:  # ...no path angle
        path_angle_low_c = 0.0  # resetting...
      if reset_steering == 1:  # ...no path angle
        path_angle_low_c = 0.0
# rate-limit path angle for comfort

      # allowed change per frame at this speed
      # Rate limit path angle for comfort
      path_angle_roc = interp(abs(CS.out.vEgoRaw), self.LC_path_angle_ROC_bp, self.LC_path_angle_ROC_v)  # clamp around last frame's path angle
      path_angle_low_c = clip(path_angle_low_c, self.shared.path_angle_last - path_angle_roc, self.shared.path_angle_last + path_angle_roc)

      # driver pressing the wheel...
      # Reset PID if driver applies consistent steering pressure
      if steeringPressed:  # ...count frames
        self.LC_path_angle_reset_counter += 1  # released...
      else:  # ...reset the count
        self.LC_path_angle_reset_counter = 0  # pressing for more than 1.5 s (30 frames)...
      if self.LC_path_angle_reset_counter > self.LC_path_angle_reset_duration * 20:  # ...reset the PID (clear its integral)
        self.LC_PID_controller.reset()
# final path angle is the PID's (high-curvature PID not used)

      path_angle = path_angle_low_c  # path_angle_high_c not used currently

      # smooth the signals for 8 s after a lane change
      # Post lane change transition smoothing
      path_angle, path_offset = self._handle_post_lane_change_transition(path_angle, path_offset)

      # resetting...
      # Final reset handling
      if reset_steering == 1:  # ...path angle 0
        path_angle = 0.0

      # Clip all signals to DBC limits
      # float() is required: numpy's clip returns np.float64, and capnp rejects that type when
      # apply_curvature reaches actuators.curvature via apply_curvature_last in carcontroller.py.
      # clamp curvature to the signal range (+/- 0.02)
      # The cast is exact (both are IEEE 754 doubles), so no output value changes.
      apply_curvature = float(clip(apply_curvature, -self.curvature_max, self.curvature_max))  # clamp path offset to +/- 2 m
      path_offset = float(clip(path_offset, -self.path_offset_max, self.path_offset_max))  # clamp path angle to +/- 0.5 rad
      path_angle = float(clip(path_angle, -self.path_angle_max, self.path_angle_max))

      # path offset is NOT sent (it fought with path angle); it was only used as the PID's input
      # Zero path_offset before CAN send (path_offset and path_angle can conflict, causing discomfort)
      path_offset = 0.0

      # resetting...
      # Ramp type selection
      if reset_steering == 1:  # ...ramp type 3 (immediate)
        # ...clear the filter buffer
        ramp_type = 3  # Immediate
        self.path_angle_deque.clear()  # ...clear the PID
        self.LC_PID_controller.reset()  # normal frame...
      else:  # ...ramp type 2 (fast)
        ramp_type = 2  # Fast
# ===== openpilot not steering =====

    else:
      # zero curvature
      # Lateral control off — zero everything
      apply_curvature = 0.0  # zero offset
      path_offset = 0.0  # zero path angle
      path_angle = 0.0  # clear the filter buffer
      self.path_angle_deque.clear()  # clear the PID
      self.LC_PID_controller.reset()  # ramp type 0
      ramp_type = 0  # torque bar 0
      lateralUncertainty = 0.0

    # remember the torque-bar value
    # Update state for next frame
    self.lateralUncertainty = lateralUncertainty  # remember path offset
    self.path_offset_last = path_offset  # remember path angle (shared with angle mode)
    self.shared.path_angle_last = path_angle
    # BluePilot: did the current_curvature +- CURVATURE_ERROR clip constrain the commanded
    # remember the clip flag for the UI
    # curvature this frame (deviation from measured, not rate-of-change)? The BluePilot UI's deviation flag.
    self.shared.bp_curvature_deviation_limited = curvature_deviation_limited
# hand back every signal

    return LateralResult(
      apply_curvature=apply_curvature,  # curvature
      curvature_rate=0.0,  # always 0, like stock Ford
      path_offset=path_offset,  # path offset (0)
      path_angle=path_angle,  # path angle
      ramp_type=ramp_type,  # ramp type
      precision_type=self.shared.precision_type,  # precision
      lateralUncertainty=lateralUncertainty,  # torque bar
    )

  # after a lane change: rate-limit path angle and path offset back from zero for 160 frames (8 s)
  def _handle_post_lane_change_transition(self, path_angle, path_offset):
    """Smooth transition of control variables after lane change completes.

    Rate-limits path_angle and path_offset back to target values
    over 160 frames (~8 seconds at 20Hz).
    """
    # the lane change just ended...
    # Detect lane change completion (True → False transition)
    if self.lane_change_last and not self.lane_change:  # ...start smoothing
      self.post_lane_change_active = True  # ...from frame 0
      self.post_lane_change_timer = 0  # ...starting from zero
      self.pre_lane_change_values = {'path_angle': 0.0, 'path_offset': 0.0}
# remember for next frame

    self.lane_change_last = self.lane_change
# smoothing active:

    if self.post_lane_change_active:  # count frames
      self.post_lane_change_timer += 1
# path angle may move only max_path_angle_change per frame

      new_path_angle = clip(path_angle,
                            self.pre_lane_change_values['path_angle'] - self.max_path_angle_change,
                            self.pre_lane_change_values['path_angle'] + self.max_path_angle_change)  # path offset likewise
      new_path_offset = clip(path_offset,
                             self.pre_lane_change_values['path_offset'] - self.max_path_offset_change,
                             self.pre_lane_change_values['path_offset'] + self.max_path_offset_change)
# store the new values as the next starting point

      self.pre_lane_change_values = {
        'path_angle': new_path_angle,
        'path_offset': new_path_offset,
      }
# 160 frames done...

      if self.post_lane_change_timer >= 160:  # ...stop smoothing
        self.post_lane_change_active = False
# the smoothed values

      return (new_path_angle, new_path_offset)
# not smoothing: unchanged

    return (path_angle, path_offset)

  # torque-bar value: requested curvature as a share of the most we could command
  def _calculate_lateral_uncertainty(self, requested_curvature, apply_curvature, max_curvature):
    """Compute ratio of requested to max achievable curvature for the torque bar UI."""  # keep max between the command and the signal max
    max_curvature = np.clip(max_curvature, apply_curvature, self.curvature_max)  # requested / max
    return float(requested_curvature / max_curvature)
