"""
BluePilot Ford HUD/DM/UI control extension.

Handles driver monitoring message computation, LKAS UI, and ACC UI message
generation with BluePilot-specific features:
  - TJA warning/message from selfdrive state (DM-aware)
  - Hands-free cluster messaging for BlueCruise-equipped vehicles
  - ACC distance bar persistence (4-second send window)
  - Independent left/right lane line display
"""

from opendbc.car import structs
from opendbc.car.ford.values import CarControllerParams, FordFlags
from opendbc.sunnypilot.car.ford import fordcan_ext
from opendbc.sunnypilot.car.ford.lane_change_ui import LaneChangeDisplay, lane_change_min_speed, MIN_SPEED

VisualAlert = structs.CarControl.HUDControl.VisualAlert


def get_dm_state(d_state, main_on):
  """Parse driver monitoring alert type into driver state and disable state.

  Args:
    d_state: Alert type string from selfdriveState (e.g., "preDriverDistracted/softDisable")
    main_on: Whether cruise main is on

  Returns:
    Tuple of (driverState, disableState) strings
  """
  e = d_state.split("/")
  if main_on:
    en = e[0]
    et = e[-1]
  else:
    en = "none"
    et = "none"
  return en, et


def compute_dm_msg_values(ss, hud_control, send_hands_free_cluster_msg, main, standstill=False):
  """Compute TJA message, TJA warning, and hands-off level from driver monitoring state.

  Maps selfdrive state alert types to Ford cluster TJA signals:
    - tja_msg: 0=None, 1=LCA not available
    - tja_warn: 0=None, 1=Cancelled, 3=Resume Control, 4=Right Lane Departure,
                5=Left Lane Departure
    - hands: 0=HandsOn, 1=Level1 (no chime), 2=Level2 (chime)

  Args:
    ss: selfdriveState message (or None)
    hud_control: HUD control with lane departure info
    send_hands_free_cluster_msg: Whether BlueCruise cluster messages are enabled
    main: Whether cruise main is on
    standstill: Whether vehicle is at standstill

  Returns:
    Tuple of (tja_msg, tja_warn, hands)
  """
  tja_msg = 0
  tja_warn = 0
  hands = 0

  if ss:
    driverState, disableState = get_dm_state(ss.alertType, main)
  else:
    driverState, disableState = "none", "none"

  if send_hands_free_cluster_msg:
    if disableState == "noEntry":
      tja_msg = 1  # Lane Centering Assist not available
    elif (driverState in ("driverDistracted", "driverUnresponsive") or
          disableState in ("softDisable", "immediateDisable")):
      tja_warn = 3  # Resume Control
    elif disableState == "userDisable":
      tja_warn = 1  # Cancelled
    elif driverState == "preDriverDistracted":
      hands = 1  # Keep Hands on Steering Wheel (no chime)
    elif driverState == "promptDriverDistracted":
      hands = 2 if not standstill else 1  # chime unless standstill
    elif driverState == "preDriverUnresponsive":
      hands = 1
    elif driverState == "promptDriverUnresponsive":
      hands = 2 if not standstill else 1
    elif hud_control.leftLaneDepart:
      tja_warn = 5  # Left Lane Departure (chime)
    elif hud_control.rightLaneDepart:
      tja_warn = 4  # Right Lane Departure (chime)
    else:
      tja_warn = 0
  else:
    if disableState == "noEntry":
      tja_msg = 1
    elif (driverState in ("driverDistracted", "driverUnresponsive") or
          disableState in ("softDisable", "immediateDisable")):
      tja_warn = 3
    elif disableState == "userDisable":
      tja_warn = 1
    elif driverState in ("preDriverDistracted", "preDriverUnresponsive"):
      hands = 1
    elif driverState in ("promptDriverDistracted", "promptDriverUnresponsive"):
      hands = 2 if not standstill else 1
    else:
      tja_warn = 0

  return tja_msg, tja_warn, hands


NUDGE_ICON_M = 0.05  # BluePilot: show the cluster in-lane shift icon while the nudge offset is above this (m)

class HudExt:
  """
  BluePilot HUD/UI control extension for Ford vehicles.

  Mixed into CarController via multiple inheritance. Manages DM state computation,
  LKAS UI, and ACC UI message generation with BluePilot-specific behavior.
  """

  def __init__(self, CP, CP_SP):
    # DM/HUD state
    self.tja_msg = 0
    self.tja_warn = 0
    self.hands = 0
    self.steer_alert_last = False

    # Feature flags (currently always False — intended for future Params activation)
    self.send_driver_monitor_can_msg = False
    self.send_lane_depart_can_msg = False
    self.send_hands_free_cluster_msg = False
    # BluePilot: show openpilot's lane changes on the cluster's lane-change display (BPLaneChangeCluster)
    self.send_lane_change_cluster_msg = False
    self.lane_change_disp = LaneChangeDisplay()
    self.lane_change_disp_last = None
    self.lane_change_min_speed = MIN_SPEED

    # UI state tracking
    self.fcw_alert_last = False
    self.send_ui_last = False
    self.send_bars_ts_last = 0
    self.send_bars_last = False
    self.lead_distance_bars_last = None
    self.distance_bar_frame = 0
    self.main_on_last = False
    self.lkas_enabled_last = False

  def update_hud_params(self, params, CP):
    """Read HUD-related Params from the UI. Called each frame."""
    self.send_hands_free_cluster_msg = params.get_bool("send_hands_free_cluster_msg")
    # Block hands-free UI on CAN vehicles — only CAN FD supports the cluster message
    if not (CP.flags & FordFlags.CANFD):
      self.send_hands_free_cluster_msg = False
    # Lane changes ride on the BlueCruise cluster UI: only with send_hands_free_cluster_msg (already CAN FD only)
    self.send_lane_change_cluster_msg = self.send_hands_free_cluster_msg and params.get_bool("BPLaneChangeCluster")
    if self.send_lane_change_cluster_msg:
      self.lane_change_min_speed = lane_change_min_speed(
        params.get_bool("BlinkerPauseLaneChange"),
        float(params.get("BlinkerMinLateralControlSpeed", return_default=True) or 0),
        params.get_bool("IsMetric"))

  def update_dm(self, hud_control, main_on, standstill, frame):
    """Compute DM state (TJA message, TJA warning, hands-off level).

    Called each frame. Updates self.tja_msg, self.tja_warn, self.hands.

    Args:
      hud_control: HUD control with lane departure info
      main_on: Whether cruise main is on
      standstill: Whether vehicle is at standstill
      frame: Current frame number
    """
    if self.send_driver_monitor_can_msg:
      # Compute from selfdrive state at ACC_UI rate (5Hz)
      if (frame % CarControllerParams.ACC_UI_STEP) == 0:
        self.tja_msg, self.tja_warn, self.hands = compute_dm_msg_values(
          self.ss, hud_control, self.send_hands_free_cluster_msg, main_on, standstill)
    else:
      # Simple steer_alert → hands mapping
      steer_alert = hud_control.visualAlert in (VisualAlert.steerRequired, VisualAlert.ldw)
      self.hands = 1 if steer_alert else 0

  def update_hud(self, CC, CS, hud_control, main_on, fcw_alert, frame, packer, CAN, CP):
    """Generate LKAS UI and ACC UI CAN messages.

    Called each frame from CarController.update() after DM state is computed.

    Args:
      CC: CarControl
      CS: CarState
      hud_control: HUD control data
      main_on: Whether cruise main is on
      fcw_alert: Forward collision warning active
      frame: Current frame number
      packer: CAN packer
      CAN: Ford CAN bus config
      CP: CarParams

    Returns:
      List of CAN sends for UI messages.
    """
    can_sends = []
    steer_alert = hud_control.visualAlert in (VisualAlert.steerRequired, VisualAlert.ldw)
    standstill = CS.out.cruiseState.standstill

    # Determine if UI state changed
    send_ui = ((self.main_on_last != main_on) or
               (self.lkas_enabled_last != CC.latActive) or
               (self.steer_alert_last != steer_alert))

    # LKAS UI msg at 1Hz or if UI state changes
    if (frame % CarControllerParams.LKAS_UI_STEP) == 0 or send_ui:
      can_sends.append(fordcan_ext.create_lkas_ui_msg(
        packer, CAN, main_on, CC.latActive, self.hands, hud_control, CS.lkas_status_stock_values))

    # ACC UI msg at 5Hz or if UI state changes
    send_bars = False
    if hud_control.leadDistanceBars != self.lead_distance_bars_last:
      send_ui = True
      send_bars = True

    # Keep sending bars for 4 seconds (400 frames at 100Hz)
    if not self.send_bars_last and send_bars:
      self.send_bars_ts_last = frame
      self.distance_bar_frame = frame

    if self.send_bars_ts_last > 0 and (frame - self.send_bars_ts_last) <= 400:
      send_ui = True
      send_bars = True

    if (frame % CarControllerParams.ACC_UI_STEP) == 0 or send_ui:
      can_sends.append(fordcan_ext.create_acc_ui_msg(
        packer, CAN, CP, main_on, CC.latActive, fcw_alert, standstill,
        hud_control, CS.acc_tja_status_stock_values,
        self.send_hands_free_cluster_msg, send_ui, send_bars,
        self.tja_warn, self.tja_msg))

    can_sends.extend(self.update_lane_change_ui(CC, CS, frame, packer, CAN, CP))

    # Update state for next frame
    self.main_on_last = main_on
    self.send_ui_last = send_ui
    self.send_bars_last = send_bars
    self.lkas_enabled_last = CC.latActive
    self.steer_alert_last = steer_alert
    self.fcw_alert_last = fcw_alert
    self.lead_distance_bars_last = hud_control.leadDistanceBars

    return can_sends

  def update_lane_change_ui(self, CC, CS, frame, packer, CAN, CP):
    """Cluster lane-change display (0x4D6, CAN FD only).

    The panda blocks the camera's copy of 0x4D6 (check_relay), so we always send one: the camera's frame
    unchanged unless BPLaneChangeCluster and send_hands_free_cluster_msg are on and openpilot steers, when
    lane_change_ui.py sets the lane-change
    state, and unless the BluePilot in-lane nudge is moving the car, when the in-lane shift bits show which way.
    Sent at 1 Hz and on any change, as the camera does; nothing until the camera's first frame, so the bits we pass
    through are always real.
    """
    if not (CP.flags & FordFlags.CANFD) or not CS.lane_change_disp_seen:
      return []

    state = None
    if self.send_lane_change_cluster_msg and CC.latActive:
      meta = self.model.meta if getattr(self, "model", None) is not None else None
      lc_state = str(meta.laneChangeState) if meta is not None else 'off'
      lc_dir = str(meta.laneChangeDirection) if meta is not None else 'none'
      state = self.lane_change_disp.update(lc_state, lc_dir, CS.out.vEgo, self.lane_change_min_speed)
    else:
      self.lane_change_disp.reset()

    # In-lane shift (nudge) bits: the camera's, unless the BluePilot in-lane nudge is on and moving the car
    # (laneNudgeBP from radard_bp; offset left-positive): then the icon shows the car shifted the way we move.
    shift_left = shift_right = None
    sm = getattr(self, "sm", None)
    if CC.latActive and sm is not None and getattr(sm, 'seen', {}).get('laneNudgeBP', False):
      ln = sm['laneNudgeBP']
      if ln.enabled and sm.alive['laneNudgeBP'] and abs(ln.offset) > NUDGE_ICON_M:
        shift_left, shift_right = int(ln.offset > 0), int(ln.offset < 0)
    values = fordcan_ext.lane_change_disp_values(CS.lane_change_disp_stock_values, state, shift_left, shift_right)
    if (frame % CarControllerParams.LKAS_UI_STEP) == 0 or values != self.lane_change_disp_last:
      self.lane_change_disp_last = values
      return [fordcan_ext.create_lane_change_ui_msg(packer, CAN, values)]
    return []
