"""
BluePilot: drive the cluster's BlueCruise lane-change display (CAN FD Fords, 0x4D6 LaneChange_Disp) from
openpilot's own lane change.

Decoded from a stock BlueCruise F-150 route (24574459dd7fb3e0/2024-05-20--11-24-02); see
BlueCruise_LaneChange_CAN_Analysis.docx. The IPMA camera sends the message on its bus at 1 Hz plus a frame on
every change. LaneChgStat_D_Dsply (byte 3 low nibble) steps 4 ready -> 5/6 left/right pending (turn signal,
before steering) -> 7/8 left/right changing -> one 0 frame -> 4 about 50 ms later. LaneChgStat2_D_Dsply
(byte 7) always carries the same value one bit higher. While openpilot steers, stock BlueCruise is off and
the camera sends 0, so the cluster shows nothing.

Byte 1 bits 0/1 (InLaneShiftLeft/Right_B_Dsply) are NOT lane-change availability, as first guessed: they drive
the in-lane shift ("nudge") indicator, the car drawn shifted left/right in its lane, which BlueCruise shows when it
moves over to give a car in the next lane space. Road test 2026-12-01 (Mach-E): setting bit 0 for a car on the
left drew a left nudge, bit 1 for a car on the right a right nudge. Stock set both together during a long curve
on the F-150 route (meaning of both-set unknown). BluePilot passes them through from the camera for now; they are
kept in the DBC and fordcan_ext.lane_change_disp_values(shift_left, shift_right) for a future nudge feature
(shift away from the occupied side: car on the right -> shift_left).

Pure logic on plain values: lane-change states/directions are the names of cereal's log.LaneChangeState /
log.LaneChangeDirection, so opendbc needs no openpilot imports.
"""

MPH_TO_MS = 0.44704
MIN_SPEED = 20 * MPH_TO_MS        # m/s: LANE_CHANGE_SPEED_MIN in selfdrive/controls/lib/desire_helper.py
MIN_SPEED_HYST = 1 * MPH_TO_MS    # m/s: arrows drop below 19 mph, come back at 20

OFF = 0
READY = 4
PENDING = {'left': 5, 'right': 6}
CHANGING = {'left': 7, 'right': 8}
CHANGING_STATES = ('laneChangeStarting', 'laneChangeFinishing')
CLEAR_FRAMES = 5                  # 100 Hz frames of 0 between "changing" and "ready", as stock (~50 ms)


def display_state(lc_state: str, lc_dir: str, available: bool) -> int:
  """LaneChgStat_D_Dsply for an openpilot lane-change state and direction."""
  if lc_state == 'preLaneChange' and lc_dir in PENDING:
    return PENDING[lc_dir]
  if lc_state in CHANGING_STATES and lc_dir in CHANGING:
    return CHANGING[lc_dir]
  return READY if available else OFF


def lane_change_min_speed(pause_enabled: bool, pause_min_speed: float, is_metric: bool) -> float:
  """m/s below which openpilot won't change lanes. With "Disable Auto Lane Change Under Speed"
  (BlinkerPauseLaneChange) on, BlinkerPauseLateral pauses lateral on a blinker below
  BlinkerMinLateralControlSpeed (mph, or km/h when metric), so no lane change can happen there either."""
  if not pause_enabled:
    return MIN_SPEED
  return max(MIN_SPEED, pause_min_speed * (1000 / 3600 if is_metric else MPH_TO_MS))


class LaneChangeDisplay:
  """Per-frame state for the cluster lane-change display while openpilot steers."""

  def __init__(self):
    self.reset()

  def reset(self):
    self.available = False
    self.last_state = OFF
    self.clear_frames = 0

  def update(self, lc_state: str, lc_dir: str, v_ego: float, min_speed: float = MIN_SPEED) -> int:
    """Returns LaneChgStat_D_Dsply. Call only while
    openpilot steers (latActive); call reset() otherwise. min_speed (m/s) is where lane changes become
    possible; see lane_change_min_speed()."""
    min_speed = max(min_speed, MIN_SPEED)
    if self.available:
      self.available = v_ego >= min_speed - MIN_SPEED_HYST
    else:
      self.available = v_ego >= min_speed

    state = display_state(lc_state, lc_dir, self.available)

    # Stock drops to 0 for one frame (~50 ms) when a lane change ends, before going back to ready.
    if self.last_state in CHANGING.values() and state not in CHANGING.values() and state not in PENDING.values():
      self.clear_frames = CLEAR_FRAMES
    self.last_state = state
    if self.clear_frames > 0:
      self.clear_frames -= 1
      state = OFF
    return state
