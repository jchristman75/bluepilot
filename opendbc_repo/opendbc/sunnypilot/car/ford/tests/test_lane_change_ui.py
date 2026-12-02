"""BluePilot: cluster lane-change display (0x4D6 LaneChange_Disp) -- DBC layout, state mapping, HudExt sending."""
import unittest
from types import SimpleNamespace

from opendbc.can import CANPacker, CANParser
from opendbc.car.ford.values import CarControllerParams, FordFlags
from opendbc.sunnypilot.car.ford import fordcan_ext
from opendbc.sunnypilot.car.ford.hud_ext import HudExt
from opendbc.sunnypilot.car.ford.lane_change_ui import (CLEAR_FRAMES, MIN_SPEED, MPH_TO_MS, LaneChangeDisplay,
                                                        display_state, lane_change_min_speed)

DBC = 'ford_lincoln_base_pt'
ADDR = 0x4D6

# Every distinct 0x4D6 frame on the stock BlueCruise F-150 route (24574459dd7fb3e0/2024-05-20--11-24-02)
# and the Mach-E with BluePilot steering (route 000005ef).
F150_FRAMES = ['0000a60400401008', '0003a60400401008', '0000a60800401010', '0000a6070040100e',
               '0000a6060040100c', '0000a60000401000', '0000a6050040100a']
MACHE_FRAMES = ['0000a60000400000']
HIGHWAY = 30.0


def parse(hexes):
  """Stock values per frame, as CarState sees them."""
  cp = CANParser(DBC, [('LaneChange_Disp', float('nan'))], 2)
  out = []
  for i, h in enumerate(hexes):
    cp.update([(int((i + 1) * 1e9), [(ADDR, bytes.fromhex(h), 2)])])
    out.append(dict(cp.vl['LaneChange_Disp']))
  return out


class TestLayout(unittest.TestCase):
  def test_round_trip_every_stock_frame(self):
    """pack(parse(frame)) == frame, so relaying the camera's frame changes nothing."""
    packer = CANPacker(DBC)
    can = SimpleNamespace(main=0)
    for h, vals in zip(F150_FRAMES + MACHE_FRAMES, parse(F150_FRAMES + MACHE_FRAMES), strict=True):
      msg = fordcan_ext.create_lane_change_ui_msg(packer, can, fordcan_ext.lane_change_disp_values(vals))
      self.assertEqual(msg[1].hex(), h)

  def test_state_lands_in_byte3_and_byte7(self):
    packer = CANPacker(DBC)
    can = SimpleNamespace(main=0)
    stock = parse(MACHE_FRAMES)[0]
    for state, b3, b7 in ((4, 0x04, 0x08), (5, 0x05, 0x0A), (6, 0x06, 0x0C), (7, 0x07, 0x0E), (8, 0x08, 0x10)):
      dat = fordcan_ext.create_lane_change_ui_msg(packer, can, fordcan_ext.lane_change_disp_values(stock, state, 0, 0))[1]
      self.assertEqual((dat[3], dat[7]), (b3, b7))
      self.assertEqual(dat[:3] + dat[4:7], bytes.fromhex('0000a6004000'))  # Mach-E bytes kept (byte 6 = 00)

  def test_in_lane_shift_bits(self):
    """Byte 1 bit 0 = in-lane shift (nudge) left, bit 1 = right (road test 2026-12-01); kept for a nudge feature."""
    packer = CANPacker(DBC)
    can = SimpleNamespace(main=0)
    stock = parse(MACHE_FRAMES)[0]
    dat = lambda l, r: fordcan_ext.create_lane_change_ui_msg(packer, can, fordcan_ext.lane_change_disp_values(stock, 4, l, r))[1]
    self.assertEqual(dat(1, 0)[1], 0x01)
    self.assertEqual(dat(0, 1)[1], 0x02)
    self.assertEqual(dat(1, 1)[1], 0x03)  # what stock sent in the long curve (meaning unknown)


class TestStateMapping(unittest.TestCase):
  def test_display_state(self):
    self.assertEqual(display_state('off', 'none', True), 4)
    self.assertEqual(display_state('off', 'none', False), 0)
    self.assertEqual(display_state('preLaneChange', 'none', True), 4)  # direction not known yet
    self.assertEqual(display_state('preLaneChange', 'left', True), 5)
    self.assertEqual(display_state('preLaneChange', 'right', True), 6)
    self.assertEqual(display_state('laneChangeStarting', 'left', True), 7)
    self.assertEqual(display_state('laneChangeFinishing', 'left', True), 7)
    self.assertEqual(display_state('laneChangeStarting', 'right', True), 8)
    self.assertEqual(display_state('laneChangeFinishing', 'right', False), 8)

  def test_sequence_with_clear_frames(self):
    d = LaneChangeDisplay()
    seq = [('off', 'none')] * 3 + [('preLaneChange', 'right')] * 3 + [('laneChangeStarting', 'right')] * 3 + \
          [('laneChangeFinishing', 'right')] * 3 + [('off', 'none')] * (CLEAR_FRAMES + 2)
    out = [d.update(s, dr, HIGHWAY) for s, dr in seq]
    self.assertEqual(out, [4] * 3 + [6] * 3 + [8] * 6 + [0] * CLEAR_FRAMES + [4] * 2)

  def test_speed_hysteresis(self):
    d = LaneChangeDisplay()
    self.assertEqual(d.update('off', 'none', MIN_SPEED - 0.1), 0)
    self.assertEqual(d.update('off', 'none', MIN_SPEED), 4)
    self.assertEqual(d.update('off', 'none', MIN_SPEED - 0.3), 4)
    self.assertEqual(d.update('off', 'none', MIN_SPEED - 0.5), 0)

  def test_pause_lane_change_under_speed_setting(self):
    """BlinkerPauseLaneChange + BlinkerMinLateralControlSpeed (43 mph on the Mach-E) raise the threshold."""
    self.assertEqual(lane_change_min_speed(False, 43, False), MIN_SPEED)
    self.assertAlmostEqual(lane_change_min_speed(True, 43, False), 43 * MPH_TO_MS)
    self.assertAlmostEqual(lane_change_min_speed(True, 70, True), 70 / 3.6)
    self.assertEqual(lane_change_min_speed(True, 10, False), MIN_SPEED)  # never below openpilot's own minimum
    d = LaneChangeDisplay()
    v43 = lane_change_min_speed(True, 43, False)
    self.assertEqual(d.update('off', 'none', 40 * MPH_TO_MS, v43), 0)
    self.assertEqual(d.update('off', 'none', 43 * MPH_TO_MS, v43), 4)
    self.assertEqual(d.update('off', 'none', 42.5 * MPH_TO_MS, v43), 4)  # hysteresis
    self.assertEqual(d.update('off', 'none', 41.5 * MPH_TO_MS, v43), 0)

  def test_blindspot_does_not_touch_the_display(self):
    """The car's state has no say in byte 1 any more; update() returns only the lane-change state."""
    self.assertEqual(LaneChangeDisplay().update('off', 'none', HIGHWAY), 4)


class _Hud(HudExt):
  def __init__(self, enabled, model_meta=None):
    super().__init__(None, None)
    self.send_lane_change_cluster_msg = enabled
    self.model = SimpleNamespace(meta=model_meta) if model_meta is not None else None


def _cs(stock, v_ego=HIGHWAY, seen=True):
  return SimpleNamespace(lane_change_disp_seen=seen, lane_change_disp_stock_values=stock,
                         out=SimpleNamespace(vEgo=v_ego, leftBlindspot=False, rightBlindspot=False))


class TestHudSending(unittest.TestCase):
  def setUp(self):
    self.packer = CANPacker(DBC)
    self.can = SimpleNamespace(main=0)
    self.canfd = SimpleNamespace(flags=FordFlags.CANFD)
    self.stock = parse(MACHE_FRAMES)[0]

  def _send(self, hud, cs, frame, lat_active=True, CP=None):
    return hud.update_lane_change_ui(SimpleNamespace(latActive=lat_active), cs, frame, self.packer, self.can,
                                     CP or self.canfd)

  def test_nothing_before_first_camera_frame(self):
    self.assertEqual(self._send(_Hud(True), _cs(self.stock, seen=False), 0), [])

  def test_can_fords_send_nothing(self):
    self.assertEqual(self._send(_Hud(True), _cs(self.stock), 0, CP=SimpleNamespace(flags=0)), [])

  def test_setting_off_relays_camera_frame(self):
    sends = self._send(_Hud(False), _cs(self.stock), 0)
    self.assertEqual(sends[0][1].hex(), MACHE_FRAMES[0])

  def test_lat_inactive_relays_camera_frame(self):
    sends = self._send(_Hud(True, SimpleNamespace(laneChangeState='preLaneChange', laneChangeDirection='left')),
                       _cs(self.stock), 0, lat_active=False)
    self.assertEqual(sends[0][1].hex(), MACHE_FRAMES[0])

  def test_in_lane_shift_bits_pass_through(self):
    stock = dict(self.stock, InLaneShiftLeft_B_Dsply=1)
    sends = self._send(_Hud(True, SimpleNamespace(laneChangeState='off', laneChangeDirection='none')), _cs(stock), 0)
    self.assertEqual((sends[0][1][1], sends[0][1][3]), (0x01, 4))

  def test_lane_change_shown_and_rate(self):
    meta = SimpleNamespace(laneChangeState='off', laneChangeDirection='none')
    hud = _Hud(True, meta)
    cs = _cs(self.stock)
    self.assertEqual(self._send(hud, cs, 0)[0][1][3], 4)      # 1 Hz frame: ready
    self.assertEqual(self._send(hud, cs, 1), [])              # unchanged: nothing
    meta.laneChangeState, meta.laneChangeDirection = 'preLaneChange', 'left'
    self.assertEqual(self._send(hud, cs, 2)[0][1][3], 5)      # change: sent at once
    self.assertEqual(self._send(hud, cs, CarControllerParams.LKAS_UI_STEP)[0][1][3], 5)  # 1 Hz repeat


if __name__ == '__main__':
  unittest.main()


class _Params:
  def __init__(self, **vals):
    self.vals = vals

  def get_bool(self, k):
    return bool(self.vals.get(k, False))

  def get(self, k, return_default=False):
    return self.vals.get(k)


class TestLaneChangeClusterParam(unittest.TestCase):
  """BPLaneChangeCluster is only used together with send_hands_free_cluster_msg (the BlueCruise cluster UI)."""
  def _flag(self, hands_free, lane_change, canfd=True):
    hud = HudExt(None, None)
    hud.update_hud_params(_Params(send_hands_free_cluster_msg=hands_free, BPLaneChangeCluster=lane_change),
                          SimpleNamespace(flags=FordFlags.CANFD if canfd else 0))
    return hud.send_lane_change_cluster_msg

  def test_needs_hands_free_cluster_ui(self):
    self.assertTrue(self._flag(True, True))
    self.assertFalse(self._flag(False, True))
    self.assertFalse(self._flag(True, False))
    self.assertFalse(self._flag(True, True, canfd=False))
