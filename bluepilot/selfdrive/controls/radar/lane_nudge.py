"""
BluePilot: in-lane nudge policy. Moves the car a little toward the clear side of its lane when a large
vehicle (or a vehicle hugging the line) is in the next lane, the way BlueCruise does.

Pure logic on plain values, so it can be replayed offline and unit-tested
(bluepilot/tools/radar/nudge_replay.py, tests/test_lane_nudge.py). radard_bp.py runs it at 20 Hz on the raw
MRR radar tracks (MrrTracker.side_tracks) and publishes laneNudgeBP; modeld hands the offset to Blendful,
which steers to lane center + offset (sunnypilot/modeld_v2/blendful.py), so no new steering path is added.

What the 2026-12-01 offline study (9.2 h of Mach-E highway logs, 48 camera-labeled vehicles) showed:
  - The radar sees a vehicle ahead mostly at the rear, near its center; lateral scatter about a 1 s mean is
    0.10 m (p90 0.14 m). Once the vehicle is within ~20 m, returns along its side give the near edge.
  - Amplitude (RCS) does NOT separate trucks from cars. Length does: the returns along a truck or trailer
    side form one chain (gaps < 7 m, same speed and lane) of 9.7-31 m; cars are 3.1-5.4 m.
  - Left/right sign verified: a vehicle the radar puts on a side lights that side's blind-spot flag 70% of
    the time vs 8.5% for the other side.

Conventions: radar yRel is left-positive. Model frame y (laneLines, position) is right-positive. The nudge
offset published and used everywhere is LEFT-positive meters (moving away from a truck on the right > 0).
"""
from dataclasses import dataclass, field

import numpy as np

RADAR_TO_CAMERA = 1.52           # m, model x = radar dRel + this (same as radard)

# vehicle selection
MIN_V_ABS = 5.0                  # m/s, ignore stationary clutter and oncoming traffic (absolute speed)
MIN_V_ABS_FRAC = 0.3             # ... and anything slower than this fraction of our speed
MAX_D = 35.0                     # m ahead of the radar
# Guardrail / barrier ghosts: the radar reports reflections of moving traffic off a barrier as moving targets
# just behind it (route 5f6: 3 of 7 highway "vehicles", 0.7-1.5 m outside the model road edge; real cars 3-5 m
# inside). Ignore returns more than EDGE_MARGIN outside the road edge, unless the model is unsure of the edge.
EDGE_MARGIN = 0.3                # m
EDGE_MAX_STD = 1.0               # m, roadEdgeStds above this: don't trust the edge, keep the return
CHAIN_GAP = 7.0                  # m, returns of one vehicle are closer than this along its side
CHAIN_DV = 1.5                   # m/s
CHAIN_DCG = 1.0                  # m
LARGE_LEN = 8.0                  # m chain length: large vehicle (trucks 9.7-31 m, cars 3.1-5.4 m)
NEAR_D = 25.0                    # m, the near-edge gap is only trusted this close (side returns)
PULL_AWAY_V = 1.0                # m/s, a vehicle ahead of our bumper pulling away no longer counts

# trigger / release (gap = vehicle near edge to our lane line, m; measured from side returns)
TRIGGER_LARGE = 1.2
# Any vehicle triggers: cars (radar length under LARGE_LEN) when their near edge is within 1.5 ft of our line,
# with a smaller nudge (CAP_CAR). Cars were off at first because car-only triggers were mostly a truck ahead in
# our own lane seen at its corner; the next-lane check (MIN_CENTER_GAP) and the road-edge filter now remove those.
# Turned on after drive 5f8 (a sedan riding the line at 52 mph did not nudge).
TRIGGER_CAR = 0.45
MIN_CENTER_GAP = 0.4             # m, some return of a vehicle (its rear center, seen on approach) must be this far past
                                 # our line, so a lead in our own lane seen at its corner never counts; sticky per track
RELEASE_MARGIN = 0.3
ON_FRAMES = 20                   # 1 s of threat before a nudge starts (fewer short twitches)
RELEASE_S = 1.0                  # s the threat must be gone (and the blind-spot flag off) before release
MAX_HOLD_S = 20.0                # s a blind-spot flag can hold a nudge after the radar lost the vehicle

# amount
CAP_LARGE = 0.30
CAP_CAR = 0.15
FULL_GAP = 0.5                   # m, full cap at or inside this gap
CAR_WIDTH = 1.88                 # m, Mach-E body
ROOM_MARGIN = 0.30               # m kept to the far lane line
ROOM_MARGIN_EDGE = 0.45          # m kept when the far line is the road edge
SPEED_BP, SPEED_V = (20.1, 22.4), (0.0, 1.0)      # 45 -> 50 mph
CURVE_BP, CURVE_V = (1.0, 1.8), (1.0, 0.0)        # m/s^2 lateral accel
RATE_UP, RATE_DOWN = 0.10, 0.07  # m/s
DT = 0.05

# gates
MIN_LINE_PROB = 0.5
MIN_TRUST = 0.5
LANE_W_RANGE = (2.8, 4.5)
STEER_HOLDOFF_S = 2.0

# gate / state codes (laneNudgeBP.gate)
GATE_OK, GATE_SPEED, GATE_LAT, GATE_LANE_CHANGE, GATE_BLINKER, GATE_DRIVER, GATE_LINES, GATE_CURVE, GATE_NO_MODEL = range(9)
STATE_IDLE, STATE_NUDGE, STATE_HOLD, STATE_BLOCKED = range(4)


@dataclass
class Inputs:
  """One 20 Hz frame of everything the policy reads (plain values, filled from cereal by radard_bp)."""
  v_ego: float
  tracks: list                       # SideTrack-like: dRel, yRel, vRel, yNear, trackId
  line_x: np.ndarray                 # model X_IDXS (m)
  left_line: np.ndarray              # model y of laneLines[1] (right-positive)
  right_line: np.ndarray             # model y of laneLines[2]
  left_edge: np.ndarray              # roadEdges[0]
  right_edge: np.ndarray             # roadEdges[1]
  line_probs: tuple[float, float]    # laneLineProbs[1], [2]
  plan_x: np.ndarray                 # modelV2.position.x
  plan_y: np.ndarray                 # modelV2.position.y
  desired_curvature: float
  left_blindspot: bool
  right_blindspot: bool
  left_blinker: bool
  right_blinker: bool
  steering_pressed: bool
  lat_active: bool
  lane_change: bool                  # laneChangeState != off
  blendful_trust: float
  edge_stds: tuple[float, float] = (0.0, 0.0)   # roadEdgeStds[0], [1] (m)


def inputs_from_msgs(cs, cc, md, mdsp, tracks) -> Inputs:
  """Inputs from cereal readers (carState, carControl, modelV2, modelDataV2SP); cc / mdsp may be None."""
  def arr(v):
    return np.asarray(list(v), dtype=float)
  ll = md.laneLines
  re = md.roadEdges
  probs = list(md.laneLineProbs)
  have = len(ll) >= 3 and len(re) >= 2 and len(probs) >= 3
  lcs = md.meta.laneChangeState
  lane_change = str(lcs) != 'off' if not isinstance(lcs, int) else lcs != 0
  return Inputs(
    v_ego=float(cs.vEgo), tracks=list(tracks),
    line_x=arr(ll[1].x) if have else np.zeros(0), left_line=arr(ll[1].y) if have else np.zeros(0),
    right_line=arr(ll[2].y) if have else np.zeros(0),
    left_edge=arr(re[0].y) if have else np.zeros(0), right_edge=arr(re[1].y) if have else np.zeros(0),
    line_probs=(float(probs[1]), float(probs[2])) if have else (0.0, 0.0),
    plan_x=arr(md.position.x), plan_y=arr(md.position.y), desired_curvature=float(md.action.desiredCurvature),
    left_blindspot=bool(cs.leftBlindspot), right_blindspot=bool(cs.rightBlindspot),
    left_blinker=bool(cs.leftBlinker), right_blinker=bool(cs.rightBlinker),
    steering_pressed=bool(cs.steeringPressed), lat_active=bool(cc.latActive) if cc is not None else False,
    lane_change=lane_change, blendful_trust=float(mdsp.blendfulTrust) if mdsp is not None else 0.0,
    edge_stds=(float(list(md.roadEdgeStds)[0]), float(list(md.roadEdgeStds)[1])) if len(md.roadEdgeStds) >= 2 else (9.0, 9.0))


@dataclass
class SideState:
  threat_frames: int = 0
  last_threat_t: float = -1e9
  last_hold_t: float = -1e9          # last time the blind-spot flag was holding this side's nudge
  gap: float = 99.0                  # current measured gap of the worst vehicle (99 = none)
  large: bool = False
  occupied: bool = False             # any vehicle in the adjacent lane band (radar)


@dataclass
class Output:
  offset: float = 0.0                # left-positive m, rate-limited (what Blendful uses)
  target: float = 0.0                # left-positive m, before the rate limit
  threat_side: int = 0               # 0 none, 1 vehicle on the left (we move right), 2 on the right (we move left)
  state: int = STATE_IDLE
  gate: int = GATE_OK
  gap_left: float = 99.0
  gap_right: float = 99.0
  large_left: bool = False
  large_right: bool = False
  room: float = 0.0


@dataclass
class LaneNudge:
  t: float = 0.0
  sides: dict = field(default_factory=lambda: {1: SideState(), 2: SideState()})
  large_ids: dict = field(default_factory=dict)       # trackId -> last time it was part of a long chain
  adjacent_ids: dict = field(default_factory=dict)    # trackId -> last time its vehicle was clearly in the next lane
  active_side: int = 0
  peak: float = 0.0                  # largest raw amount (cap x ramp) of the current event
  offset: float = 0.0
  steer_t: float = -1e9
  usual_intent: float | None = None
  out: Output = field(default_factory=Output)

  # ---- geometry ----
  @staticmethod
  def _vehicles(inp: Inputs, large_ids: dict, adjacent_ids: dict, t: float):
    """Group tracks into vehicles per side -> {side: [(gap, large, d_min, v_rel)]} and band occupancy."""
    per_side = {1: [], 2: []}
    occupied = {1: False, 2: False}
    v_min = max(MIN_V_ABS, MIN_V_ABS_FRAC * inp.v_ego)
    pts = {1: [], 2: []}
    for tr in inp.tracks:
      if not (0.0 <= tr.dRel <= MAX_D) or inp.v_ego + tr.vRel < v_min:
        continue
      x = tr.dRel + RADAR_TO_CAMERA
      ll = float(np.interp(x, inp.line_x, inp.left_line))
      rl = float(np.interp(x, inp.line_x, inp.right_line))
      lw = rl - ll
      y, yn = -tr.yRel, -tr.yNear
      if y > (ll + rl) / 2:
        side, cg, ng = 2, y - rl, yn - rl
      else:
        side, cg, ng = 1, ll - y, ll - yn
      if not (-0.3 <= cg <= lw + 0.5):
        continue
      # behind a guardrail / barrier: beyond the model road edge on that side
      if side == 2 and inp.edge_stds[1] < EDGE_MAX_STD and len(inp.right_edge) == len(inp.line_x):
        if y - float(np.interp(x, inp.line_x, inp.right_edge)) > EDGE_MARGIN:
          continue
      if side == 1 and inp.edge_stds[0] < EDGE_MAX_STD and len(inp.left_edge) == len(inp.line_x):
        if float(np.interp(x, inp.line_x, inp.left_edge)) - y > EDGE_MARGIN:
          continue
      pts[side].append((tr.dRel, cg, ng, inp.v_ego + tr.vRel, tr.vRel, tr.trackId))
      if cg <= lw:
        occupied[side] = True
    for side, P in pts.items():
      if not P:
        continue
      P.sort()
      chains, cur = [], [P[0]]
      for p in P[1:]:
        q = cur[-1]
        if p[0] - q[0] < CHAIN_GAP and abs(p[3] - q[3]) < CHAIN_DV and abs(p[1] - q[1]) < CHAIN_DCG:
          cur.append(p)
        else:
          chains.append(cur)
          cur = [p]
      chains.append(cur)
      for c in chains:
        d_min, d_max = c[0][0], c[-1][0]
        ids = [p[5] for p in c]
        large = d_max - d_min >= LARGE_LEN
        if large:
          for i in ids:
            large_ids[i] = t
        large = large or any(i in large_ids for i in ids)
        if max(p[1] for p in c) >= MIN_CENTER_GAP:
          for i in ids:
            adjacent_ids[i] = t
        elif not any(i in adjacent_ids for i in ids):
          continue  # never seen clearly in the next lane: a lead in our lane seen at its corner, or a line straddler
        near = [p[2] for p in c if p[0] <= NEAR_D]
        gap = min(near) if near else 99.0
        v_rel = float(np.median([p[4] for p in c]))
        per_side[side].append((gap, large, d_min, v_rel))
    return per_side, occupied

  # ---- main ----
  def update(self, inp: Inputs, enabled_side_effects: bool = True) -> Output:
    self.t += DT
    t = self.t
    o = Output()
    if inp.steering_pressed:
      self.steer_t = t
    # forget large flags of tracks not seen for a while
    if len(self.large_ids) + len(self.adjacent_ids) > 400 or int(round(t / DT)) % 100 == 0:
      self.large_ids = {k: v for k, v in self.large_ids.items() if t - v < 30.0}
      self.adjacent_ids = {k: v for k, v in self.adjacent_ids.items() if t - v < 30.0}

    have_model = len(inp.left_line) == len(inp.line_x) and len(inp.right_line) == len(inp.line_x) and len(inp.line_x) > 0
    per_side, occupied = self._vehicles(inp, self.large_ids, self.adjacent_ids, t) if have_model else ({1: [], 2: []}, {1: False, 2: False})

    # per side: worst vehicle and threat bookkeeping
    for side in (1, 2):
      s = self.sides[side]
      s.occupied = occupied[side]
      s.gap, s.large = 99.0, False
      threat = False
      for gap, large, d_min, v_rel in per_side[side]:
        if d_min > 0.5 and v_rel > PULL_AWAY_V:
          continue  # fully ahead and pulling away
        trig = TRIGGER_LARGE if large else TRIGGER_CAR
        if side == self.active_side:
          trig += RELEASE_MARGIN
        if gap < s.gap:
          s.gap, s.large = gap, large
        if gap < trig:
          threat = True
      s.threat_frames = s.threat_frames + 1 if threat else 0
      if threat and (s.threat_frames >= ON_FRAMES or side == self.active_side):
        s.last_threat_t = t
    o.gap_left, o.gap_right = self.sides[1].gap, self.sides[2].gap
    o.large_left, o.large_right = self.sides[1].large, self.sides[2].large

    # gates
    lw0 = float(inp.right_line[0] - inp.left_line[0]) if have_model else 0.0
    lat_accel = abs(inp.desired_curvature) * inp.v_ego ** 2
    if not have_model:
      gate = GATE_NO_MODEL
    elif inp.v_ego < SPEED_BP[0]:
      gate = GATE_SPEED
    elif not inp.lat_active:
      gate = GATE_LAT
    elif inp.lane_change:
      gate = GATE_LANE_CHANGE
    elif inp.left_blinker or inp.right_blinker:
      gate = GATE_BLINKER
    elif t - self.steer_t < STEER_HOLDOFF_S:
      gate = GATE_DRIVER
    elif min(inp.line_probs) < MIN_LINE_PROB or inp.blendful_trust < MIN_TRUST or not (LANE_W_RANGE[0] <= lw0 <= LANE_W_RANGE[1]):
      gate = GATE_LINES
    elif lat_accel >= CURVE_BP[1]:
      gate = GATE_CURVE
    else:
      gate = GATE_OK
    o.gate = gate

    # which side, if any, is a threat (radar now, or held by the blind-spot flag after the radar lost it)
    def held(side):
      s = self.sides[side]
      bs = inp.left_blindspot if side == 1 else inp.right_blindspot
      if bs and side == self.active_side and t - s.last_threat_t < MAX_HOLD_S:
        s.last_hold_t = t
      return t - s.last_threat_t < RELEASE_S or t - s.last_hold_t < RELEASE_S
    threatened = [side for side in (1, 2) if held(side)]
    target = 0.0
    state = STATE_IDLE
    if len(threatened) == 1 and gate == GATE_OK:
      side = threatened[0]
      other = 2 if side == 1 else 1
      other_bs = inp.right_blindspot if other == 2 else inp.left_blindspot
      if self.sides[other].occupied or other_bs:
        state = STATE_BLOCKED
      else:
        s = self.sides[side]
        radar_now = t - s.last_threat_t < 2 * DT
        state = STATE_NUDGE if radar_now else STATE_HOLD
        direction = 1.0 if side == 2 else -1.0       # left-positive: move away from the threat
        raw = 0.0
        if radar_now:
          if s.large:
            raw = CAP_LARGE * float(np.clip((TRIGGER_LARGE - s.gap) / (TRIGGER_LARGE - FULL_GAP), 0.0, 1.0))
          else:
            raw = CAP_CAR * float(np.clip((TRIGGER_CAR - s.gap) / 0.3, 0.0, 1.0))
        if side == self.active_side or abs(self.offset) < 1e-3:
          raw = max(raw, self.peak)  # hold the event's peak (no wobble with radar noise, no drop in the hold)
        amount = raw * float(np.interp(inp.v_ego, SPEED_BP, SPEED_V)) * float(np.interp(lat_accel, CURVE_BP, CURVE_V))
        # what the model already does toward the clear side (relative to its usual spot in the lane)
        intent = self._intent(inp)
        m_shift = 0.0
        if intent is not None and self.usual_intent is not None:
          m_shift = max(0.0, direction * (intent - self.usual_intent))
        # room on the far side
        if direction > 0:   # moving left: far line = left line, edge = left road edge
          far_gap = float(inp.left_line[0] - inp.left_edge[0])
        else:
          far_gap = float(inp.right_edge[0] - inp.right_line[0])
        margin = ROOM_MARGIN_EDGE if far_gap < 1.0 else ROOM_MARGIN
        room = max(0.0, (lw0 - CAR_WIDTH) / 2 - margin)
        o.room = room
        amount = float(np.clip(amount - m_shift, 0.0, max(0.0, room - m_shift)))
        if side != self.active_side and abs(self.offset) > 1e-3:
          amount = 0.0  # ramp out the old side before moving the other way
        else:
          self.active_side = side
          self.peak = raw
        target = direction * amount
        o.threat_side = side
    if target == 0.0 and abs(self.offset) < 1e-3:
      self.active_side = 0
      self.peak = 0.0
    if state in (STATE_IDLE, STATE_BLOCKED) or gate != GATE_OK:
      self.peak = 0.0
    # learn where the model usually sits while nothing is nudging
    intent = self._intent(inp)
    if intent is not None and state == STATE_IDLE and abs(self.offset) < 0.02 and gate == GATE_OK:
      self.usual_intent = intent if self.usual_intent is None else self.usual_intent + (intent - self.usual_intent) * DT / 10.0

    # rate limit (toward zero uses the slower rate)
    up = abs(target) > abs(self.offset) and np.sign(target) == np.sign(self.offset or target)
    step = (RATE_UP if up else RATE_DOWN) * DT
    self.offset = float(np.clip(target, self.offset - step, self.offset + step))
    if abs(self.offset) < 1e-4:
      self.offset = 0.0
    o.offset, o.target, o.state = self.offset, target, state
    self.out = o
    return o

  @staticmethod
  def _intent(inp: Inputs):
    """Model plan vs lane center at ~20 m, left-positive (where the model wants to be in the lane)."""
    if len(inp.plan_x) < 2 or min(inp.line_probs) < MIN_LINE_PROB:
      return None
    x = 20.0
    center = (np.interp(x, inp.line_x, inp.left_line) + np.interp(x, inp.line_x, inp.right_line)) / 2
    return -float(np.interp(x, inp.plan_x, inp.plan_y) - center)
