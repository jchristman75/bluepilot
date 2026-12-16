"""
BluePilot Ford lateral: the one object the Ford CarController calls.

One controller, on curvature. Each steering frame:
  1. decide whether to ask the steering module at all (core/request.py);
  2. take the planner's curvature, inside the lateral acceleration the module will give;
  3. on a row whose path angle switch is off, send it as curvature: comma's stock command without its
     clip to the measured curvature;
  4. on a row with path angle on, move curvature at the module's own rate, so the module's copy of
     the signal equals ours, and put what that leaves of the request on path angle, in the module's
     own gain. In a steady curve all of it is on curvature and the path angle is back at zero. What
     the path angle adds is held to what its rate takes back in PATH_ANGLE_UNWIND_TIME (3 s), and to
     nothing while the driver steers (_path);
  5. fit the command into the panda's window (core/limits.py), which starts from zero after any
     inactive frame, as the panda does;
  6. when the host reports that the panda refused a frame while it allowed steering (a lost or
     refused frame: the panda then restarts from zero), send an inactive frame, so the controller
     restarts from zero too. With path angle, the panda keeps the range each of the module's copies can
     be in, zero inside, so one inactive frame is enough and the next frame may be active;
  7. while the driver holds the wheel through a turn of their own (core/human_turn.py), send the inactive
     frame, which resets the module's curvature filter; on release the command ramps in from zero.
Path offset and curvature rate are always inactive.

Whether this controller steers is decided once, at car init, from the settings and the module's row
(values_ext.ford_safety_param), because the panda is told then which check to run: it steers with "Firmware Lateral
Control" on and a row for the module. A module without a row of its own (no answer, software not in the table, a row
kept on the fallback or not supported), or any module with that setting off, is steered by BluePilot's own lateral
(classic/, layer/lateral.py) with its own check: nothing of this controller's is proven on a module without a row.
"Disable BP Lateral Control" gives comma's stock code; the host's CarController runs its stock path whenever
update() returns False.

This is the core: it takes the car's control and state and puts out the steering frame and what the module is
asked to steer for. What BluePilot adds for its users (the health check, the status for the UI and the log, the
host's per-frame inputs and the restart they trigger) is layer/lateral.py, which extends this class; the core
imports nothing of it (tests/test_core_imports.py).
"""
# ---- plain-English guide ----
# This is "Database Tuning" (firmware control): the controller that steers when the setting is on AND the steering
# module's part number has a row in BluePilot's database (core/module_tables.py). Think of it as a cascade: openpilot's
# planner gives a curvature setpoint (1/m), this file turns it into the two numbers Ford's steering module (PSCM)
# takes on the wire (curvature and path angle), then clamps them to what the panda will let through, so no frame is
# refused. Units: "wire steps" are the raw integer counts on the CAN signal (curvature in 1/m times CURVATURE_TO_CAN).
# ---------------------------------
from ...car.ford.values import FordFlags  # Ford's car flags (CAN vs CAN FD, etc.)
from ..can import fordcan_ext  # builds the CAN messages (LateralMotionControl / LateralMotionControl2)
from ..host_types import RequestState  # the request states (off, requesting, active, driver_turn...) shown in the UI and log
from .human_turn import HumanTurnDetector  # the "driver is making their own turn" latch
# the limits module: unit conversions, the panda's gain curves and bounds, the window the panda allows, and the
# trackers (Copies, Ledger) that mirror the panda's internal state
from .limits import (CURVATURE_TO_CAN, GAIN_CURVES, PANDA_BOUNDS, PATH_ANGLE_TO_CAN, STEER_DT, Copies, Ledger, curvature_band,
                     fit_path, max_lateral_accel, window)
from .request import REQUEST_STATES, request_state  # the rule for when to ask the module to steer
from .strategy import FALLBACK_PRECISION, FALLBACK_RAMP_TYPE, match_car  # finds this car's row in the database, and the values sent when not steering
from .values_ext import bound_of, firmware_control  # reads which bound / whether firmware control is on from the startup safety bits


# The path angle is held to what its rate takes back in this time, s. The module moves its copy of the
# path angle no faster than the row's rate, so a path angle built to the signal's range during a tight
# turn keeps the car turning for seconds after the plan has straightened. At 1 s the hold stopped tight
# slow turns short (a 25 m turn at 15 km/h got 0.868 of the request); at 3 s they get all of it, and the
# recorded turns show the same wind-up as at 1 s: nothing is built while the driver steers. Hands off, an abrupt
# exit at 15 km/h on 20 m keeps turning 2.8 s against 2.0 s to under 10 % of the turn, and at 20 km/h on 30 m 2.25 s against 2.15 s (a model of the truck with a
# servo fitted to drives).
# One value for every row: per-row values were tried and widened slow tight turns
PATH_ANGLE_UNWIND_TIME = 3.0  # seconds: path angle may only add as much as it can unwind in 3 s


# simple clamp: keep value between low and high (like a high/low limit block)
def _clip(value: float, low: float, high: float) -> float:
  return low if value < low else high if value > high else value


# the controller object; layer/lateral.py builds on top of it (adds the health check and UI status)
class PathController:
  def __init__(self, CP, safety_param: int, packer, CAN):
    """safety_param: the startup safety bits the panda was given (values_ext.ford_safety_param)."""
    self.CP = CP  # the car's parameters (fingerprint, flags, etc.)
    self.canfd = bool(CP.flags & FordFlags.CANFD)  # True on CAN FD trucks (2021+ F-150, Mach-E...), False on the older CAN-only cars
    # the panda runs firmware control's check only when its bit was set at init (values_ext.firmware_control)
    self.active = firmware_control(safety_param)  # True only if "Database Tuning" is on and the module has a row (decided once at car start)
    self.match = match_car(CP)  # look up this car's steering module in the database: the match result (row, support level, reason)
    self.row = self.match.plan  # the module's row, or the fallback's
    # the bound car init sent the panda, and what the panda holds for it (limits.PANDA_BOUNDS, as safety/ford.h
    # ford_bp_init reads it): its gain curve (0: path angle refused) and its CAN FD table (0: comma's cap)
    # the bound number sent to the panda at start (which gain curve / limit table the panda uses); 0 when not active
    self.bound = bound_of(safety_param) if self.active else 0
    # what the panda will use for that bound: its path-angle gain curve number and its CAN FD limit table number
    panda_curve, panda_limit = PANDA_BOUNDS.get(self.bound, (0, 0))
    # path angle: the row's switch, and the bound gives the panda a curve for it
    self.path_angle = self.row.uses_path_angle and panda_curve != 0  # use path angle only if the row says so AND the panda has a curve for it
    # the gain curve and rates the panda bounds path angle with (0: none, no path angle)
    self.gain_curve = panda_curve if self.path_angle else 0  # which gain curve to use (0 = none)
    # the panda's lateral acceleration table on CAN FD, as the bound gives it (0: comma's cap)
    self.limit_table = panda_limit  # which lateral acceleration table to use on CAN FD (0 = comma's standard cap)
    self.path_angle = self.path_angle and self.gain_curve in GAIN_CURVES  # double-check the gain curve is one this code knows; otherwise no path angle
    # the panda's ranges of the module's copies (limits.Copies), as the last frame left them
    self.copies = Copies()  # mirror of the panda's tracking of the module's internal copies of each signal (see limits.Copies)
    # the panda's own state, rebuilt from the frames it returned (limits.Ledger), frames not back taken as sent
    self.ledger = Ledger()  # mirror of the panda's state rebuilt from the frames the panda echoed back (see limits.Ledger)
    self._sent = (0, 0)  # the last frame the module was sent, as the ledger knows it: the copies move toward it
    self._was_inactive = True  # the last frame sent was an inactive one (or none was sent yet)
    self.packer, self.CAN = packer, CAN  # the CAN packer (encodes signals into bytes) and the bus numbers
    # the rolling 0-15 message counter CAN FD requires
    self._counter = 0  # LatCtlPath_No_Cnt (CAN FD): steps on every frame, the inactive one too

    # what the panda holds as the last command: wire steps, controller's sign
    self.last_curvature = 0  # last curvature the panda saw from us, in wire steps
    self.last_path_angle = 0  # last path angle the panda saw from us, in wire steps
    # where the module's copy of the curvature signal is, in wire steps, not rounded (_path)
    self._curvature = 0.  # our estimate of the module's own (rate-limited) copy of curvature, unrounded
    # our copy of the module's preview time (strategy.Preview): where the module's start-up leaves it, from when the
    # build starts, which is at or after the module starts (_preview)
    # our estimate of the module's preview time (seconds); starts where the module starts
    preview = self.row.preview  # set whenever path_angle is (StrategyRow.uses_path_angle)
    self.preview_time = preview.t_start if self.path_angle and preview is not None else 0.
    # the core's two inputs besides the car's control and state, set before each frame (layer/lateral.py):
    # set each frame by layer/lateral.py from the panda's state
    self.panda_lateral_allowed = True  # every panda allows lateral control
    # send one inactive frame: the panda refused a steering frame, so it restarts from zero and the controller doesn't
    # know where the panda's last command is; the inactive frame restarts both from zero
    self._restart = False  # set when the panda refused a frame: send one inactive (mode 0) frame to resync to zero
    self._requesting = False  # True when the last frame asked the module to steer
    # the driver's own turn: while it lasts, the inactive frame, which resets the module's curvature filter (human_turn.py)
    self.human_turn = HumanTurnDetector()  # the driver's-turn latch (core/human_turn.py)
    self._v_ego = 0.  # vehicle speed, kept for logging
    # this frame's outcome, for the layer: the request state, the module's status, the request, the cap asked for
    # at most, and whether the panda's window held the command back
    self.state = RequestState.off  # what happened this frame, for the UI/log (start: off)
    self.pscm_status = None  # the module's lane-centering status message (None on cars without it)
    self.pscm_limit = None  # the module's limit status (PscmStatus.limit's values), None where it reports none
    self.pscm_state = None  # the module's lane-centering status (PscmState's values), None where it reports none
    self.request = 0.  # the curvature openpilot asked for this frame (1/m)
    self.lat_accel_limit = 0.  # the lateral acceleration cap used this frame (m/s^2)
    self.limited = False  # True when the panda's window clipped the command

  # the lateral acceleration ceiling (m/s^2) for this speed: the lower of the panda's cap and the module's own limit
  def _lat_accel_limit(self, v_ego: float) -> float:
    """The lateral acceleration to ask for at most, m/s^2: the panda's cap, or the module's own limit where lower."""
    limit = max_lateral_accel(self.canfd, self.limit_table, v_ego)  # the panda's cap at this speed (CAN or CAN FD table)
    row_limit = self.row.lat_accel(v_ego)  # the module's own limit from its database row (None if the row doesn't give one)
    return limit if row_limit is None else min(limit, row_limit)  # take the lower of the two (if the row has none, just the panda's)

  # the module "previews" ahead along the path; that preview time shrinks in tight curves and recovers slowly.
  # We keep our own copy of it so we can predict the module's path angle gain.
  def _preview(self, curvature: float, precision: int) -> None:
    """Our copy of the module's preview time after one steering frame of this curvature (wire steps) and
    precision bit: it falls at once with curvature and recovers at the module's rate, steering or not, as the
    module's does from when it starts."""
    preview = self.row.preview
    assert preview is not None  # called on path-angle rows only, whose row has a preview (StrategyRow.uses_path_angle)
    # the preview time the module would settle at for this curvature and precision bit
    target = preview.preview_time(curvature / CURVATURE_TO_CAN, precision)
    # it drops immediately to a lower target, but rises no faster than t_rise per second (rate-limited recovery)
    self.preview_time = min(target, self.preview_time + preview.t_rise * STEER_DT)

  # split the wanted curvature between the two wire signals. Returns (curvature, path angle, gain). Think of it as a
  # slow actuator (curvature, which the module rate-limits) plus a fast trim (path angle) that fills the gap.
  def _path(self, want: float, v_ego: float, driver_steering: bool, engaging: bool = False) -> tuple[float, float, float]:
    """The path to ask for, before the panda's window: (curvature steps, path angle steps, the
    module's path angle gain in curvature steps per path angle step; 0 without path angle). engaging: the frame
    before this one was inactive, and the row's module takes the first frame after one whole (quick engage)."""
    row = self.row  # this car's database row
    if not self.path_angle or row.preview is None:  # no path angle on this row (it has a preview whenever it has path angle): send everything as curvature
      return want, 0., 0.  # curvature = the whole request, path angle = 0, gain = 0
    if engaging:  # first frame after an inactive frame, on a module that accepts a step:
      # Quick engage: the module takes this frame whole once it no longer reports Active (confirmed per row,
      # StrategyRow.takes_frame_at_once), so it carries the whole request, as far as the panda's window lets it (a jerk
      # step from zero)
      curvature = want  # put the whole request on curvature right away
    else:  # normal frame:
      # At the module's own rate, from where its copy is. The position is kept unrounded: rounding
      # each frame's step would move the signal up to half a wire step a frame faster than the module does.
      # the most the module will move its copy of curvature in one 50 ms frame (row's rate x 0.05 s x scale)
      curvature_step = row.curvature_rate * STEER_DT * CURVATURE_TO_CAN
      # move our curvature toward the request, but no faster than the module itself would
      curvature = _clip(want, self._curvature - curvature_step, self._curvature + curvature_step)
    # never past the most curvature signal the panda lets through on this module (GainCurve.curvature_max): where the
    # module's preview distance steps as its preview time falls, its time stays above that point; path angle carries the
    # rest of the request
    most = GAIN_CURVES[self.gain_curve].curvature_max_can
    curvature = _clip(curvature, -most, most)

    self._preview(curvature, row.precision)  # update our copy of the module's preview time for this curvature
    # how much curvature one step of path angle is worth to the module at this speed and preview time
    gain = row.preview.path_angle_gain(v_ego, self.preview_time) * CURVATURE_TO_CAN / PATH_ANGLE_TO_CAN

    # Two parts. Taking from the curvature signal what its slow rate still holds beyond the request
    # (down to no command at all) undoes itself as the curvature signal arrives. Anything past that
    # adds to what the module steers for and has to be taken back at the path angle's own rate: it is
    # held to PATH_ANGLE_UNWIND_TIME of that rate, and to nothing while the driver steers, because the
    # module yields to the driver's torque and what is built up then is still there when they let go.
    cancels = -curvature / gain  # the path angle that would exactly cancel the curvature already on the wire (lets us back it off)
    # a hold of the turn while the driver steers was tried and left out: what it held built up and stayed on release
    # extra path angle allowed beyond canceling: what can unwind in 3 s, or zero while the driver is steering
    added = 0. if driver_steering else row.path_angle_rate * PATH_ANGLE_UNWIND_TIME * PATH_ANGLE_TO_CAN
    # path angle = the gap between what we want and what curvature carries, scaled by the gain, then clamped
    # to [cancel the curvature .. plus the 3 s allowance]
    path_angle = _clip((want - curvature) / gain, min(cancels, 0.) - added, max(cancels, 0.) + added)
    path_angle_step = row.path_angle_rate * STEER_DT * PATH_ANGLE_TO_CAN  # most path angle may move in one frame (row's path angle rate)
    path_angle = _clip(path_angle, self.last_path_angle - path_angle_step, self.last_path_angle + path_angle_step)  # rate-limit path angle from its last value
    return curvature, path_angle, gain  # hand back the split

  # ===== called every steering frame (20 Hz): builds the steering message =====
  def step_lateral(self, CC, CS):
    """At STEER_STEP: the steering message. Returns (can_sends, the curvature asked of the module)."""
    status = getattr(CS, "pscm_status", None)  # the module's lane-centering status (CAN FD 0x3CC); None on cars that don't send it
    # the module's limit status: from the frame it is sent in, 0x417 on the modules that send it there (the car state's
    # pscm_limit), else the status frame's (CAN FD, 0x3CC); None where the module reports none
    limit = getattr(CS, "pscm_limit", None)  # the module's "at limit" status, from 0x417 where the car state reads it...
    if limit is None and status is not None:  # ...otherwise from the status message
      limit = status.limit  # (copy it over)
    # its lane-centering status, for the log: the car state's pscm_lc_state where it is read (0x417 on those modules,
    # 0x3CC on CAN FD), else the status frame's. The request rule below reads the status frame alone, as before
    lc_state = getattr(CS, "pscm_lc_state", None)  # the module's lane-centering state, for the log; same fallback as above
    if lc_state is None and status is not None:  # (status message's copy if the car state has none)
      lc_state = status.state  # (copy it over)
    curve = GAIN_CURVES.get(self.gain_curve)  # the gain curve table for this row's curve number
    returns = getattr(CS, "steering_returns", None)  # the steering frames the panda echoed back since last time (path-angle rows track these)
    if self.path_angle and curve is not None and returns is not None:  # only path-angle rows track the echoes (their curve is always known)
      # the frames the panda returned since the last frame: where its ranges and last command really are
      items = list(returns)  # grab the echoed frames...
      del returns[:len(items)]  # ...and clear them from the shared list so they aren't counted twice
      refused = self.ledger.refused  # how many refused frames the ledger had counted before
      self.ledger.returned(items, curve)  # feed the echoes into the ledger
      self.copies, self._sent, (self.last_curvature, self.last_path_angle) = self.ledger.now(curve)  # update our mirror of the panda's state from the ledger
      # a refused frame, known at the next frame (not one later, as from the count): restart now
      if self.ledger.refused > refused and self._requesting:  # the panda refused a new frame while we were steering...
        self._restart = True  # ...so send one inactive frame next to resync
    # decide whether to ask the module to steer (core/request.py): off / waiting / requesting / active / denied
    state = request_state(CC.latActive, status, self.panda_lateral_allowed)
    # driver's-turn latch: openpilot engaged, driver holding the wheel past 45 degrees long enough...
    if self.human_turn.update(bool(CC.latActive), bool(CS.out.steeringPressed), float(CS.out.steeringAngleDeg)) \
       and state in REQUEST_STATES:
      state = RequestState.driver_turn  # ...then override the state to driver_turn (we send inactive frames until they let go)
    requesting = state in REQUEST_STATES  # True = ask the module to steer this frame
    restarting = requesting and self._restart  # the panda refused something last time and we would otherwise steer
    if restarting:  # in that case...
      # an inactive frame, so the panda and the controller both restart from zero
      requesting = False  # ...send the inactive frame instead (one frame)
    self._restart = False  # the restart has been used up
    self._requesting = requesting  # remember whether we asked this frame
    # quick engage on every engage, a restart's included: the first frame after an inactive one, on a row whose module
    # takes it whole
    # first active frame after an inactive one, on a module that takes a step change ("quick engage")
    engaging = requesting and self._was_inactive and self.row.takes_frame_at_once
    self._was_inactive = not requesting  # remember for next frame
    request = float(CC.actuators.curvature)  # openpilot's curvature setpoint (1/m)
    want_request = request  # the copy we will clamp
    v_ego = max(CS.out.vEgoRaw, 1.0)  # speed, at least 1 m/s so we never divide by zero
    self._v_ego = float(CS.out.vEgoRaw)  # raw speed for the log
    lat_accel_limit = self._lat_accel_limit(v_ego)  # lateral acceleration ceiling for this speed

    limited = False  # start: assume not clipped
    gain = 0.  # start: no path angle gain
    if requesting:  # ===== steering this frame =====
      max_curvature = lat_accel_limit / (v_ego * v_ego)  # highest curvature allowed at this speed: a_lat = v^2 x curvature, so curvature = a_lat / v^2
      want = _clip(want_request, -max_curvature, max_curvature) * CURVATURE_TO_CAN  # clamp the request to that, and convert to wire steps
      curvature, path_angle, gain = self._path(want, v_ego, bool(CS.out.steeringPressed), engaging)  # split into curvature + path angle (see _path above)
      # rows without path angle use comma's clamp to within a band around the measured curvature
      # without path angle, comma's band around the measured curvature, where the host's car state carries the sample its
      # panda measures on (the sunnypilot host: CarState.yaw_rate_meas, 0x077, and the speeds it can have used)
      band = None if self.path_angle else curvature_band(getattr(CS, "yaw_rate_meas", None),
                                                         getattr(CS, "yaw_rate_meas_speeds", None), float(CS.out.vEgoRaw))
      # the window: the range of curvature/path angle the panda will accept this frame (its rate and jerk limits)
      w = window(self.last_curvature, self.last_path_angle, CS.out.vEgoRaw, self.canfd, self.gain_curve,
                 self.copies if self.path_angle else None, self.limit_table, self._sent if self.path_angle else None, band)
      command = fit_path(curvature, path_angle, w, self.path_angle)  # fit our command into the window (clip if needed)
      # store what we will send, and whether it had to be clipped
      self.last_curvature, self.last_path_angle, limited = command.curvature, command.path_angle, command.limited
      # the module's copy is where we asked, unless the window sent another whole step than the one asked for
      self._curvature = curvature if abs(command.curvature - curvature) <= 0.5 else float(command.curvature)  # where the module's copy of curvature now is
      ramp_type, precision = self.row.ramp_type, self.row.precision  # this row's ramp type and precision bits for the message
    else:  # ===== not steering this frame: send the inactive frame =====
      # The inactive frame: everything zero, as the panda requires. Its last command is zero from
      # here, so the next ramp starts from zero on both sides. It carries the row's ramp type: the frame with request
      # 0 sets how fast the module ramps its torque out after a disengage (confirmed). The
      # restart frame after a refused frame carries 0, the type a module notices least for one frame (BA confirmed).
      self.last_curvature = self.last_path_angle = 0  # zero both signals (what the panda requires on an inactive frame)
      self._curvature = 0.  # our copy of the module's curvature is zero too
      # ramp type: 0 on a restart frame, the row's own on a normal disengage; comfort precision
      ramp_type, precision = (FALLBACK_RAMP_TYPE if restarting else self.row.ramp_type), FALLBACK_PRECISION
      if self.path_angle:  # path-angle rows...
        # the module's preview time recovers while it isn't steering too
        self._preview(0., precision)  # ...still update the preview time

    msgs = self._frame(requesting, ramp_type, precision, self.last_curvature, self.last_path_angle)  # build the CAN message for this frame
    if self.path_angle and curve is not None:  # path-angle rows: record what we sent in the ledger (their curve is always known)
      self.ledger.frame(msgs[0][1], self.last_curvature, self.last_path_angle, curve)  # (the frame's bytes and values)
      self.copies, self._sent, _ = self.ledger.now(curve)  # refresh our mirror of the panda from it

    # what the module is asked to steer for: curvature plus path angle in its own gain
    # what the module is effectively asked to steer for (1/m): curvature + gain x path angle
    commanded = (self.last_curvature + gain * self.last_path_angle) / CURVATURE_TO_CAN
    # store this frame's results for the layer above
    self.state, self.pscm_status, self.request, self.lat_accel_limit, self.limited = state, status, request, lat_accel_limit, limited
    self.pscm_limit = None if limit is None else int(limit)  # (limit status as an integer, or None)
    self.pscm_state = None if lc_state is None else int(lc_state)  # (lane-centering state as an integer, or None)
    return msgs, commanded  # send the message(s) and report the commanded curvature

  # build the actual CAN message
  def _frame(self, request: bool, ramp_type: int, precision: int, curvature: int, path_angle: int) -> list:
    """Ford's path message for one steering frame: LateralMotionControl on CAN, LateralMotionControl2 on CAN FD.
    curvature and path_angle are wire steps in the controller's sign, both zero when request is False."""
    # the wire's sign is the opposite of the controller's
    wire_curvature = -curvature / CURVATURE_TO_CAN  # controller uses left-positive; the wire uses the opposite sign
    wire_path_angle = -path_angle / PATH_ANGLE_TO_CAN  # same flip for path angle
    if not self.canfd:  # older CAN cars: LateralMotionControl (0x3D3)
      # (request, ramp type, precision, path offset = 0, path angle, curvature, curvature rate = 0)
      return [fordcan_ext.create_lat_ctl_msg(self.packer, self.CAN, request, ramp_type, precision, 0., wire_path_angle,
                                             wire_curvature, 0.)]
    counter, self._counter = self._counter, (self._counter + 1) % 0x10  # CAN FD: use the counter, then step it 0..15
    # CAN FD: LateralMotionControl2 (mode 1 = steer, 0 = inactive), same fields plus the counter
    return [fordcan_ext.create_lat_ctl2_msg(self.packer, self.CAN, 1 if request else 0, ramp_type, precision,
                                            0., wire_path_angle, wire_curvature, 0., counter)]
