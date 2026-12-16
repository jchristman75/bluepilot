"""
BluePilot's layer over the two controllers: what BluePilot adds for its users and hosts, and the choice of who steers.

Who steers is chosen once, at car init, from the startup bits the panda was given (core/values_ext.ford_safety_param):
  - firmware control (bit 6): the core controller (core/carcontroller_ext.PathController), on the steering module's own
    numbers from its table row;
  - BluePilot's own lateral (bit 5 alone): classic/ (bp-dev's), with its tuning, for every car firmware control doesn't
    steer ("Database Tuning" off, or no row for the module). It takes the steering frame over; the core is
    kept for the module's part numbers and level, which are read and shown either way;
  - neither: comma's stock path on the host ("Disable BP Lateral Control"), and this reports the match.

Over both:

  - the host's per-frame inputs (host_types.LateralInputs, HOSTS.md): whether the panda allows lateral control and
    the steering frames it refused;
  - the restart after a refused frame: it acts on the core's inputs only, asking for one inactive frame;
  - the health check (layer/health.py) and the status a UI and the log read (host_types.LateralStatus).

The core imports nothing of this module (tests/test_core_imports.py).
"""
# ---- plain-English guide ----
# The top object the Ford car controller calls. It is the firmware-control controller (PathController) with extras:
# it also holds the classic controller and decides, once at car start, which one steers. Every frame it takes the
# host's inputs; every steering frame it builds the CAN message (firmware or classic), then the health check, the
# steering-limit alert, and the status the UI and log show.
# ---------------------------------
from ..classic.controller import ClassicLateral  # bp-dev's controller
from ..core.carcontroller_ext import PathController  # firmware control's controller
from ..core.limits import CURVATURE_TO_CAN, DT_CTRL, INIT_HOLD, PATH_ANGLE_TO_CAN, STEER_DT  # unit conversions, timing constants, the panda's start-up hold
from ..core.request import REQUEST_STATES  # the two "steering" request states
from ..core.values_ext import classic_control  # reads "is classic selected" from the startup bits
# record types for status, inputs, module status, states
from ..host_types import ClassicStatus, LateralController, LateralInputs, LateralStatus, PscmState, RequestState
from ..params.param_store import ParamStore  # the settings published this frame
from .health import HealthMonitor  # the module health check

# The status's laneMessage: Ford's path message, the one form the frames take (kept for the status's layout)
LANE_MESSAGE = "path"  # fixed label for the status

# The panda's hold after its safety mode is set, in car controller frames: it runs from the first inactive frame after
# the set, which the controller sends within a steering period while it waits; and one frame more (the controller
# sees the car's mode in a panda state sent after the mode was set, so its wait ends after the panda's)
INIT_HOLD_FRAMES = int(round((INIT_HOLD + STEER_DT) / DT_CTRL)) + 1  # frames to wait after the panda's safety mode is set

# The steering-limit alert: the module's limit status (LatCtlLim_D_Stat: 0 not reached, 1 close, 2 reached, 3 reached
# with the driver steering) at 2 on every steering frame for PSCM_LIMIT_DWELL while we ask it to steer. At its limit
# the status flickers between 1 and 2 every few tens of ms. The dwell is a choice, from two drives
# (2021 Explorer, L1MC-AL), read on the steering frames as here at all five phases they can have: 0.3 s is the
# shortest dwell that gives the same alerts at every phase (12: the curves the module could not hold), where 0.2 and
# 0.25 s add a lone flicker at some phases, and 0.1 s at every phase.
PSCM_LIMIT_REACHED = 2  # limit status 2 = the module says it is at its torque limit
# must hold that long before the alert
PSCM_LIMIT_DWELL = 0.3  # s
# as a count of steering frames (7)
PSCM_LIMIT_DWELL_FRAMES = int(round(PSCM_LIMIT_DWELL / STEER_DT)) + 1  # the first frame that sees it, and 0.3 s on

# ===== the object the Ford car controller holds =====
class BluePilotLateral(PathController):
  def __init__(self, CP, safety_param: int, packer, CAN):
    """safety_param: the startup safety bits the panda was given (values_ext.ford_safety_param)."""
    super().__init__(CP, safety_param, packer, CAN)  # set up firmware control (decides active / not)
    # BluePilot's own lateral steers this car (the startup bits say so), or None
    self.classic = ClassicLateral(CP, safety_param, packer, CAN) if classic_control(safety_param) else None  # classic is built only if the startup bits say so
    # who steers: firmware if active, else classic if built, else comma's stock
    self.controller = LateralController.firmware if self.active else \
                      LateralController.classic if self.classic is not None else LateralController.stock
    # frames since start
    self._frames = 0  # car controller frames since start: classic/ counts its CAN FD message counter from them
    # classic's last curvature
    self._classic_curvature_last = 0.  # classic/'s last curvature, which it rate-limits from
    self.health = HealthMonitor()  # the health check
    self._tx_blocked_last: int | None = None  # the panda's refused-frame count at the last frame
    # the steering frames the panda refused, as the host's car state counts them (CarState.steering_tx_blocked);
    # None: the host doesn't count them, and every refused message counts (LateralInputs.safetyTxBlocked)
    self._steering_tx_blocked: int | None = None  # refused steering frames as the car state counts them (None if not counted)
    # frames left to wait after the panda's mode was set
    self._init_hold = 0  # frames to wait before asking to steer: the panda's hold after its safety mode is set
    # steering frames in a row at the module's torque limit
    self._limit_frames = 0  # steering frames in a row with the module at its torque limit while we asked
    # what is known at car start: who steers, at which level and why. A host records it before the
    # first steering frame, and on the stock path it is all there is to say.
    identity = self.match.identity  # the module's part numbers as read at start
    # the starting status (shown before the first steering frame, and all drive on the stock path)
    self._status = LateralStatus(active=self.steers, controller=int(self.controller),
                                 supportLevel=int(self.match.level), supportReason=self.match.reason,
                                 strategy=identity.strategy, dataFile=identity.data_file, calibration=identity.calibration,
                                 laneMessage=LANE_MESSAGE, pathAngleEnabled=self.path_angle)

  # True if BluePilot steers (firmware or classic); False = comma's stock path
  @property
  def steers(self) -> bool:
    """BluePilot steers this car: firmware control or its own lateral (False: the host's stock path)."""
    return self.active or self.classic is not None

  # ===== every frame (100 Hz) =====
  def update(self, inputs: LateralInputs, params=()) -> bool:
    """Every frame: this frame's inputs from the host (HOSTS.md), and the settings it published ((key, value) pairs,
    read by classic/ only). Returns whether BluePilot lateral is active."""
    if self.classic is not None:  # classic steers...
      self.classic.update(inputs, params if isinstance(params, ParamStore) else ParamStore(params), self._frames)  # ...give it this frame's inputs and settings
    self._frames += 1  # count frames
    # the panda takes no steering frame for INIT_HOLD after its safety mode is set, which follows a panda state in
    # another mode or none at all: wait that out from the first state in the car's mode (it comes after the set)
    if not inputs.pandaCarSafety:  # the panda isn't in the car's safety mode yet (or no panda state)...
      self._init_hold = INIT_HOLD_FRAMES  # ...restart the wait
    elif self._init_hold > 0:  # waiting...
      self._init_hold -= 1  # ...count down
    self.panda_lateral_allowed = bool(inputs.pandaLateralAllowed) and self._init_hold == 0  # steering allowed = the panda allows it AND the wait is over
    # only a refused steering frame restarts and counts: a refused button press leaves the panda's last command as it is
    # (the panda's own count names no message, so it is not used where the car state counts the returned steering
    # frames: a refused frame whose return is lost leaves the panda's last command at zero, and the next frame is
    # refused and returned unless it is within a step of zero)
    # refused-frame count: the host's total, or the car state's steering-only count
    tx_blocked = int(inputs.safetyTxBlocked) if self._steering_tx_blocked is None else self._steering_tx_blocked
    self._restart_on_rise(tx_blocked)  # if it rose, send one inactive frame (see below)
    return self.steers  # tell the car controller whether BluePilot steers

  # the refused-frame count went up while we were steering: send one inactive frame next
  def _restart_on_rise(self, tx_blocked: int) -> None:
    """A rise of the refused-frame count while the panda allowed steering and we asked: its last command is zero now,
    so the next steering frame is the inactive one."""
    rose = self._tx_blocked_last is not None and tx_blocked > self._tx_blocked_last  # did the count rise
    self._tx_blocked_last = tx_blocked  # remember it
    if rose and self.panda_lateral_allowed and self._requesting:  # rose, panda allowed steering, and we were asking...
      self._restart = True  # ...set the restart

  # ===== every steering frame (20 Hz) =====
  def step_lateral(self, CC, CS, apply_curvature_last: float | None = None):
    """At STEER_STEP: the steering frame (the core's, or classic/'s), then the health check and the status on it.
    Returns (can_sends, the curvature asked of the module). apply_curvature_last: the host's last return, which
    classic/ rate-limits from (bp-dev's car controller kept it); None: the last this returned."""
    if self.classic is not None:  # classic steers:
      last = self._classic_curvature_last if apply_curvature_last is None else apply_curvature_last  # rate-limit from the host's last curvature (or our own)
      msgs, self._classic_curvature_last = self._step_classic(self.classic, CC, CS, last)  # run classic
      return msgs, self._classic_curvature_last  # hand back its message and curvature
    blocked = getattr(CS, "steering_tx_blocked", None)  # firmware control: the car state's refused-steering-frame count, if any
    if blocked is not None:  # it has one...
      self._steering_tx_blocked = int(blocked)  # ...store it
      if not self.path_angle:  # rows without path angle...
        # on a row without path angle the count is read here, before the core steers, so a frame refused at the last
        # steering frame is answered by the inactive frame in this one (update() runs before this and still holds the
        # count of the frame before: acting there costs one more refused frame). A path-angle row restarts from the
        # core's ledger of returned frames at the same frame
        self._restart_on_rise(self._steering_tx_blocked)  # ...check for a refusal now (path-angle rows use the ledger instead)
    msgs, commanded = super().step_lateral(CC, CS)  # run firmware control (core/carcontroller_ext.py)
    measured = -CS.out.yawRate / max(CS.out.vEgoRaw, 0.1)  # measured curvature = yaw rate / speed
    self.health.update(self.state, self.pscm_status)  # health check
    at_limit = self.state in REQUEST_STATES and self.pscm_limit == PSCM_LIMIT_REACHED  # at the torque limit while steering?
    self._limit_frames = self._limit_frames + 1 if at_limit else 0  # count steering frames in a row at the limit
    self._status = self._make_status(self.state, self.pscm_status, self.request, commanded, measured, self.limited,  # build the status for the UI/log
                                     self.lat_accel_limit)
    return msgs, commanded  # hand back the message and commanded curvature

  # classic's frame, with firmware control's health check and limit alert added
  def _step_classic(self, classic: ClassicLateral, CC, CS, apply_curvature_last: float):
    """classic/'s steering frame, with firmware control's health check and steering-limit alert on the module's own
    status (they read what the module says, not its firmware)."""
    msgs, commanded = classic.step_lateral(CC, CS, CC.actuators, apply_curvature_last)  # run classic
    status = getattr(CS, "pscm_status", None)  # the module's status message (CAN FD)
    limit = getattr(CS, "pscm_limit", None)  # the module's limit status, from the car state...
    if limit is None and status is not None:  # ...or the status message
      limit = status.limit  # (copy)
    lc_state = getattr(CS, "pscm_lc_state", None)  # the module's lane-centering state, from the car state...
    if lc_state is None and status is not None:  # ...or the status message
      lc_state = status.state  # (copy)
    if not CC.latActive:  # openpilot not steering...
      state = RequestState.off  # ...state: off
    elif classic.human_turn_paused:  # driver's turn...
      state = RequestState.driver_turn  # ...state: driver_turn
    elif not classic.panda_lateral_allowed:  # panda not allowing...
      state = RequestState.waiting_panda  # ...state: waiting for the panda
    elif not classic.lat_active:  # classic sent an inactive frame anyway...
      state = RequestState.off  # the stall blip's inactive pulse (angle mode)
    elif status is not None and status.state == PscmState.denied:  # the module says Denied...
      state = RequestState.denied  # ...state: denied
    elif status is not None and status.state == PscmState.active:  # the module says active...
      state = RequestState.active  # ...state: active
    else:  # otherwise...
      state = RequestState.requesting  # ...state: requesting
    self.state, self.pscm_status = state, status  # store them
    self.pscm_limit = None if limit is None else int(limit)  # limit status as an integer
    self.pscm_state = None if lc_state is None else int(lc_state)  # lane-centering state as an integer
    self.health.update(state, status)  # health check
    at_limit = state in REQUEST_STATES and self.pscm_limit == PSCM_LIMIT_REACHED  # at the torque limit while steering?
    self._limit_frames = self._limit_frames + 1 if at_limit else 0  # count steering frames in a row at the limit
    measured = -CS.out.yawRate / max(CS.out.vEgoRaw, 0.1)  # measured curvature
    self.last_curvature = round(commanded * CURVATURE_TO_CAN)  # curvature sent, in wire steps
    self.last_path_angle = round(-classic.path_angle * PATH_ANGLE_TO_CAN)  # path angle sent, in wire steps (wire's sign)
    # no lateral acceleration limit for the planner: classic/ keeps openpilot's own (0, as on the stock path)
    self._status = self._make_status(state, status, float(CC.actuators.curvature), commanded, measured, False, 0.)  # build the status for the UI/log
    return msgs, commanded  # hand back the message and curvature

  # classic's own UI values (None if classic isn't steering)
  def classic_status(self) -> ClassicStatus | None:
    """classic/'s own values for a BluePilot UI (controllerStateBP's first six fields), or None when it doesn't steer."""
    return self.classic.status() if self.classic is not None else None

  # the angle-mode bits for Lane_Assist_Data1 (None if classic isn't steering)
  def lka_bits(self) -> tuple[bool, float] | None:
    """The angle-mode bits classic/'s panda check reads from the host's own Lane_Assist_Data1 (can/fordcan_ext
    with_angle_mode_bits), or None when classic/ doesn't steer (nothing to add)."""
    return self.classic.lka_bits() if self.classic is not None else None

  # build the status record for the UI and log
  def _make_status(self, state: RequestState, status, request: float, commanded: float, measured: float, limited: bool,
                   lat_accel_limit: float) -> LateralStatus:
    identity = self.match.identity  # part numbers
    reason = self.health.degraded_reason  # health problem text, if any
    return LateralStatus(
      active=True,
      controller=int(self.controller),
      supportLevel=int(self.match.level),
      supportReason=self.match.reason,
      strategy=identity.strategy,
      dataFile=identity.data_file,
      calibration=identity.calibration,
      laneMessage=LANE_MESSAGE,
      requestState=int(state),
      pscmState=self.pscm_state if self.pscm_state is not None else -1,
      pscmLimit=self.pscm_limit if self.pscm_limit is not None else -1,
      pscmCapability=status.capability if status is not None else -1,
      pscmLimitAlert=self._limit_frames >= PSCM_LIMIT_DWELL_FRAMES,
      requestedCurvature=request,
      commandedCurvature=commanded,
      curvature=self.last_curvature / CURVATURE_TO_CAN,
      pathAngle=self.last_path_angle / PATH_ANGLE_TO_CAN,
      pathAngleEnabled=self.path_angle,
      measuredCurvature=measured,
      limited=limited,
      lateralAccelLimit=lat_accel_limit,
      degraded=bool(reason),
      degradedReason=reason,
    )

  # the latest status (for the UI and log)
  def status(self) -> LateralStatus:
    """The last steering frame's values for a BluePilot UI and the log (HOSTS.md). Before the first
    steering frame, and on the stock path (active False) for the whole drive: the support level, its
    reason and the part numbers, as matched at car start."""
    return self._status
