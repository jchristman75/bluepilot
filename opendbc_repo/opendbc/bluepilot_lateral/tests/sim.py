"""The controller against the compiled panda safety, on one stream of CAN frames. Not a test module.

Each step packs the car's speed, yaw rates (0x091 every 10 ms, the compensated 0x077 every 20 ms) and steering-module
status into CAN frames, feeds them to the
panda's rx hook and to the host's real Ford car interface, runs the real car controller on the
resulting car state, and hands every steering frame it sends to the panda's tx hook. So what is
tested is what runs: the DBC packing, the car state parsing, the controller, and the C check."""
import math
from dataclasses import dataclass, field

from ...can import CANPacker
from ...car import structs
from ...car.can_definitions import CanData
from ...car.carlog import carlog
from ...car.car_helpers import interfaces
from ...car.ford.values import CAR, FordFlags, FordSafetyFlags
from ...safety import ALTERNATIVE_EXPERIENCE
from ...safety.tests.libsafety import libsafety_py
from ..core.limits import INIT_HOLD
from . import host
from .harness import DBC, F150_2021, FIRMWARE, car_params, table

STEER_ADDRS = (0x3D3, 0x3D6)  # LateralMotionControl, LateralMotionControl2


def _not_the_missing_messages_line(record) -> bool:
  """Drops the car interface's 'CANParser: bus N not valid (timeout or missing)' warning. The simulation sends only the
  messages the steering needs, so the parser always reports the rest missing; on a long run that is thousands of lines
  of noise. Installed only while the simulation's own car interface reads a step (run()), so every other log line, and
  this one from anything else, still prints."""
  return "not valid (timeout or missing)" not in record.getMessage()


def inactive_frame(packer, canfd: bool) -> tuple[int, int, bytes]:
  """An inactive steering frame on the main bus, as (address, bus, data) for make_CANPacket."""
  name = "LateralMotionControl2" if canfd else "LateralMotionControl"
  zero = {"LatCtlCurv_No_Actl": 0, "LatCtlPath_An_Actl": 0, "LatCtlPathOffst_L_Actl": 0, "LatCtlPrecision_D_Rq": 1,
          ("LatCtlCrv_NoRate2_Actl" if canfd else "LatCtlCurv_NoRate_Actl"): 0}
  addr, dat, bus = packer.make_can_msg(name, 0, zero)
  return addr, bus, dat


@dataclass
class Frame:
  step: int
  accepted: bool
  mode: int
  dat: bytes


@dataclass
class Sim:
  car: str = CAR.FORD_F_150_MK14
  module: tuple | None = F150_2021
  params: dict = field(default_factory=lambda: dict(FIRMWARE))  # the startup settings: firmware control on
  # the settings the host publishes every frame (CarControlSP.params), read by BluePilot's own lateral (classic/)
  published: dict = field(default_factory=dict)
  path_angle: bool | None = True  # the rows' path angle switch (harness.table); None: the table as built

  def __post_init__(self):
    assert host.NAME == "sunnypilot", "the simulation drives sunnypilot's car interface"
    self.CP = car_params(self.car, self.module)
    CI = interfaces[self.car]
    self.CP_SP = CI.get_non_essential_params_sp(self.CP, self.car)
    with table(self.path_angle):
      host.init_car(self.CP, self.CP_SP, self.params)
      self.CI = CI(self.CP, self.CP_SP)
    self.canfd = bool(self.CP.flags & FordFlags.CANFD)
    self.safety = libsafety_py.libsafety
    host.set_safety_param(self.safety, self.CP_SP.safetyParam)
    # the safety mode was set the panda's hold before the drive starts at panda time 0 (core/limits.py INIT_HOLD), and
    # an inactive frame went out right after it, from which the hold runs
    set_at = (2 ** 32 - int(INIT_HOLD * 1e6)) & 0xFFFFFFFF
    self.safety.set_timer(set_at)
    self.safety.set_safety_hooks(structs.CarParams.SafetyModel.ford, FordSafetyFlags.CANFD if self.canfd else 0)
    self.safety.init_tests()  # (it sets the timer to 0)
    self.packer = CANPacker(DBC)
    self.safety.set_timer(set_at)
    self.safety.safety_tx_hook(libsafety_py.make_CANPacket(*inactive_frame(self.packer, self.canfd)))
    self.t = 0
    self.step = 0
    self.counters = {"BrakeSysFeatures": 0, "Yaw_Data_FD1": 0}
    self.frames: list[Frame] = []
    self.sent: set[int] = set()  # every address the car controller has sent
    self.panda_allowed = False
    self.tx_blocked = 0           # steering frames the panda refused
    self.reported_blocked = 0     # what the host last told the controller: pandaStates is 10 Hz
    self.count_lag = 0            # steps from the panda's 10 Hz read of its count to the controller (pandaStates' path)
    self._counts: list[tuple[int, int]] = []  # (due step, count) read and not yet delivered
    # frames back to the car interface as pandad returns them: refused on bus + 0xC0, put on the bus on bus + 0x80
    self.returned: list[CanData] = []
    self.echo = True  # False: a host whose pandad returns no frame put on the bus
    self.lose_now = False  # a test's event sets it to lose a step's steering frames (it passes it to run() as deliver)
    self.refuse_next_steering = False  # the next steering frame the panda refuses (a frame the check refuses)
    # the panda's own permission (engage()): the compiled check keeps controls_allowed and controls_allowed_lateral,
    # and the host is told what pandad reports (either flag); False: set_panda_allowed sets it every step
    self.real_permission = False
    self.mads_available = False  # sunnypilot's MADS setting as selfdrived reads it (CarControlSP.mads.available)
    self.speed_2_offset = 0.     # m/s added to 0x202's speed (the engine computer's): a speed mismatch
    self.set_panda_allowed(True)
    self.asked = False  # the last steering frame asked to steer: the module then reports control in progress
    # the driver: the wheel's angle (deg) and the torque on the column (Nm); sent only once set, so a sim that
    # never steers sends the same CAN as before
    self.steering_angle = 0.
    self.steering_torque = 0.
    self._steering_sent = False

  def close(self):
    host.set_safety_param(self.safety, 0)

  def set_panda_allowed(self, allowed: bool):
    self.panda_allowed = allowed
    self.safety.set_controls_allowed(allowed)

  def _can(self, v_ego: float, yaw_rate: float, pscm_state: int, capability: int, yaw_rate_077: float | None = None):
    """One 10 ms of the car's CAN, in the order the modules send it. yaw_rate_077: the brake module's compensated yaw
    rate, rad/s (None: the same as 0x091's), sent every other step (50 Hz)."""
    msgs = [
      self.packer.make_can_msg("BrakeSysFeatures", 0, {"Veh_V_ActlBrk": v_ego * 3.6, "VehVActlBrk_D_Qf": 3,
                                                       "VehVActlBrk_No_Cnt": self.counters["BrakeSysFeatures"] % 16}),
      self.packer.make_can_msg("EngVehicleSpThrottle2", 0, {"Veh_V_ActlEng": (v_ego + self.speed_2_offset) * 3.6,
                                                            "VehVActlEng_D_Qf": 3}),
      self.packer.make_can_msg("Yaw_Data_FD1", 0, {"VehYaw_W_Actl": yaw_rate, "VehYawWActl_D_Qf": 3,
                                                   "VehRollYaw_No_Cnt": self.counters["Yaw_Data_FD1"] % 256}),
      self.packer.make_can_msg("Lane_Assist_Data3_FD1", 0, {"LatCtlSte_D_Stat": pscm_state, "LatCtlCpblty_D_Stat": capability}),
    ]
    if self.step % 2 == 0:
      yaw_077 = yaw_rate if yaw_rate_077 is None else yaw_rate_077
      msgs.append(self.packer.make_can_msg("BrakeSnData_3", 0, {"VehYawComp_W_Actl": math.degrees(yaw_077)}))
    if self.steering_angle or self.steering_torque or self._steering_sent:
      self._steering_sent = True
      msgs += [
        self.packer.make_can_msg("SteeringPinion_Data", 0, {"StePinComp_An_Est": self.steering_angle, "StePinCompAnEst_D_Qf": 3,
                                                            "StePinAn_No_Cnt": self.counters["BrakeSysFeatures"] % 16}),
        self.packer.make_can_msg("EPAS_INFO", 0, {"SteeringColumnTorque": self.steering_torque}),
      ]
    for name in self.counters:
      self.counters[name] += 1
    return msgs

  def _hold_speeds(self, v_ego: float):
    """The brake module's speed during the panda's hold before the drive (0x415, every 20 ms there), at the drive's
    first speed, to the panda and the car interface: the six speed samples the hold waits for as well, and the car's
    speed the car state already reads when the drive starts."""
    frames = []
    for _ in range(6):
      addr, dat, bus = self.packer.make_can_msg("BrakeSysFeatures", 0, {"Veh_V_ActlBrk": v_ego * 3.6, "VehVActlBrk_D_Qf": 3,
                                                                       "VehVActlBrk_No_Cnt": self.counters["BrakeSysFeatures"] % 16})
      self.counters["BrakeSysFeatures"] += 1
      self.safety.safety_rx_hook(libsafety_py.make_CANPacket(addr, bus, dat))
      frames.append(CanData(addr, dat, bus))
    carlog.addFilter(_not_the_missing_messages_line)
    try:
      self.CI.update([(self.t, frames)])
    finally:
      carlog.removeFilter(_not_the_missing_messages_line)

  def run(self, v_ego: float, curvature: float, request: float, lat_active: bool = True, pscm_state: int | None = None,
          capability: int = 1, report_panda: bool = True, deliver: bool = True, enabled: bool = False,
          yaw_rate_077: float | None = None) -> list[Frame]:
    """One 10 ms step: the car at this speed and curvature (controller's sign), openpilot asking for
    this curvature. report_panda False: the host hasn't yet told the controller what the panda allows,
    nor what it refused. deliver False: the steering frames sent in this step never reach the panda (a
    lost send). enabled: openpilot itself engaged (CarControl.enabled); False is sunnypilot's lateral-only engagement
    (MADS) when lat_active is True. pscm_state None: the module as a real one, Available until it is asked and then Active
    (control in progress), so a row that follows the command at once before control leaves that state.
    yaw_rate_077: the compensated yaw rate the brake module sends, rad/s in the car's sign as 0x091's; None: the car's
    yaw rate (no learned offset). Returns the steering frames the panda saw in the step."""
    if pscm_state is None:
      pscm_state = 2 if self.asked else 1
    if self.step == 0:
      self._hold_speeds(v_ego)
    self.t += 10_000_000
    # the panda's clock: 32 bits of microseconds, round every 71.6 minutes. Unmasked, a simulation longer than that stopped
    # with an overflow, as a whole drive's replay did (test_refused_messages TestSimClock pins it)
    self.safety.set_timer((self.t // 1000) & 0xFFFFFFFF)
    msgs = self._can(v_ego, -curvature * v_ego, pscm_state, capability, yaw_rate_077)
    for addr, dat, bus in msgs:
      self.safety.safety_rx_hook(libsafety_py.make_CANPacket(addr, bus, dat))
    if not self.real_permission:
      self.safety.set_controls_allowed(self.panda_allowed)  # the rx hook doesn't see cruise messages here
    carlog.addFilter(_not_the_missing_messages_line)  # quiet the parser's missing-messages warning for this read only
    try:
      self.CI.update([(self.t, [CanData(addr, dat, bus) for addr, dat, bus in msgs] + self.returned)])
    finally:
      carlog.removeFilter(_not_the_missing_messages_line)
    self.returned = []

    CC = structs.CarControl.new_message()
    CC.latActive = lat_active
    CC.enabled = enabled
    CC.actuators.curvature = request
    CC_SP = structs.CarControlSP()
    CC_SP.params = [structs.CarControlSP.Param(key=k, value=str(v).encode()) for k, v in self.published.items()]
    allowed = self.panda_allowed
    if self.real_permission:
      allowed = bool(self.safety.get_controls_allowed() or self.safety.get_controls_allowed_lateral())
    CC_SP.lateralInputs.pandaLateralAllowed = allowed if report_panda else True
    CC_SP.mads.available = self.mads_available
    if report_panda and self.step % 10 == 0:
      self._counts.append((self.step + self.count_lag, self.tx_blocked))
    while self._counts and self._counts[0][0] <= self.step:
      self.reported_blocked = self._counts.pop(0)[1]
    CC_SP.lateralInputs.safetyTxBlocked = self.reported_blocked
    _, sends = self.CI.apply(CC.as_reader(), CC_SP, self.t)

    sent = []
    self.sent.update(addr for addr, _, _ in sends)
    for addr, dat, bus in sends:
      if addr in STEER_ADDRS and deliver:
        if self.refuse_next_steering:
          # refused by the compiled check itself (lateral not allowed for this one frame), so the panda keeps what a
          # refusal leaves it: its last command zero
          self.safety.set_controls_allowed(False)
        accepted = bool(self.safety.safety_tx_hook(libsafety_py.make_CANPacket(addr, bus, dat)))
        if self.refuse_next_steering:
          self.safety.set_controls_allowed(self.panda_allowed)
          assert not accepted, "the check took a frame sent with lateral not allowed"
        self.refuse_next_steering = False
        self.tx_blocked += not accepted
        if not accepted:
          self.returned.append(CanData(addr, dat, bus + 0xC0))
        elif self.echo:
          self.returned.append(CanData(addr, dat, bus + 0x80))
        mode = (dat[0] >> 4) & 0x7 if addr == 0x3D6 else (dat[4] >> 2) & 0x7
        sent.append(Frame(self.step, accepted, mode, dat))
    self.frames += sent
    if sent:
      self.asked = sent[-1].mode == 1
    self.step += 1
    return sent

  def engage(self, mads: bool, cruise: bool):
    """The panda's own engagement, as the car gives it: sunnypilot's MADS setting, then the cruise state (CcStat 5,
    cruise engaged: controls_allowed, and with MADS the lateral flag too; CcStat 3, cruise main only: the lateral flag
    with MADS). From here the compiled check keeps both flags (real_permission)."""
    self.mads_available = mads
    # card's snapshot of the setting, which the panda is configured from and the car controller reads
    mads_bit = ALTERNATIVE_EXPERIENCE.ENABLE_MADS
    self.CP.alternativeExperience = (self.CP.alternativeExperience | mads_bit) if mads else (self.CP.alternativeExperience & ~mads_bit)
    self.safety.set_mads_params(mads, False, False)
    self.safety.set_controls_allowed(False)
    addr, dat, bus = self.packer.make_can_msg("EngBrakeData", 0, {"BpedDrvAppl_D_Actl": 1, "CcStat_D_Actl": 5 if cruise else 3})
    self.safety.safety_rx_hook(libsafety_py.make_CANPacket(addr, bus, dat))
    self.real_permission = True

  def refuse_message(self, addr: int, dat: bytes, bus: int = 0):
    """Another message the panda refused (a cancel press after cruise went to Standby): pandad counts it in
    safetyTxBlocked and returns it on bus + 0xC0."""
    self.tx_blocked += 1
    self.returned.append(CanData(addr, dat, bus + 0xC0))

  @property
  def status(self):
    return self.CI.CC.bp.status()
