"""BluePilot: the types a host hands the library and reads back from it (HOSTS.md).

Standard library only: opendbc/car/structs.py imports LateralInputs for CarControlSP, so an import of
anything in opendbc here would be an import cycle."""
# ---- plain-English guide ----
# The records passed between openpilot/sunnypilot (the "host") and this library:
#   LateralInputs  - what the host hands in every frame (model path, lane lines, learned params, panda state)
#   PscmStatus     - the steering module's own lane-centering status message
#   RequestState / LateralController / SupportLevel - numbered states shown in the UI and log
#   LateralStatus / ClassicStatus - what the library hands back for the UI and log
# ---------------------------------
from dataclasses import dataclass, field  # fixed record types
from enum import IntEnum  # numbered choices

# The model's prediction grid: every path array in LateralInputs has MODEL_PATH_POINTS entries at these
# times, openpilot's ModelConstants.T_IDXS (t = 10 * (i / 32)^2).
MODEL_PATH_POINTS = 33  # the model predicts 33 points along the path
MODEL_T_IDXS = [10.0 * (i / 32) ** 2 for i in range(MODEL_PATH_POINTS)]  # their times, 0 to 10 s, closer together near now


@dataclass
class LateralInputs:
  """Per-frame inputs for the Ford lateral control, filled by the host so opendbc never subscribes to
  messaging and a replay of the logged inputs gives the same frames.

  Firmware control (core/) reads pandaLateralAllowed, safetyTxBlocked and pandaCarSafety; its command is built from
  the planner's curvature (CarControl.actuators.curvature) alone. BluePilot's own lateral (classic/) reads the model,
  vehicle-parameter and delay fields too (predicted curvature, lane positioning, the pinion measurement)."""
  valid: bool = False                     # producer saw model + vehicle params and filled every model field below
  pathYawRate: list[float] = field(default_factory=list)  # modelV2.orientationRate.z, 33 points over T_IDXS
  pathX: list[float] = field(default_factory=list)        # modelV2.position.x
  pathY: list[float] = field(default_factory=list)        # modelV2.position.y
  laneLineLeftX: list[float] = field(default_factory=list)   # modelV2.laneLines[1]
  laneLineLeftY: list[float] = field(default_factory=list)
  laneLineRightX: list[float] = field(default_factory=list)  # modelV2.laneLines[2]
  laneLineRightY: list[float] = field(default_factory=list)
  laneLineProbs: list[float] = field(default_factory=list)   # 4 entries
  laneLineStds: list[float] = field(default_factory=list)
  laneChangeState: int = 0      # modelV2.meta.laneChangeState
  laneChangeDirection: int = 0  # modelV2.meta.laneChangeDirection
  steerRatio: float = 0.0       # vehicleParameters
  stiffnessFactor: float = 0.0
  roll: float = 0.0
  angleOffsetDeg: float = 0.0
  lateralDelay: float = 0.0     # lateralDelay.lateralDelay
  # pandaStates: every panda allows lateral control (controlsAllowed, or the host's lateral-only
  # engagement). True until the host has seen a panda state, so a host that doesn't fill it changes nothing.
  pandaLateralAllowed: bool = True
  safetyTxBlocked: int = 0      # pandaStates.safetyTxBlocked, summed over the pandas
  # pandaStates: current (alive), and every panda runs a car's safety mode (not silent, no output, ELM327 or all
  # output). The panda takes no steering frame for a while after its mode is set. True until the host has seen a
  # panda state, so a host that doesn't fill it changes nothing.
  pandaCarSafety: bool = True


class PscmState(IntEnum):
  """LatCtlSte_D_Stat: what the steering module says about lane centering."""
  unavailable = 0
  available = 1
  active = 2      # ContLatControlInProgress
  ramp_out = 3
  denied = 4      # lane centering is not configured on this vehicle, or a fault is latched for the drive


class PscmCapability(IntEnum):
  """LatCtlCpblty_D_Stat."""
  none = 0
  limited = 1
  extended = 2    # vehicles configured for hands-free driving
  faulty = 3      # the module's lane-centering inputs are invalid: our steering frames, or another input it checks


@dataclass(frozen=True)
class PscmStatus:
  """Lane_Assist_Data3_FD1, the steering module's lane-centering status, as the host's car state read it
  this frame. A host sets it on its CarState as `pscm_status` on cars whose module fills the message
  (CAN FD); None means the car doesn't report it."""
  state: int                 # LatCtlSte_D_Stat (PscmState; 5-7 are unused)
  limit: int                 # LatCtlLim_D_Stat: 0 not reached, 1 close, 2 reached, 3 reached with the driver steering
  capability: int            # LatCtlCpblty_D_Stat (PscmCapability)
  available: int             # LaActAvail_D_Actl: bit 0 lane-departure warning, bit 1 lane keeping
  deny: bool                 # LaActDeny_B_Actl
  hands_off: bool            # LaHandsOff_B_Actl
  hands_on_confidence: bool  # TjaHandsOnCnfdnc_B_Est

  @classmethod
  # read the status out of the parsed CAN signals
  def from_can(cls, signals) -> "PscmStatus":
    """signals: the parsed Lane_Assist_Data3_FD1 (signal name -> value)."""
    return cls(
      state=int(signals["LatCtlSte_D_Stat"]),
      limit=int(signals["LatCtlLim_D_Stat"]),
      capability=int(signals["LatCtlCpblty_D_Stat"]),
      available=int(signals["LaActAvail_D_Actl"]),
      deny=bool(signals["LaActDeny_B_Actl"]),
      hands_off=bool(signals["LaHandsOff_B_Actl"]),
      hands_on_confidence=bool(signals["TjaHandsOnCnfdnc_B_Est"]),
    )


class RequestState(IntEnum):
  """What the controller is doing about lane centering this frame (core/request.py)."""
  off = 0           # lateral control isn't wanted
  requesting = 1    # asking the steering module; it hasn't reported control yet, or doesn't report at all
  active = 2        # the steering module reports control in progress
  waiting_pscm = 3  # wanted, but the steering module says it can't take a request now: nothing is asked
  waiting_panda = 4 # wanted, but the panda doesn't allow lateral control: nothing is asked
  denied = 5        # the steering module reports Denied: lane centering isn't available on this vehicle
  # the driver holds the wheel through a turn of their own: the inactive frame, which resets the module's curvature
  # filter (core/human_turn.py); steering ramps in from zero on release
  driver_turn = 6


class LateralController(IntEnum):
  """Who steers this car, chosen at car init from the startup bits (core/values_ext.ford_safety_param)."""
  stock = 0     # comma's stock Ford command and check: "Disable BP Lateral Control"
  classic = 1   # BluePilot's own lateral (classic/, bp-dev's) with its tuning: no firmware row, or the setting off
  firmware = 2  # firmware control: the steering module's own numbers from its table row (core/)


class SupportLevel(IntEnum):
  """How BluePilot steers this car (core/strategy.py)."""
  fallback = 0   # comma's stock command: the steering module's software isn't in the table
  curvature = 1  # BluePilot's controller, on a module whose numbers come from its own calibration
  full = 2       # the same, and the table row was confirmed against the module itself or on a drive
  not_supported = 3  # the module is known and takes no lane message built here: the host runs dashcam only


@dataclass
class LateralStatus:
  """This frame's values for a BluePilot UI and for the log, from BluePilotLateral.status()."""
  active: bool = False                 # BluePilot's controller ran this frame (False: the stock command did)
  controller: int = int(LateralController.stock)  # who steers this car (LateralController), from car init
  supportLevel: int = int(SupportLevel.fallback)
  supportReason: str = ""              # why this level, in words (core/strategy.py)
  strategy: str = ""                   # the steering module's part numbers as read this start; "" = no answer
  dataFile: str = ""
  calibration: str = ""
  laneMessage: str = ""                # "path": Ford's path message, the one form the frames take
  requestState: int = int(RequestState.off)
  pscmState: int = -1                  # the module's lane-centering status (PscmState), from the frame it is sent in; -1: none
  pscmLimit: int = -1                  # the module's limit status (PscmStatus.limit), from the frame it is sent in; -1: none
  pscmCapability: int = -1
  # the module has reported its torque limit reached (limit 2) on every steering frame for PSCM_LIMIT_DWELL while the
  # controller asks it to steer (layer/lateral.py): the host's steering-limit alert. False where it reports no limit
  pscmLimitAlert: bool = False
  requestedCurvature: float = 0.0      # the planner's curvature, 1/m
  commandedCurvature: float = 0.0      # what the module is asked to steer for: curvature + its gain * path angle
  curvature: float = 0.0               # the curvature signal sent, 1/m
  pathAngle: float = 0.0               # the path angle signal sent, rad
  pathAngleEnabled: bool = False       # path angle is switched on for this module's table row, and the panda was told
  measuredCurvature: float = 0.0       # yaw rate over speed, 1/m
  limited: bool = False                # the panda's window held the command back
  lateralAccelLimit: float = 0.0       # the most lateral acceleration asked for at this speed, m/s^2 (for the planner)
  lag: float = 0.0                     # kept for the layout: 0, no row carries a lag (core/strategy.py StrategyRow.lag)
  # health (layer/health.py): what the module says, Denied or its inputs Faulty
  degraded: bool = False
  degradedReason: str = ""


@dataclass
class ClassicStatus:
  """This frame's values from BluePilot's own lateral (classic/) for a BluePilot UI, as bp-dev publishes them
  (controllerStateBP's first six fields and its lateral mode). Only while classic/ steers the car."""
  lateralUncertainty: float = 0.0          # from whichever strategy ran last
  angleRateLimited: bool = False           # angle mode: the path_angle soft-ROC clip bit this frame
  curvatureRateLimited: bool = False       # angle mode: the equivalent curvature would have been rate-limited
  curvatureDeviationLimited: bool = False  # either mode: the current-curvature error clip constrained the command
  humanTurnLateralPaused: bool = False     # either mode: lateral sent inactive during the driver's own turn
  stallBlipActive: bool = False            # angle mode: the brief mode-0 pulse after a post-override stall
  primary_lateral_control: int = 0         # 0 = curvature, 1 = angle
