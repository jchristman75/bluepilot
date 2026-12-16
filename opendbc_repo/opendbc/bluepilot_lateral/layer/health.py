"""
BluePilot: what the steering module itself says about lane centering on this truck, for a line in Settings. Read-only:
nothing here changes the command.

  - the steering module answering Denied while asked: lane centering isn't configured on this truck as built (or a
    fault is latched for the drive). Held for the rest of the drive;
  - the steering module reporting its lane-centering inputs invalid (capability Faulty) while asked: our steering
    frames, or another input it checks, such as a vehicle sensor. CAN FD only: both lines read the CAN FD status frame
    (0x3CC). The 2020-24 Explorer (CAN) reports its lane-centering status on 0x417 but no capability, and neither line
    reads 0x417, so neither shows on it.

How well the car follows the command is not estimated here: commandedCurvature and measuredCurvature are in the status
every frame, so a route gives it. Gain windows and other estimates are not run here.
"""
from ..core.request import REQUEST_STATES  # the two "steering" request states
from ..host_types import PscmCapability, PscmStatus, RequestState  # the module's capability values, status record, request states

# text shown when inputs are reported invalid
PSCM_REASON = "The steering module reports its lane-centering inputs as invalid (our steering messages or a vehicle sensor)"
# text shown when the module answers Denied
NOT_CONFIGURED_REASON = "Lane centering is not configured on this truck: the steering module answers Denied (or it latched a fault for that drive)"


# watches the module's own status while we ask it to steer
class HealthMonitor:
  def __init__(self):
    self.pscm_faulty = False  # the module reports its inputs Faulty right now
    self.not_configured = False  # the module has answered Denied this drive (latched)

  # every steering frame
  def update(self, state: RequestState, status: PscmStatus | None) -> None:
    """Every steering frame: the request state and the module's CAN FD lane-centering status (None on CAN cars)."""
    steering = state in REQUEST_STATES  # are we asking it to steer
    # Faulty only counts while steering, and only on cars that send the status
    self.pscm_faulty = steering and status is not None and status.capability == PscmCapability.faulty
    self.not_configured = self.not_configured or state == RequestState.denied  # Denied latches for the rest of the drive

  # the text for the Settings line ("" when healthy)
  @property
  def degraded_reason(self) -> str:
    """Why support is degraded, or "" when nothing says it is."""
    if self.not_configured:  # Denied first...
      return NOT_CONFIGURED_REASON
    if self.pscm_faulty:  # ...then Faulty
      return PSCM_REASON
    return ""  # otherwise healthy
