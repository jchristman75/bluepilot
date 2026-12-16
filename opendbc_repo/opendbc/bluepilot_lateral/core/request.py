"""
BluePilot: when to ask the steering module for lane centering.

The rule: ask only while the module says it can take a request or is already controlling, and while
the panda allows lateral control. In every other case send the inactive frame.

Why not simply ask whenever openpilot wants to steer:
  - A module configured for hands-free driving stops answering after a fault or a dropped frame, and
    stays Unavailable for as long as a request keeps arriving. One inactive frame releases it.
    Asking only when it says Available can't hold it there.
  - A frame that asks while the panda doesn't allow lateral control is refused, and a refused frame
    is a missing frame to the module. The inactive frame is always accepted, so the module keeps
    hearing from us, and the command restarts from zero on both sides when the panda allows again.
  - Denied is the module's answer for a vehicle built or configured without lane centering. Asking
    doesn't change it, and it deserves its own name in the UI rather than a steering fault.

On a car whose module doesn't report its status (CAN), the request follows openpilot and the panda.
"""
from ..host_types import PscmState, PscmStatus, RequestState  # the possible request states, the module's status message, and its lane-centering states

REQUEST_STATES = frozenset({RequestState.requesting, RequestState.active})  # the two states in which we actually send an "active" steering frame


# the decision, in priority order (like an interlock chain: the first condition that trips decides)
def request_state(lat_active: bool, status: PscmStatus | None, panda_allowed: bool) -> RequestState:
  if not lat_active:  # openpilot isn't steering...
    return RequestState.off  # ...so: off (inactive frame)
  if not panda_allowed:  # the panda doesn't allow lateral control right now...
    return RequestState.waiting_panda  # ...so: wait for the panda (inactive frame)
  if status is None:  # this car's module sends no status (older CAN cars)...
    return RequestState.requesting  # ...so: just ask
  if status.state == PscmState.denied:  # the module says Denied (truck built without lane centering, or a fault latched)...
    return RequestState.denied  # ...so: denied (inactive frame, shown in the UI)
  if status.state == PscmState.active:  # the module is already steering for us...
    return RequestState.active  # ...so: keep asking (active)
  if status.state == PscmState.available:  # the module says it can take a request...
    return RequestState.requesting  # ...so: ask
  # anything else (Unavailable, ramping out, unknown): wait for the module, send the inactive frame
  return RequestState.waiting_pscm  # Unavailable, RampOut or an unused value
