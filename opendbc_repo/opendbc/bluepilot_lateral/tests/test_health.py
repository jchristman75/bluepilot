import unittest

from ..layer import health
from ..layer.health import HealthMonitor
from ..host_types import PscmCapability, PscmState, RequestState
from .harness import car_control, car_state, controller, pscm_status


class TestHealth(unittest.TestCase):
  def test_a_module_that_reports_denied_is_not_configured_for_lane_centering(self):
    """Denied while asked: the module isn't configured for lane centering on this truck (or a fault is
    latched for the drive). It says so for the rest of the drive, not a steering fault."""
    m = HealthMonitor()
    m.update(RequestState.denied, pscm_status(PscmState.denied))
    self.assertTrue("not configured on this truck" in m.degraded_reason)
    m.update(RequestState.off, None)
    self.assertTrue("not configured on this truck" in m.degraded_reason)

  def test_module_reporting_its_inputs_invalid(self):
    """Faulty while asked is the module's own word on its lane-centering inputs; while not asked it says nothing."""
    m = HealthMonitor()
    m.update(RequestState.active, pscm_status(2, capability=PscmCapability.faulty))
    self.assertEqual(m.degraded_reason, health.PSCM_REASON)
    m.update(RequestState.off, pscm_status(1, capability=PscmCapability.faulty))
    self.assertEqual(m.degraded_reason, "")

  def test_the_status_carries_the_reason(self):
    """Through the layer: the reason reaches the status a UI and the log read (Settings' support row)."""
    bp = controller()
    bp.step_lateral(car_control(True, 0.001), car_state(20., -0.02, pscm_status(PscmState.active)))
    self.assertEqual((bp.status().degraded, bp.status().degradedReason), (False, ""))
    bp.step_lateral(car_control(True, 0.001), car_state(20., -0.02, pscm_status(PscmState.active, capability=PscmCapability.faulty)))
    self.assertEqual((bp.status().degraded, bp.status().degradedReason), (True, health.PSCM_REASON))


if __name__ == "__main__":
  unittest.main()
