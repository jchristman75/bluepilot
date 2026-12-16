"""The steering-limit alert (layer/lateral.py pscmLimitAlert): the module's own torque-limit status, held for
PSCM_LIMIT_DWELL while the controller asks it to steer. The host raises "Turn Exceeds Steering Limit" from it
(BluePilot: selfdrived); rows whose module reports no limit status never set it, so openpilot's own check is all
they have, as before."""
import unittest
from itertools import pairwise
from pathlib import Path

from ...car.ford.carcontroller import CarController as FordCarController
from ...car.ford.values import CAR
from ..core.limits import STEER_DT
from ..host_types import PscmState
from ..layer.lateral import PSCM_LIMIT_DWELL, PSCM_LIMIT_DWELL_FRAMES
from .harness import EXPLORER, F150_2021, FIRMWARE, car_control, car_state, controller, pscm_status

DATA = Path(__file__).parent / "data" / "explorer_0x417_motorway_limit.csv"


def frame(bp, limit, lat_active=True, status=None):
  """One steering frame on the 2020-24 Explorer: the car state's 0x417 limit status (None: no frame yet)."""
  CS = car_state(28.5, -0.0025 * 28.5, status)
  CS.pscm_limit, CS.pscm_lc_state = limit, (None if limit is None else int(PscmState.active))
  bp.step_lateral(car_control(lat_active, 0.0025), CS)
  return bp.status().pscmLimitAlert


class TestLimitAlert(unittest.TestCase):
  def test_the_dwell(self):
    """Status 2 on every steering frame: no alert for the first 0.3 s, then the alert while it stays."""
    self.assertEqual((PSCM_LIMIT_DWELL, PSCM_LIMIT_DWELL_FRAMES), (0.3, 7))
    bp = controller(car=CAR.FORD_EXPLORER_MK6, module=EXPLORER)
    alerts = [frame(bp, 2) for _ in range(20)]
    first = alerts.index(True)
    self.assertAlmostEqual(first * STEER_DT, PSCM_LIMIT_DWELL)
    self.assertTrue(all(alerts[first:]))
    # it ends with the status: close (1), not reached (0), and reached with the driver steering (3) all end it
    for limit in (1, 0, 3):
      for _ in range(10):
        frame(bp, 2)
      self.assertTrue(frame(bp, 2))
      self.assertFalse(frame(bp, limit), limit)

  def test_a_one_frame_blip_does_not_fire(self):
    """The status flickers between 1 and 2 at the limit: runs under the dwell, back to back, never fire."""
    bp = controller(car=CAR.FORD_EXPLORER_MK6, module=EXPLORER)
    for run in (1, 1, 3, 6, 2, 6):
      self.assertFalse(any(frame(bp, 2) for _ in range(run)), run)
      self.assertFalse(frame(bp, 1))

  def test_only_while_asking_the_module_to_steer(self):
    bp = controller(car=CAR.FORD_EXPLORER_MK6, module=EXPLORER)
    self.assertFalse(any(frame(bp, 2, lat_active=False) for _ in range(20)))
    for _ in range(20):
      frame(bp, 2)
    self.assertFalse(frame(bp, 2, lat_active=False))
    # and the dwell starts again
    self.assertFalse(any(frame(bp, 2) for _ in range(PSCM_LIMIT_DWELL_FRAMES - 1)))
    self.assertTrue(frame(bp, 2))

  def test_a_row_with_no_status_never_sets_it(self):
    """No limit status (before 0x417's first frame, or on a module that doesn't send it there: the car state's
    pscm_limit stays None, test_ford.py test_the_explorers_limit_status_is_read_from_0x417): never set, so the host's
    own saturation check is the only one, unchanged. CAN FD rows report it on 0x3CC."""
    bp = controller(car=CAR.FORD_EXPLORER_MK6, module=EXPLORER)
    self.assertFalse(any(frame(bp, None) for _ in range(40)))
    bp = controller(module=F150_2021)
    alerts = []
    for _ in range(20):
      bp.step_lateral(car_control(True, 0.0025), car_state(28.5, -0.0025 * 28.5, pscm_status(PscmState.active, limit=2)))
      alerts.append(bp.status().pscmLimitAlert)
    self.assertEqual(alerts.index(True), PSCM_LIMIT_DWELL_FRAMES - 1)


class TestLimitAlertOnTheDrive(unittest.TestCase):
  def test_the_motorway_curve(self):
    """A drive (2021 Explorer L1MC-14D003-AL with MB5C-14D007-BA): a 102 km/h curve
    taken hands off, where the module reported its torque limit for 8 s and the driver got no alert. Its own 0x417
    frames through the real Ford car interface and car controller, every 10 ms.
    The status flickers between 1 and 2 from 935.17 s, holds 2 for 0.74 s from 935.90 s and for 5.94 s from 936.83 s,
    then flickers under the dwell. The controller reads it on its
    steering frames (every 50 ms), so a dip to 1 shorter than that can fall between two of them: over the five phases
    the frames can have against the drive the alert starts at 935.70-936.23 s, and with selfdrived's 2 s display it
    is one alert to about 944.8 s."""
    from ...car.can_definitions import CanData
    from ...car.ford.interface import CarInterface
    from ...car.structs import CarControl, CarControlSP
    from . import host
    from .harness import car_params
    if host.NAME != "sunnypilot":
      self.skipTest("drives sunnypilot's Ford car interface")
    if not host.FORD_CAR_CODE["limit status on 0x417"]:
      self.skipTest("the host's car state doesn't read the module's limit status on 0x417")
    frames = []
    for line in DATA.read_text().splitlines():
      if not line.startswith("#"):
        t, byte2 = line.split(",")
        frames.append((float(t), int(byte2)))
    CP = car_params(CAR.FORD_EXPLORER_MK6, ("L1MC-14D003-AL", "MB5C-14D007-BA"))
    CP_SP = CarInterface.get_non_essential_params_sp(CP, CAR.FORD_EXPLORER_MK6)
    host.init_car(CP, CP_SP, FIRMWARE)  # the host's car init: firmware control on, as on the drive
    CI = CarInterface(CP, CP_SP)
    cc = CI.CC
    assert isinstance(cc, FordCarController)  # narrows the type for ty: the Ford car controller carries the library
    self.assertTrue(cc.bp.active)
    CC = CarControl.new_message()
    CC.latActive = True
    CC.actuators.curvature = 0.0025  # about 2 m/s^2 at 28.5 m/s, the request on the curve
    alert = []  # (route time, the alert)
    i = 0
    for step in range(925_000, 955_000, 10):
      t = step / 1000
      sends = []
      while i < len(frames) and frames[i][0] <= t:
        sends.append(CanData(0x417, bytes([0, 0, frames[i][1], 0, 0, 0, 0, 0]), 0))
        i += 1
      CI.update([(step * 1_000_000, sends)])
      CI.apply(CC.as_reader(), CarControlSP(), step * 1_000_000)
      alert.append((t, cc.bp.status().pscmLimitAlert))

    def on(a, b):
      return [x for t, x in alert if a <= t < b]

    times = [t for t, x in alert if x]
    self.assertGreaterEqual(times[0], 935.70)  # no flicker before raises it
    self.assertLessEqual(times[0], 936.23)
    self.assertTrue(all(on(937.20, 942.70)))  # the 5.94 s run, past its own dwell
    self.assertFalse(any(on(942.85, 955)))   # the status left 2 at 942.77 s and flickered under the dwell after
    # one alert for the driver: no gap in the module's word as long as selfdrived's 2 s display of steerSaturated
    self.assertLess(max(b - a for a, b in pairwise(times)), 2.0)

if __name__ == "__main__":
  unittest.main()
