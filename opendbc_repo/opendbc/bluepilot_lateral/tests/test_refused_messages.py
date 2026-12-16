"""Only a refused steering frame restarts steering and counts as a blocked frame.

The panda refuses more than steering frames. On a drive on the 2021 Explorer the driver braked out of cruise in a
curve at 93 km/h; openpilot's cancel press reached the panda just after cruise had gone to Standby, and the panda
refused it, as comma's Ford mode does. Every refused message raises pandaStates.safetyTxBlocked, and the controller
took the rise for a refused steering frame: it sent one inactive frame (the module's target fell to zero mid-curve)
and the health check reported blocked messages for the rest of the drive. pandad returns each refused frame on its bus plus 0xC0; the Ford car
interface counts the steering ones (CarState.steering_tx_blocked), and only those act."""
import unittest

from ...car.ford.values import CAR
from .harness import EXPLORER
from .sim import Sim

KPH = 93.
LAT_ACCEL = 0.9  # m/s^2, the drive's curve


class TestRefusedMessages(unittest.TestCase):
  def _curve(self, sim: Sim, steps: int) -> list:
    v = KPH / 3.6
    k = LAT_ACCEL / (v * v)
    out = []
    for _ in range(steps):
      out += sim.run(v, k, k)
    return out

  def test_a_refused_cancel_press_leaves_steering_alone(self):
    sim = Sim(CAR.FORD_EXPLORER_MK6, EXPLORER, path_angle=None)
    try:
      self._curve(sim, 600)
      # the cancel press, twice, as on the drive (CcAslButtnCnclPress on Steering_Data_FD1)
      sim.refuse_message(0x083, bytes(8))
      sim.refuse_message(0x083, bytes(8))
      frames = self._curve(sim, 300)
      self.assertTrue(all(f.accepted for f in frames))
      self.assertTrue(all(f.mode == 1 for f in frames), "an inactive frame was sent after a refused button press")
      self.assertEqual(sim.CI.CS.steering_tx_blocked, 0)
      self.assertFalse(sim.status.degraded)
    finally:
      sim.close()

  def test_a_refused_steering_frame_still_restarts(self):
    sim = Sim(CAR.FORD_EXPLORER_MK6, EXPLORER, path_angle=None)
    try:
      self._curve(sim, 600)
      sim.refuse_next_steering = True
      frames = self._curve(sim, 300)
      self.assertFalse(frames[0].accepted)
      self.assertTrue(any(f.mode == 0 for f in frames[1:20]), "no inactive frame after a refused steering frame")
      # the panda's last command is zero after it; the controller reads the returned frame at its next steering frame
      # and sends the inactive frame then (before, it acted on the count a frame later, so the frame it
      # sent meanwhile was refused too)
      self.assertEqual(frames[1].mode, 0)
      self.assertTrue(frames[1].accepted)
      self.assertEqual(sim.CI.CS.steering_tx_blocked, 1)
    finally:
      sim.close()

  def test_a_refused_steering_frame_restarts_at_once_on_a_row_without_path_angle(self):
    # the 2023-24 Mach-E (LJ9C-14D003-FA with -VDA) steers by curvature alone: one refused frame, as on a row with path
    # angle, the inactive frame at the next steering frame (before, the restart came a steering frame later and the
    # frame sent meanwhile was refused too)
    sim = Sim(CAR.FORD_MUSTANG_MACH_E_MK1, ("LJ9C-14D003-FA", "LJ9C-14D007-VDA"), path_angle=None)
    try:
      self.assertFalse(sim.CI.CC.bp.path_angle)
      self._curve(sim, 600)
      sim.refuse_next_steering = True
      frames = self._curve(sim, 300)
      self.assertFalse(frames[0].accepted)
      self.assertEqual(sum(not f.accepted for f in frames), 1)
      self.assertEqual(frames[1].mode, 0)
      self.assertTrue(frames[1].accepted)
      self.assertEqual(sim.CI.CS.steering_tx_blocked, 1)
    finally:
      sim.close()

  def test_a_refused_steering_frame_whose_return_is_lost_still_restarts(self):
    # the panda's last command is zero after it: the next frame, a curve's worth from zero, is refused and returned
    sim = Sim(CAR.FORD_EXPLORER_MK6, EXPLORER, path_angle=None)
    try:
      self._curve(sim, 600)
      sim.refuse_next_steering = True
      frames = sim.run(KPH / 3.6, LAT_ACCEL / (KPH / 3.6) ** 2, LAT_ACCEL / (KPH / 3.6) ** 2)
      while not frames:
        frames = sim.run(KPH / 3.6, LAT_ACCEL / (KPH / 3.6) ** 2, LAT_ACCEL / (KPH / 3.6) ** 2)
      self.assertFalse(frames[0].accepted)
      sim.returned = []  # lost before the car interface
      frames = self._curve(sim, 300)
      self.assertFalse(frames[0].accepted, "the frame after an unreturned refusal was accepted")
      self.assertTrue(any(f.mode == 0 for f in frames[:12]), "no inactive frame after an unreturned refusal")
      # the first refusal is not counted (its return is lost); the next frame is, and the inactive frame follows it at once
      self.assertEqual(sim.CI.CS.steering_tx_blocked, 1)
    finally:
      sim.close()

  def test_a_refused_button_press_counted_late_leaves_steering_alone(self):
    # the panda's state with the count can reach the controller well after the returned press (a late state, a busy
    # host): the returned press must still match it, and no steering frame was refused
    for lag in (26, 50, 90):
      with self.subTest(count_late_ms=lag * 10):
        sim = Sim(CAR.FORD_EXPLORER_MK6, EXPLORER, path_angle=None)
        try:
          self._curve(sim, 600)
          sim.count_lag = lag
          sim.refuse_message(0x083, bytes(8))
          frames = self._curve(sim, 300)
          self.assertTrue(all(f.mode == 1 for f in frames), "an inactive frame was sent after a refused button press")
          self.assertEqual(sim.CI.CS.steering_tx_blocked, 0)
        finally:
          sim.close()

  def test_refused_presses_on_end_leave_steering_alone(self):
    # the cancel press refused on both buses every frame for 0.3 to 0.6 s, the count 60 ms after the panda reads it
    for steps in (30, 60):
      for phase in range(10):
        with self.subTest(presses_ms=steps * 10, phase=phase):
          sim = Sim(CAR.FORD_EXPLORER_MK6, EXPLORER, path_angle=None)
          try:
            self._curve(sim, 600 + phase)
            sim.count_lag = 6
            v = KPH / 3.6
            frames = []
            for _ in range(steps):
              sim.refuse_message(0x083, bytes(8))
              sim.refuse_message(0x083, bytes(8), bus=2)
              frames += sim.run(v, LAT_ACCEL / v ** 2, LAT_ACCEL / v ** 2)
            frames += self._curve(sim, 300)
            self.assertTrue(all(f.mode == 1 for f in frames), "an inactive frame was sent after refused button presses")
            self.assertEqual(sim.CI.CS.steering_tx_blocked, 0)
          finally:
            sim.close()

  def test_a_press_refused_every_100_ms_leaves_steering_alone(self):
    # one press every 100 ms for 2 s, the count 60 ms after the read: in some phases of the read each return and the
    # count that holds an earlier one reach the controller in the same frame, so the difference stays as it is while
    # both sides move
    for phase in range(10):
      with self.subTest(phase=phase):
        sim = Sim(CAR.FORD_EXPLORER_MK6, EXPLORER, path_angle=None)
        try:
          self._curve(sim, 600 + phase)
          sim.count_lag = 6
          v = KPH / 3.6
          frames = []
          for i in range(200):
            if i % 10 == 0:
              sim.refuse_message(0x083, bytes(8))
            frames += sim.run(v, LAT_ACCEL / v ** 2, LAT_ACCEL / v ** 2)
          frames += self._curve(sim, 300)
          self.assertTrue(all(f.mode == 1 for f in frames), "an inactive frame was sent after refused button presses")
          self.assertEqual(sim.CI.CS.steering_tx_blocked, 0)
        finally:
          sim.close()

  def test_returned_frames_ahead_of_the_pandas_count_restart_nothing(self):
    # pandad returns a refused frame at once; the panda's count comes with its next state, up to 100 ms later
    sim = Sim(CAR.FORD_EXPLORER_MK6, EXPLORER, path_angle=None)
    try:
      self._curve(sim, 601)
      for _ in range(5):
        sim.refuse_message(0x083, bytes(8))
        frames = self._curve(sim, 37)
        self.assertTrue(all(f.mode == 1 for f in frames))
      self.assertTrue(all(f.mode == 1 for f in self._curve(sim, 300)))
      self.assertEqual(sim.CI.CS.steering_tx_blocked, 0)
    finally:
      sim.close()


class TestSimClock(unittest.TestCase):
  """The simulator hands the compiled panda its clock as the panda keeps it: 32 bits of microseconds, round every 71.6
  minutes. Unmasked, a simulation longer than that stopped with an overflow, as a whole drive's replay did. Kept here
  when its own file went."""

  def _frames(self, start_ns: int) -> list:
    from .harness import F150_2021
    sim = Sim(module=F150_2021)
    sim.t = start_ns
    try:
      out = []
      for i in range(300):
        out += sim.run(20.0, 0.002, 0.002, lat_active=i > 50)
      return [(f.accepted, f.mode, f.dat) for f in out]
    finally:
      sim.close()

  def test_a_simulation_past_the_panda_clocks_wrap(self):
    # 71.6 minutes on, the panda's clock reads what it read at the start: the same frames, the same decisions
    self.assertEqual(self._frames(2 ** 32 * 1000), self._frames(0))


class TestSimLog(unittest.TestCase):
  """The simulator sends only the messages the steering needs, so the car interface's parser warns every run that the
  rest are missing. The simulator drops that one warning while it reads its own step, and nothing else."""

  def test_only_the_missing_messages_warning_is_dropped(self):
    from ...car.carlog import carlog
    sim = Sim()
    try:
      with self.assertLogs(carlog, "WARNING") as logs:
        for _ in range(5):
          sim.run(20.0, 0.002, 0.002)
        carlog.warning("another warning")  # any other line still prints
        carlog.warning("CANParser: bus 0 not valid (timeout or missing): 0x91 Yaw_Data_FD1")  # and this one outside a step
    finally:
      sim.close()
    self.assertEqual(logs.output, ["WARNING:carlog:another warning",
                                   "WARNING:carlog:CANParser: bus 0 not valid (timeout or missing): 0x91 Yaw_Data_FD1"])


if __name__ == "__main__":
  unittest.main()
