import unittest

from ...can import CANPacker
from ...can.dbc import DBC as DBCFile
from ...car.ford import fordcan
from ...car.ford.interface import CarInterface
from ...car.ford.values import CAR
from ..can import fordcan_ext
from .harness import DBC, decode

PATH_SIGNALS = {  # message -> (builder argument -> DBC signal, the range fordcan_ext clamps it to)
  "LateralMotionControl2": {"path_offset": ("LatCtlPathOffst_L_Actl", fordcan_ext.PATH_OFFSET_RANGE),
                            "path_angle": ("LatCtlPath_An_Actl", fordcan_ext.PATH_ANGLE_RANGE),
                            "curvature": ("LatCtlCurv_No_Actl", fordcan_ext.CURVATURE_RANGE),
                            "curvature_rate": ("LatCtlCrv_NoRate2_Actl", fordcan_ext.CURVATURE_RATE_RANGE_CANFD)},
  "LateralMotionControl": {"path_offset": ("LatCtlPathOffst_L_Actl", fordcan_ext.PATH_OFFSET_RANGE),
                           "path_angle": ("LatCtlPath_An_Actl", fordcan_ext.PATH_ANGLE_RANGE),
                           "curvature": ("LatCtlCurv_No_Actl", fordcan_ext.CURVATURE_RANGE),
                           "curvature_rate": ("LatCtlCurv_NoRate_Actl", fordcan_ext.CURVATURE_RATE_RANGE)},
}


class TestWireClamp(unittest.TestCase):
  """Every path signal goes out inside its DBC range, whatever value the builder is given. The ranges
  are lopsided and the packer wraps: before the clamp, a path angle of -0.5235 rad on the wire (the
  controller's +0.5235, the top of the range, negated) went out as +0.5005."""

  def setUp(self):
    self.packer = CANPacker(DBC)
    self.CAN = fordcan.CanBus(CarInterface.get_non_essential_params(CAR.FORD_F_150_MK14))

  def _build(self, message, **signals):
    values = {"path_offset": 0., "path_angle": 0., "curvature": 0., "curvature_rate": 0., **signals}
    if message == "LateralMotionControl2":
      return fordcan_ext.create_lat_ctl2_msg(self.packer, self.CAN, 1, 0, 1, counter=0, **values)
    return fordcan_ext.create_lat_ctl_msg(self.packer, self.CAN, True, 0, 1, **values)

  def test_ranges_are_the_dbc_ranges(self):
    dbc = DBCFile(DBC)
    for message, signals in PATH_SIGNALS.items():
      sigs = dbc.name_to_msg[message].sigs
      for _, (name, (low, high)) in signals.items():
        sig = sigs[name]
        self.assertAlmostEqual(low, sig.offset, places=9, msg=name)
        self.assertAlmostEqual(high, sig.offset + sig.factor * (2 ** sig.size - 1), places=9, msg=name)

  def test_path_angle_at_the_top_of_its_range_keeps_its_sign(self):
    for message in PATH_SIGNALS:
      sent = decode(self._build(message, path_angle=-0.5235))["LatCtlPath_An_Actl"]
      self.assertAlmostEqual(sent, -0.5, places=6, msg=message)

  def test_every_signal_stays_inside_its_range(self):
    for message, signals in PATH_SIGNALS.items():
      for argument, (name, (low, high)) in signals.items():
        span = high - low
        for i in range(-60, 61):
          value = i / 40 * span  # from 1.5 ranges below zero to 1.5 above
          sent = decode(self._build(message, **{argument: value}))[name]
          expected = min(max(value, low), high)
          with self.subTest(message=message, signal=name, value=value):
            self.assertAlmostEqual(sent, expected, delta=span / 2 ** 9)


if __name__ == "__main__":
  unittest.main()
