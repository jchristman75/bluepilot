"""Which eGPU badge the MICI onroad view shows: the watts while the big model runs on the eGPU, the pulsing logo while it
loads, and the orange failure logo (the one on the home screen) when the big model tried to load and failed."""

import unittest
from openpilot.selfdrive.ui.bp.lib import egpu_badge as eb






# ---- why it failed ----

PCIE_L0 = 0x78


class TestEgpuBadge(unittest.TestCase):
  def test_the_usage_bar_fill_is_clamped(self):
    for percent, expected in ((None, 0.0), (0, 0.0), (45, 0.45), (100, 1.0), (130, 1.0), (-5, 0.0)):
      with self.subTest(percent=percent):
        self.assertAlmostEqual(eb.usage_fraction(percent), expected)

  def test_the_temperature_text(self):
    for temp, expected in ((47.0, "47°"), (46.6, "47°"), (None, "--°"), (0.0, "--°")):
      with self.subTest(temp=temp):
        assert eb.temp_text(temp) == expected

  def test_the_temperature_color_stops(self):
    for temp, expected in (
      (40.0, (60, 220, 100)), (60.0, (60, 220, 100)),   # green up to 60
      (70.0, (255, 220, 0)),                            # yellow
      (80.0, (255, 140, 0)),                            # orange
      (90.0, (255, 45, 35)), (105.0, (255, 45, 35)),    # red at 90 and above
      (75.0, (255, 180, 0)),                            # halfway yellow -> orange
      (None, (255, 255, 255)),
    ):
      with self.subTest(temp=temp):
        assert eb.temp_color(temp) == expected

  def test_the_badge_for_each_state(self):
    for state, watts_enabled, expected in [
      ("active", True, "watts"),
      ("active", False, None),               # the watts badge follows its own toggle
      ("loading", True, "loading"),
      ("loading", False, None),
      ("failed", True, "failed"),
      ("failed", False, "failed"),           # a failure is shown whatever the wattage toggle says: it means the small model is driving
      ("ready", True, None),
      ("uncompiled", True, None),
      ("disconnected", True, None),          # no eGPU connected: nothing to report
    ]:
      with self.subTest(state=state, watts_enabled=watts_enabled, expected=expected):
        assert eb.badge_mode(state, watts_enabled) == expected

  def test_failed_and_loading_never_show_the_watts(self):
    assert eb.badge_mode("failed", True) != "watts" and eb.badge_mode("loading", True) != "watts"

  def test_the_reason_for_a_failed_big_model(self):
    for kw, expected in [
      ({"present": False}, "NO USB"),                                                       # the bridge isn't enumerated (routes 574-577)
      ({"present": True, "supply_mv": 0, "supply_fault": False, "ltssm": 0}, "NO 12V"),              # bridge there, 0 V at the board (routes 57b-57e)
      ({"present": True, "supply_mv": 14000, "supply_fault": True, "ltssm": PCIE_L0}, "NO 12V"),     # a supply fault counts as power lost
      ({"present": True, "supply_mv": 4999, "supply_fault": False, "ltssm": 0}, "NO 12V"),           # just under the stock "powered" threshold
      ({"present": True, "supply_mv": 13000, "supply_fault": False, "ltssm": 0}, "GPU LINK"),        # powered but the PCIe link to the GPU is down
      ({"present": True, "supply_mv": 13000, "supply_fault": False, "ltssm": PCIE_L0}, "MODEL"),     # powered and linked: the model itself failed
    ]:
      with self.subTest(kw=kw, expected=expected):
        base = {"present": True, "supply_mv": 13000, "supply_fault": False, "ltssm": PCIE_L0, "state_alive": True}
        base.update(kw)
        assert eb.failure_reason(**base) == expected

  def test_without_chestnut_state_data_the_reason_is_generic_not_a_guess(self):
    assert eb.failure_reason(present=True, supply_mv=0, supply_fault=False, ltssm=0, state_alive=False) == "FAILED"
    assert eb.failure_reason(present=False, supply_mv=0, supply_fault=False, ltssm=0, state_alive=False) == "NO USB"

  def test_reasons_are_short_enough_for_the_badge(self):
    for r in ("NO USB", "NO 12V", "GPU LINK", "MODEL", "FAILED"):
      assert len(r) <= 8


if __name__ == "__main__":
  unittest.main()
