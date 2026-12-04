import unittest
from unittest import mock

from openpilot.bluepilot.ui.lib.branding_bp import brand
from openpilot.system.ui.lib.multilang import multilang


class TestBrandingStrings(unittest.TestCase):
  def test_the_name_is_swapped(self):
    self.assertEqual(brand("Enable sunnypilot"), "Enable BluePilot")
    self.assertEqual(brand("reset all sunnypilot settings."), "reset all BluePilot settings.")
    self.assertEqual(brand("sunnypilot's driving"), "BluePilot's driving")

  def test_urls_and_paths_are_left_alone(self):
    for s in ("https://sunnypilot.ai/terms", "see sunnypilot.ai/terms", "github.com/sunnypilot/sunnypilot", "/data/sunnypilot-x"):
      self.assertEqual(brand(s), s)

  def test_alpha_longitudinal_keeps_the_upstream_name(self):
    self.assertEqual(brand("sunnypilot Longitudinal Control (Alpha)"), "openpilot Longitudinal Control (Alpha)")

  def test_tr_applies_it_on_bluepilot_only(self):
    with mock.patch("openpilot.system.ui.lib.multilang.is_bluepilot", return_value=True):
      self.assertEqual(multilang.tr("Enable sunnypilot"), "Enable BluePilot")
    with mock.patch("openpilot.system.ui.lib.multilang.is_bluepilot", return_value=False):
      self.assertEqual(multilang.tr("Enable sunnypilot"), "Enable sunnypilot")


if __name__ == "__main__":
  unittest.main()
