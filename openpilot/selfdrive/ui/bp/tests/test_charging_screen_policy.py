"""With the car off and the charging screen open, the display really turns off: a short timeout and no screensaver in its
place. With the charging screen not showing, the normal device timeout and screensaver apply (on purpose)."""
import unittest

from openpilot.selfdrive.ui.bp.charging import screen_policy as sp


class TestChargingScreenPolicy(unittest.TestCase):
  def test_the_display_is_forced_off_only_with_the_car_off_and_the_charging_screen_open(self):
    for ignition, screen_open, expected in (
      (True, True, False),       # car on: the charging screen stays up as long as you want
      (True, False, False),
      (False, True, True),       # car off with the charging screen open
      (False, False, False),     # charging screen not showing: normal timeout and screensaver
    ):
      with self.subTest(ignition=ignition, screen_open=screen_open):
        self.assertIs(sp.screen_off_with_car_off(ignition, screen_open), expected)

  def test_the_car_off_timeout_is_short_but_a_touch_still_shows_the_screen_briefly(self):
    self.assertTrue(0 < sp.CAR_OFF_TIMEOUT_S <= 10)

  def test_the_rule_reports_a_change_once_so_the_countdown_is_not_reset_every_frame(self):
    rule = sp.CarOffScreenRule()
    self.assertIs(rule.update(True, False), False)                   # nothing changed
    self.assertIs(rule.update(False, True), True)                    # car turned off with the charging screen open
    self.assertTrue(rule.active)
    self.assertIs(rule.update(False, True), False)                   # not reported again
    self.assertIs(rule.update(True, True), True)                     # car back on: released
    self.assertFalse(rule.active)
    self.assertIs(rule.update(False, False), False)                  # car off without the charging screen: never active


if __name__ == "__main__":
  unittest.main()
