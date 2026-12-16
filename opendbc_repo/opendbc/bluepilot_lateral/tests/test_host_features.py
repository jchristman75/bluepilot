"""BluePilot's Ford car code comes whole: a host has every part tests/host.py's FORD_CAR_CODE names, or none (a host with
the hook patch alone). A part bp-full loses fails here, rather than its tests skipping without a word."""
import unittest

from . import host


class TestHostFeatures(unittest.TestCase):
  def test_all_or_none(self):
    have = {name for name, present in host.FORD_CAR_CODE.items() if present}
    if have:
      # a part upstream opendbc gained on its own comes off FORD_CAR_CODE, and its tests stop skipping
      self.assertEqual(set(host.FORD_CAR_CODE) - have, set(), f"a host with part of BluePilot's Ford car code: {sorted(have)}")


if __name__ == "__main__":
  unittest.main()
