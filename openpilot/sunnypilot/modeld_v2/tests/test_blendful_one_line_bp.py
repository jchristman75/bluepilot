"""BluePilot: Blendful may not build a correction against a sharp turn from one lane line (route 5fb t=211)."""
import numpy as np

from openpilot.common.realtime import DT_MDL
from openpilot.common.test import OpenpilotTestCase
from openpilot.sunnypilot.modeld_v2.blendful import ONE_LINE_FRAC, SHARP_K, Blendful, limit_one_line
from openpilot.sunnypilot.modeld_v2.tests.test_blendful import frame

K, V = 18e-3, 11.0
ONE = (0.9, 0.0)


def run(bf, seconds, k=K, center=-1.0, v=V, **kw):
  return np.array([bf.update(frame(k=k, center=center, **kw), v, True, k) for _ in range(int(seconds / DT_MDL))])


class TestLimitOneLine(OpenpilotTestCase):
  def test_one_line_cannot_build_against_a_sharp_turn(self):
    assert abs(limit_one_line(-4e-3, 0.0, K, 0.0) + ONE_LINE_FRAC * K) < 1e-12
    assert abs(limit_one_line(4e-3, 0.0, -K, 0.0) - ONE_LINE_FRAC * K) < 1e-12

  def test_both_lines_gentle_curves_and_adding_curvature_are_untouched(self):
    assert limit_one_line(-4e-3, 0.0, K, 0.8) == -4e-3
    assert limit_one_line(-4e-3, 0.0, SHARP_K[0], 0.0) == -4e-3
    assert limit_one_line(4e-3, 0.0, K, 0.0) == 4e-3

  def test_what_was_built_with_both_lines_is_not_cut(self):
    assert limit_one_line(-3.9e-3, -4e-3, K, 0.0) == -3.9e-3   # releasing: follow Blendful
    assert limit_one_line(-4.5e-3, -4e-3, K, 0.0) == -4e-3     # growing on one line: held, not grown


class TestBlendfulInASharpTurn(OpenpilotTestCase):
  def test_two_lines_still_correct_a_sharp_turn(self):
    out = run(Blendful(), 5.0)
    assert out.min() < -3 * ONE_LINE_FRAC * K

  def test_one_line_does_not(self):
    out = run(Blendful(), 5.0, probs=ONE)
    assert out.min() >= -ONE_LINE_FRAC * K - 1e-12

  def test_losing_a_line_mid_turn_does_not_step(self):
    bf = Blendful()
    before = run(bf, 5.0)
    after = run(bf, 3.0, probs=ONE)
    assert before[-1] < -3 * ONE_LINE_FRAC * K
    seq = np.r_[before[-1], after]
    assert np.abs(np.diff(seq)).max() <= 2.0 / V ** 2 * DT_MDL + 1e-12   # never faster than Blendful's own release
    assert after.min() >= before[-1] - 1e-4                               # barely grows while the line's probability fades

  def test_a_gentle_curve_on_one_line_is_unchanged(self):
    out = run(Blendful(), 5.0, k=2e-3, center=-0.5, v=20.0, probs=ONE)
    assert out.min() < -2e-4
