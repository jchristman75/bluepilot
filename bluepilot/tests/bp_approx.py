"""A pytest.approx stand-in for unittest tests: equal within a relative (default 1e-6) or absolute tolerance."""
import math


class approx:
  def __init__(self, expected, rel=1e-6, abs=1e-12):  # noqa: A002 (pytest.approx's kwarg name)
    self.expected, self.rel, self.abs = expected, rel, abs

  def __eq__(self, other):
    if isinstance(self.expected, (list, tuple)):
      return len(other) == len(self.expected) and all(o == approx(e, self.rel, self.abs) for o, e in zip(other, self.expected, strict=True))
    return math.isclose(other, self.expected, rel_tol=self.rel, abs_tol=self.abs)

  def __repr__(self):
    return f"approx({self.expected!r})"
