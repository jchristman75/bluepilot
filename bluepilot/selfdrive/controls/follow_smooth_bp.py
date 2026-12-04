"""
BluePilot: closer following (BPSmoothFollow).

The MPC regulates to a follow time (standard 1.45 s), then adds the stop/comfort distance on top. On a stop-and-go
city bus (route 59d, +-4 mph every ~8 s at 30-40 mph) that gap is larger than the driver wants at 35 mph, so the
follow time is scaled down by BPFollowGapScale (default 0.75: standard 1.45 s -> 1.09 s) and floored at MIN_T_FOLLOW.
The lead is passed to the MPC exactly as the planner gets it: the model's predicted lead and the radar's lead are
fused by the MPC already, so no lead state is smoothed here.

Pure logic here; the planner adapter at the bottom reads the params.
"""
import numpy as np

from openpilot.common.realtime import DT_MDL
from openpilot.bluepilot.selfdrive.controls.param_flag_bp import read_flag

MIN_T_FOLLOW = 1.0      # s: never follow closer than this in time (plus the MPC's stop distance)
DEFAULT_GAP_SCALE = 0.75
MIN_GAP_SCALE = 0.6


def scaled_t_follow(t_personality: float, scale: float) -> float:
  """The follow time to use: the personality's scaled by `scale`, floored, and never longer than the personality's."""
  return float(min(t_personality, max(t_personality * scale, MIN_T_FOLLOW)))


def _read_float(params, key, default):
  try:
    v = params.get(key, return_default=True)
    return default if v in (None, b"", "") else float(v)
  except Exception:
    return default


class FollowSmoothPlanner:
  """Planner-side adapter: reads BPSmoothFollow (+ BPFollowGapScale) every few seconds (a key this build doesn't know
  reads as off / the default) and hands the MPC the scaled follow time. The radar state passes through unchanged."""

  def __init__(self):
    from openpilot.common.params import Params
    self.params = Params()
    self.enabled = False
    self.gap_scale = DEFAULT_GAP_SCALE
    self.frame = 0

  def _refresh(self):
    if self.frame % int(3 / DT_MDL) == 0:
      self.enabled = read_flag(self.params, "BPSmoothFollow")
      self.gap_scale = float(np.clip(_read_float(self.params, "BPFollowGapScale", DEFAULT_GAP_SCALE), MIN_GAP_SCALE, 1.0))
    self.frame += 1

  def update(self, sm, t_personality: float, t_override):
    """(radarState for the MPC, follow time or None for the personality's own)."""
    self._refresh()
    radar = sm['radarState']
    if not self.enabled:
      return radar, t_override
    t = scaled_t_follow(t_personality, self.gap_scale)
    t = t if t_override is None else min(t, float(t_override))
    return radar, t
