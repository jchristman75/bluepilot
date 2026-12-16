"""
BluePilot: angle-mode "advanced lane positioning" -- a curvature-domain trim toward true
lane-line center (plus an optional user left/right bias), for use with path_angle-primary
control (``lateral_angle_ext.py``).

Under curvature-primary control, lane positioning rode on a second DBC signal (path_angle as
a heading trim, c3) layered on top of curvature (c1, the primary). In angle mode, path_angle
IS the primary signal -- there is no separate trim slot on the wire. An earlier attempt ported
the old PID controller as an additive delta on the *final* path_angle value and it never tracked
lane center correctly: path_angle there is a derived quantity (``kappa_cmd * v_ego *
curvature_factor``), so an additive trim in that domain has the wrong (inverted) speed-dependence
for a lane-centering nudge, and it bypasses every limiter angle mode already applies to
``kappa_cmd`` (deviation clip, PSCM-saturation clamp, DBC clip, soft ROC).

This class instead computes a small correction in the **curvature domain**, meant to be added to
``kappa_cmd`` before any of those limiters run -- so the correction automatically inherits all of
them, with no new safety-relevant code path. The core is ported from StarPilot's
``selfdrive/controls/lib/lane_centering.py`` (``LaneCenteringController``, by jc01rho; see
CREDITS.md), which applies its trim the same way: on the universal ``desired_curvature`` signal,
upstream of any car-specific actuator conversion. The geometry here
(``raw_correction = 2*error / lookahead**2``) is the same ``y ~= 1/2 * kappa * x**2`` relation
BluePilot already uses for PSCM d_ref / path_angle elsewhere in this package, solved for the
curvature that would eliminate a lateral position error at the lookahead distance.

**Model-position fallback (blend, not hard gate)**: mirrors ``lateral_curv_ext.py``'s
``path_offset`` blend of ``path_offset_position`` (the model's own predicted path -- a "no
correction" baseline) vs. ``path_offset_lanelines`` (the geometric lane center), weighted by a
laneline confidence score. The *target* we correct toward is that same blend here, so:

- Good lane lines (confidence -> 1): target -> lane-line center + offset (full centering + bias).
- No/poor lane lines (confidence -> 0): target -> the model's own current path + offset, i.e. the
  correction reduces to *just* the user's left/right bias riding on top of whatever the model
  already wants to do -- it never goes to zero just because lane lines dropped out. This is the
  case that matters on center-stripe-only roads with a curbed edge: there's no reliable lane line
  to center between, but the user's bias should still nudge the car off the curb.

Confidence uses the exact formula and breakpoints ``lateral_curv_ext.py`` already uses for
``laneline_confidence`` / ``min_laneline_confidence_bp`` (smooth width-tolerance + laneline probs,
not a hard cutoff) -- reusing an already-tuned, production formula instead of inventing a second one.
"""
import numpy as np  # math on arrays
from numpy import interp  # table interpolation

# Laneline confidence blend -- ported verbatim from lateral_curv_ext.py's path_offset blend
# (laneline_width_tolerance / min_laneline_confidence_bp) so both control schemes agree on what
# "good lane lines" means.
# lane width points, m
_WIDTH_TOLERANCE_BP = (2.4, 2.8, 3.75, 4.25)  # m - the floor is added from StarPilot
# confidence factor at each width (0 if narrower than 2.4 m)
_WIDTH_TOLERANCE_V = (0.0, 0.81, 0.81, 0.59) # Adds StarPilot's low edge
# lane-line position uncertainty points, m
_STD_TOLERANCE_BP = (0.3, 0.5) #0.3 is from StarPilot to define bad references
# confidence factor: 0.81 when sure, 0 when unsure
_STD_TOLERANCE_V = (0.81, 0.0) #0.81 is a known good value and allows it to fade to zero as std increases
_CONFIDENCE_BP = (0.6, 0.8)  # overall confidence: 0.6 -> no trust, 0.8 -> full trust
_CONFIDENCE_V = (0.0, 1.0)  # (trust 0..1)

# Speed ramp: reuses curvature-mode's already-tuned centering-authority envelope
# (LC_PID_speed_bp/v in lateral_curv_ext.py) instead of inventing a new one.
_SPEED_RAMP_BP = (0.0, 9.0, 15.0)  # m/s
_SPEED_RAMP_V = (0.0, 0.0, 1.0)  # trim off below 9 m/s, full at 15 m/s

# Lookahead distance for the position-error sample, clipped to a sane range (m).
_LOOKAHEAD_MIN_M = 8.0  # look at least 8 m ahead
_LOOKAHEAD_MAX_M = 35.0  # and at most 35 m

# Hard safety ceiling on the raw correction magnitude (1/m) -- fixed, not a "feel" knob, same
# treatment as _PSCM_SAT_UNWIND_RATE / _soft_roc in lateral_angle_ext.py.
_MAX_RAW_CORRECTION = 0.004  # the trim may never be more than 0.004 1/m

# First-order smoothing time constant (s) -- avoids abrupt jumps in the trim.
_SMOOTH_TAU_S = 0.4  # smoothing time constant, s

# Rate-of-change limit on the applied correction (1/m per 20 Hz tick), independent of the
# smoothing filter above. The filter alone still has its *fastest* slew immediately after a
# target jump -- its per-tick step is proportional to how far the target moved, so a large,
# sudden confidence swing (e.g. crossing into/out of a too-wide merge lane, or lane lines
# dropping out entirely while the model's own path and the laneline center disagree) can still
# produce a big single-tick correction change even though it's technically "smoothed". This caps
# that step explicitly, the same way path_angle's own soft ROC (lateral_angle_ext.py) and
# curvature mode's LC_path_angle_ROC (lateral_curv_ext.py) rate-limit their outputs. At this
# rate, crossing the full -_MAX_RAW_CORRECTION..+_MAX_RAW_CORRECTION span takes ~2.7s; a more
# typical confidence-transition jump (a fraction of that) resolves proportionally faster.
_CORRECTION_ROC_PER_TICK = 0.00015  # most the trim may change per frame, 1/m


# the lane-centering trim: a small extra curvature that steers toward lane center (+ user offset)
class LaneCenterTrim:
  def __init__(self):
    self._correction = 0.0  # the trim currently applied, 1/m

  # clear it
  def reset(self) -> None:
    self._correction = 0.0

  # every frame: returns the curvature with the trim added
  def update(self, kappa_cmd: float, model, v_ego: float, enabled: bool, offset: float,
             gain: float, lat_active: bool, lane_change: bool, lane_full: bool = True) -> float:
    """Returns ``kappa_cmd``, nudged toward (lane-blend target + ``offset``) when active.

    ``offset`` (m): positive shifts the target right, negative left (same sign convention as
    curvature mode's ``custom_path_offset_curv``). Applied whether or not lane lines are usable
    -- see module docstring.
    ``gain`` (0.0-1.0): user-tunable authority -- how much of the (already magnitude-clipped)
    raw correction is actually applied. 0 disables the trim's effect without disabling detection.
    ``lane_full`` (``enable_lane_full_mode_ang``, default on): off treats the lane lines as untrusted
    (scale 0 in _laneline_blend), so the target is the model's own path + ``offset`` whatever the lines say.

    The applied correction is both exponentially smoothed (_SMOOTH_TAU_S) and rate-limited
    (_CORRECTION_ROC_PER_TICK) -- see the constants above -- so a lane-line-confidence
    transition (e.g. a merge lane too wide to be trusted, then narrowing back into range) eases
    into its new target instead of snapping.
    """
    if not enabled or not lat_active or lane_change or model is None:  # trim off, not steering, changing lanes, or no model...
      self.reset()  # ...clear it
      return kappa_cmd  # ...and leave the curvature as is

    speed_factor = float(interp(v_ego, _SPEED_RAMP_BP, _SPEED_RAMP_V))  # speed factor: 0 below 9 m/s, 1 at 15 m/s
    if speed_factor <= 0.0:  # too slow...
      self.reset()  # ...clear it
      return kappa_cmd  # ...unchanged
    if not (np.isfinite(offset) and np.isfinite(gain)): #stops not a number from getting to steering command; validation of number
      self.reset()  # bad setting values...
      return kappa_cmd  # ...clear it
# ...unchanged

    valid, raw = self._raw_correction(model, v_ego, offset, lane_full)  # how much curvature would remove the position error
    if not valid:  # model's path unusable...
      # Only true failure case now: model.position itself is unusable, so there's no baseline
      # to offset from at all (see _raw_correction). Lane-line-only failures fall back to the
      # model-position blend instead of landing here.
      self.reset()  # ...clear it
      return kappa_cmd  # ...unchanged

    # target trim = raw (clamped to +/- 0.004) x user strength (0-1) x speed factor
    target = float(np.clip(raw, -_MAX_RAW_CORRECTION, _MAX_RAW_CORRECTION)) * float(np.clip(gain, 0.0, 1.0)) * speed_factor
    # first-order filter coefficient for a 0.4 s time constant at 20 Hz
    alpha = 1.0 - np.exp(-0.05 / _SMOOTH_TAU_S)  # BluePilot lateral tick is 20 Hz (dt=0.05s)
    filtered = float(alpha * target + (1.0 - alpha) * self._correction)  # filtered = alpha x target + (1 - alpha) x previous
    # Rate-of-change limit -- see _CORRECTION_ROC_PER_TICK. Bounds the correction's own per-tick
    # delta on top of the exponential filter above, so a lane-line-confidence transition can't
    # snap the trim toward its new target in one or two frames.
    self._correction = float(np.clip(filtered, self._correction - _CORRECTION_ROC_PER_TICK,  # and rate-limited to 0.00015 per frame
                                      self._correction + _CORRECTION_ROC_PER_TICK))
    return kappa_cmd + self._correction  # add the trim to the curvature

  # (UI value) the trim applied, 1/m
  @property
  def correction(self) -> float:
    """Telemetry: last applied correction (1/m)."""
    return self._correction

  # the raw trim: the curvature that would move the car from the model's path to the target at the lookahead distance
  def _raw_correction(self, model, v_ego: float, offset: float, lane_full: bool) -> tuple[bool, float]:
    try:
      pos_x = np.asarray(model.position.x, dtype=float)  # model's path, distance ahead (m)
      pos_y = np.asarray(model.position.y, dtype=float)  # model's path, sideways position (m)
      if pos_x.size < 2 or pos_x.size != pos_y.size:  # too short or mismatched...
        return False, 0.0  # ...unusable
      if not (np.isfinite(pos_x).all() and np.isfinite(pos_y).all() and np.all(np.diff(pos_x) > 0)):  # any bad numbers, or distances not increasing...
        return False, 0.0  # ...unusable

      lookahead = float(np.clip(v_ego, _LOOKAHEAD_MIN_M, _LOOKAHEAD_MAX_M))  # lookahead = speed in m/s, used as meters, clamped 8-35 m
      model_y = float(np.interp(lookahead, pos_x, pos_y))  # model's sideways position at that distance
    except (AttributeError, IndexError, TypeError, ValueError):  # any error reading the model...
      return False, 0.0  # ...unusable

    # Laneline contribution, blended in by confidence. scale=0 (model-position-only, i.e. just
    # the user's offset bias) whenever lines are missing, low-confidence, or structurally bad --
    # see _laneline_blend for the confidence formula (ported from lateral_curv_ext.py).
    scale, laneline_center_y = self._laneline_blend(model, lookahead, lane_full)  # lane-line trust (0..1) and the lane center at the lookahead
    target_y = model_y * (1.0 - scale) + laneline_center_y * scale  # target = blend of model path and lane center by trust

    error = (target_y + offset) - model_y  # error = (target + user offset) - model path
    raw = 2.0 * error / (lookahead ** 2)  # curvature to close it: y = 1/2 x curvature x x^2, so curvature = 2 y / x^2
    return True, float(raw)  # good result

  # how much to trust the lane lines, and where their center is
  def _laneline_blend(self, model, lookahead: float, lane_full: bool) -> tuple[float, float]:
    """Returns (scale, laneline_center_y). scale=0 whenever lanelines can't be trusted (missing,
    low-probability, structurally invalid) or Lanefull is off -- center_y is unused/meaningless in
    that case since it's weighted out by scale in the caller's blend."""
    if not lane_full:  # Lane Full off...
      return 0.0, 0.0  # ...don't trust lane lines
    try:
      lane_lines = model.laneLines  # the model's lane lines (0 far left, 1 left, 2 right, 3 far right)
      probs = model.laneLineProbs  # how likely each line exists
      stds = model.laneLineStds # a line could exist but this verifies how sure it is of where it is
      if len(lane_lines) < 3 or len(probs) < 3 or len(stds) < 3:  # too few lines...
        return 0.0, 0.0  # ...no trust

      left_x = np.asarray(lane_lines[1].x, dtype=float)  # left line distances
      left_y = np.asarray(lane_lines[1].y, dtype=float)  # left line positions
      right_x = np.asarray(lane_lines[2].x, dtype=float)  # right line distances
      right_y = np.asarray(lane_lines[2].y, dtype=float)  # right line positions
      if (left_x.size < 2 or left_x.size != left_y.size or  # too short or mismatched...
          right_x.size < 2 or right_x.size != right_y.size):
        return 0.0, 0.0  # ...no trust
      if not (np.isfinite(left_x).all() and np.isfinite(left_y).all() and  # bad numbers...
              np.isfinite(right_x).all() and np.isfinite(right_y).all()):
        return 0.0, 0.0  # ...no trust
      if not (np.all(np.diff(left_x) > 0) and np.all(np.diff(right_x) > 0)):  # distances not increasing...
        return 0.0, 0.0  # ...no trust
      if not all(np.isfinite(v) for v in (probs[1], probs[2], stds[1], stds[2])):  # bad probability/uncertainty numbers...
        # Unlike the arrays above, a NaN here doesn't raise -- it flows straight into min()/
        # np.interp() and poisons confidence (and therefore the correction) with a NaN that
        # survives every subsequent frame until a hard reset, instead of erroring or getting
        # clipped like everything else in this function.
        return 0.0, 0.0  # ...no trust

      left = float(np.interp(lookahead, left_x, left_y))  # left line position at the lookahead
      right = float(np.interp(lookahead, right_x, right_y))  # right line position at the lookahead
      width = right - left  # lane width

      # Same confidence formula as lateral_curv_ext.py's path_offset blend: width-tolerance
      # (penalizes implausibly wide/merging-looking detections) combined with per-line
      # probability via min() -- a single missing/unreliable line (e.g. no line on the curb
      # side, only a center stripe) drags confidence toward 0 on its own.
      width_tolerance = float(np.interp(width, _WIDTH_TOLERANCE_BP, _WIDTH_TOLERANCE_V))  # trust from width
      # StarPilot stopped at 0.3, this fades the std through the table
      # trust from position uncertainty (worse of the two lines)
      std_tolerance = float(np.interp(max(float(stds[1]), float(stds[2])), _STD_TOLERANCE_BP, _STD_TOLERANCE_V))
      # overall trust = the weakest of: left prob, right prob, width, uncertainty
      confidence = min(float(probs[1]), float(probs[2]), width_tolerance, std_tolerance) #confidence is the weakest signal
      scale = float(np.clip(np.interp(confidence, _CONFIDENCE_BP, _CONFIDENCE_V), 0.0, 1.0))  # convert to a 0..1 scale (0.6 -> 0, 0.8 -> 1)
      center_y = 0.5 * (left + right)  # lane center = midpoint of the two lines
      return scale, center_y  # return both
    except (AttributeError, IndexError, TypeError, ValueError):  # any error reading the model...
      return 0.0, 0.0  # ...no trust
