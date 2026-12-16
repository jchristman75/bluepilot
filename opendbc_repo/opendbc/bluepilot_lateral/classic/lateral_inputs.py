"""
BluePilot: views over the host's LateralInputs (host_types.py) in the modelV2 / vehicleParameters shape
the lateral code reads, and the check that a frame is complete. The host fills LateralInputs once per frame.
"""
import math  # isfinite
from itertools import chain  # chain several lists together
from types import SimpleNamespace  # simple attribute bag

from ..host_types import MODEL_PATH_POINTS  # 33 path points


# check this frame's inputs are complete and all real numbers
def lateral_inputs_complete(li) -> bool:
  """True when every array the lateral indexes into has the shape modelV2 always provides, and
  every value is finite. A NaN from the model doesn't raise in the lateral math; it reaches the
  CAN encoders, which do, so the whole frame is dropped here and the previous inputs are kept."""
  # path and lane lines must each have 33 points...
  return (len(li.pathYawRate) == MODEL_PATH_POINTS and len(li.pathX) == MODEL_PATH_POINTS and len(li.pathY) == MODEL_PATH_POINTS
          and len(li.laneLineLeftX) == MODEL_PATH_POINTS and len(li.laneLineLeftY) == MODEL_PATH_POINTS
          and len(li.laneLineRightX) == MODEL_PATH_POINTS and len(li.laneLineRightY) == MODEL_PATH_POINTS
          and len(li.laneLineProbs) >= 3 and len(li.laneLineStds) >= 3  # ...at least 3 lane-line probabilities and uncertainties...
          # ...and every number must be finite (no NaN / infinity)
          and all(map(math.isfinite, chain(li.pathYawRate, li.pathX, li.pathY, li.laneLineLeftX, li.laneLineLeftY,
                                           li.laneLineRightX, li.laneLineRightY, li.laneLineProbs, li.laneLineStds,
                                           (li.steerRatio, li.stiffnessFactor, li.roll, li.angleOffsetDeg, li.lateralDelay)))))


# a lane line: distances ahead (x) and sideways positions (y)
class _LaneLine:
  def __init__(self, x, y):
    self.x = x
    self.y = y


# makes the host's inputs look like openpilot's modelV2 message
class ModelView:
  """The subset of modelV2 the lateral code uses, with the same attribute paths."""

  def __init__(self, li):
    self.orientationRate = SimpleNamespace(z=li.pathYawRate)  # predicted yaw rate along the path
    self.position = SimpleNamespace(x=li.pathX, y=li.pathY)  # predicted path (ahead, sideways)
    # indices match modelV2.laneLines: 1 = left, 2 = right; 0 and 3 are not used
    self.laneLines = [_LaneLine([], []),  # lane lines, in modelV2's order
                      _LaneLine(li.laneLineLeftX, li.laneLineLeftY),
                      _LaneLine(li.laneLineRightX, li.laneLineRightY),
                      _LaneLine([], [])]
    self.laneLineProbs = li.laneLineProbs  # how likely each lane line exists
    self.laneLineStds = li.laneLineStds  # how uncertain each lane line's position is
    self.meta = SimpleNamespace(laneChangeState=li.laneChangeState, laneChangeDirection=li.laneChangeDirection)  # lane change state and direction


# makes the host's inputs look like openpilot's liveParameters message
class VehicleParamsView:
  """The subset of vehicleParameters the lateral code uses."""

  def __init__(self, li):
    self.steerRatio = li.steerRatio  # learned steer ratio
    self.stiffnessFactor = li.stiffnessFactor  # learned tire stiffness factor
    self.roll = li.roll  # road roll
    self.angleOffsetDeg = li.angleOffsetDeg  # learned steering angle offset
