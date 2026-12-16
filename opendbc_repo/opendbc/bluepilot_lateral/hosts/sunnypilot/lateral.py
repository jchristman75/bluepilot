"""
BluePilot: the sunnypilot host adapter for the lateral (HOSTS.md). The Ford CarController builds this
with sunnypilot's types; it hands the core the library's types and nothing sunnypilot-specific.
"""
from ...layer import lateral  # the BluePilot lateral layer
from ...params.param_store import ParamStore  # the settings container


# turn sunnypilot's per-frame settings list into a lookup
def params_from_cc_sp(CC_SP) -> ParamStore:
  """The settings sunnypilot published this frame (CarControlSP.params entries) as (key, value) pairs."""
  return ParamStore((p.key, p.value) for p in CC_SP.params)


# the version of BluePilotLateral the sunnypilot Ford car controller builds
class BluePilotLateral(lateral.BluePilotLateral):
  def __init__(self, CP, CP_SP, packer, CAN):
    super().__init__(CP, CP_SP.safetyParam, packer, CAN)  # hand the generic layer the startup safety bits from CarParamsSP

  # every frame: pass sunnypilot's lateral inputs and settings to the layer
  def update(self, CC_SP):  # ty: ignore[incompatible-method-override]
    """Every frame: the inputs and settings sunnypilot's controlsd put in CarControlSP. Returns whether BluePilot
    lateral is active."""
    return super().update(CC_SP.lateralInputs, params_from_cc_sp(CC_SP))
