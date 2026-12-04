"""BluePilot: sunnypilot's name in user-visible text becomes BluePilot, applied where text is translated (multilang.tr).

One runtime swap instead of editing two dozen upstream UI files and every .po file, so a sunnypilot sync adds no
conflicts. URLs and paths (sunnypilot.ai, github.com/sunnypilot/...) are left alone, and the alpha longitudinal
feature keeps the upstream name it has: openpilot Longitudinal Control."""
import re
from functools import cache

from openpilot.common.bluepilot import NAME

_NAME = re.compile(r"(?<![/\w.-])sunnypilot(?![\w/-]|\.\w)")
_ALPHA_LONG = "sunnypilot Longitudinal Control"


@cache
def brand(text: str) -> str:
  return _NAME.sub(NAME, text.replace(_ALPHA_LONG, "openpilot Longitudinal Control"))
