"""BluePilot (bp-full): settings the host publishes in CarControlSP.params."""
from collections.abc import Mapping


def _published(CC_SP, key: str) -> str | None:
  for p in CC_SP.params:
    if p.key == key:
      return (p.value.decode() if isinstance(p.value, (bytes, bytearray)) else str(p.value)).strip()
  return None


def published_bool(CC_SP, key: str, defaults: Mapping[str, bool | int]) -> bool:
  """The published value of a bool setting, or its default (BP7's) from defaults when the host doesn't publish it."""
  v = _published(CC_SP, key)
  return bool(defaults[key]) if v is None else v.lower() in ("1", "true")


def published_int(CC_SP, key: str, defaults: Mapping[str, bool | int]) -> int:
  """The published value of a whole-number setting, or its default when the host doesn't publish it or it isn't one."""
  v = _published(CC_SP, key)
  try:
    return int(defaults[key]) if v is None else int(v)
  except ValueError:
    return int(defaults[key])
