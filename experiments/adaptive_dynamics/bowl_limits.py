"""Shared project configuration for firmware, host monitor and simulator."""

from pathlib import Path
import re

_header = Path(__file__).with_name("src").joinpath("bowl_limits.h").read_text()


def _value(name):
    (value,) = re.findall(rf"^#define {name} ([0-9]+)$", _header, re.M)
    return int(value)


TILT_DEG = _value("BOWL_TILT_DEG")
RADIUS_M = _value("BOWL_RADIUS_CM") / 100.0
