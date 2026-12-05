"""Scalar helpers bit-identical to their numpy counterparts on float64 inputs, without numpy call overhead."""
from __future__ import annotations

import math


def norm2(v) -> float:
    """``np.linalg.norm`` of a float64 2-vector."""
    x = float(v[0])
    y = float(v[1])
    return math.sqrt(x * x + y * y)


def clip(x, lo, hi):
    """``np.clip`` for a scalar."""
    if x < lo:
        return lo
    if x > hi:
        return hi
    return x
