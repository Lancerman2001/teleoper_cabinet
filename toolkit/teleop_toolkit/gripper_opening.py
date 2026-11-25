"""Interpret RealMan jaw feedback while preserving the device's raw actpos."""

import math


CLOSED_OPENING = 1
MAX_OPENING = 1000


def is_fully_closed(state):
    return state.get("mode") == 2


def opening_from_feedback(state):
    if is_fully_closed(state):
        return CLOSED_OPENING
    raw = state.get("actpos")
    if type(raw) in (int, float) and math.isfinite(raw):
        return raw
    return None


def closed_zero_offset(state):
    raw = state.get("actpos")
    if is_fully_closed(state) and type(raw) in (int, float) and math.isfinite(raw):
        return raw - CLOSED_OPENING
    return None


def opening_percent(opening):
    if opening is not None and CLOSED_OPENING <= opening <= MAX_OPENING:
        return 100 * (opening - CLOSED_OPENING) / (MAX_OPENING - CLOSED_OPENING)
    return None
