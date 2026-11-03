"""Explicit operator confirmation shared by motion entry points."""


def require_start_confirmation(prompt, declined_message):
    """Accept only OK, ignoring letter case and surrounding whitespace."""
    if input(prompt).strip().casefold() != 'ok':
        raise RuntimeError(declined_message)
