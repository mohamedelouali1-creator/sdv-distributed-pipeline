import builtins


_enabled = False


def enable(enabled):
    global _enabled
    _enabled = bool(enabled)


def print(*args, **kwargs):
    if _enabled:
        builtins.print(*args, **kwargs)
