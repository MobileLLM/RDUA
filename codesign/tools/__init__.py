"""Codesign tools, loaded lazily so agent schemas do not require a simulator."""

__all__ = ["DesignTools"]


def __getattr__(name):
    if name == "DesignTools":
        from .registry import DesignTools
        return DesignTools
    raise AttributeError(name)
