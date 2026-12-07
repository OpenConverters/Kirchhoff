"""PyKirchhoff: the Kirchhoff converter engine for Python, and this environment's ONLY libngspice.

The wheel ships, in this one directory (all RUNPATH $ORIGIN):
  PyKirchhoff.<abi>.so   the pybind11 extension (re-exported here)
  libKirchhoffApi.so     Kirchhoff's string/JSON facade; other wheels (PyOpenMagnetics) link THIS copy
  libngspice.so.0        the bundled ngspice 47 (+ Kirchhoff's patches), the only one in the environment
  include/               KirchhoffApi.hpp and ngspice/sharedspice.h, for building against the two libraries

Nothing here falls back to a system libngspice: the extension and libKirchhoffApi find libngspice.so.0 through
their own RUNPATH. ABT #3015.
"""
from pathlib import Path as _Path

from .PyKirchhoff import *  # noqa: F401,F403
from . import PyKirchhoff as _ext  # noqa: F401

__all__ = [name for name in dir(_ext) if not name.startswith("_")]

_RUNTIME_DIR = _Path(__file__).resolve().parent


def _existing(path):
    if not path.is_file():
        raise FileNotFoundError(f"PyKirchhoff runtime file missing from the installed package: {path}")
    return path


def runtime_dir():
    """Directory holding the extension, libKirchhoffApi.so and libngspice.so.0."""
    return _RUNTIME_DIR


def libngspice_path():
    """The environment's only libngspice (raises FileNotFoundError if the install is broken)."""
    return _existing(_RUNTIME_DIR / "libngspice.so.0")


def kirchhoff_api_path():
    """libKirchhoffApi.so, which PyOpenMagnetics links (raises FileNotFoundError if the install is broken)."""
    return _existing(_RUNTIME_DIR / "libKirchhoffApi.so")


def include_dir():
    """Headers for building against the two libraries: KirchhoffApi.hpp, ngspice/sharedspice.h."""
    d = _RUNTIME_DIR / "include"
    _existing(d / "KirchhoffApi.hpp")
    return d
