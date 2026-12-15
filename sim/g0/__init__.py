"""G0 go/no-go simulator (README section 9, WP0.3): world, episodes and configuration.

* :mod:`sim.g0.config`: grid cells, the prior error model (all est.), robustness variants,
  random streams and the pre-registration guard.
* :mod:`sim.g0.world`: look-alike ellipsoid fruit, the fixed camera G and ray-cast
  visibility.
* :mod:`sim.g0.episode`: per-episode robot errors, the G ledger, the wrist approach, W
  frames through the true chain, oracle detections and events.

On top of these: :mod:`sim.g0.baselines` (B3, B5, B5p), :mod:`sim.g0.scoring` (README
section 8 scoring), :mod:`sim.g0.variants` (variant plans, approach-angle and
handoff-distance bands), :mod:`sim.g0.report` (summaries, CSV/JSON, maps),
:mod:`sim.g0.decision` (README section 9 decision table) and :mod:`sim.g0.run` (the CLI
``python -m sim.g0.run``). The implementation choices README section 9 leaves open are
listed in ``sim/g0/SPEC.md``. Nothing here has been run on the realistic region R: the grid
is not pre-registered yet.

The names below are imported lazily (PEP 562), so ``python -m sim.g0.episode`` does not
import the module twice.
"""

from __future__ import annotations

import importlib
from typing import Any

_EXPORTS = {
    "sim.g0.config": (
        "BASE_GRID",
        "VARIANTS",
        "Cell",
        "DetectionConfig",
        "EpisodeConfig",
        "ErrorConfig",
        "PreregistrationError",
        "SimConfig",
        "Variant",
        "WorldConfig",
        "check_prereg",
        "chunk_seed",
    ),
    "sim.g0.episode": (
        "Approach",
        "ChainErrors",
        "Detections",
        "EpisodeBatch",
        "Events",
        "Frames",
        "Ledger",
        "generate_chunk",
        "generate_episodes",
    ),
    "sim.g0.world": ("Visibility", "World", "generate_worlds", "visibility"),
}
_WHERE = {name: mod for mod, names in _EXPORTS.items() for name in names}

__all__ = sorted(_WHERE)


def __getattr__(name: str) -> Any:
    mod = _WHERE.get(name)
    if mod is None:
        raise AttributeError(f"module 'sim.g0' has no attribute {name!r}")
    return getattr(importlib.import_module(mod), name)


def __dir__() -> list[str]:
    return sorted(set(globals()) | set(__all__))
