"""Repository-wide pytest configuration: the ``slow`` marker (README section 12, "Tests", "CI").

Tests marked ``slow`` take minutes (for example the NEES study over independent synthetic
re-calibrations in ``tests/platform/calib/test_bootstrap.py``) and run only when the ``-m``
expression names the marker: ``pytest -m slow`` runs only them, ``pytest -m "slow or not
slow"`` runs everything, and ``pytest`` or ``pytest -m "not network"`` skips them. pytest's own
``-m`` filter still decides which tests are selected; this hook only adds the skip. Tests
marked ``hardware`` are not handled here: they skip themselves when no device is connected.
"""

from __future__ import annotations

import re

import pytest

#: One identifier of a ``-m`` expression (the character set of pytest's expression scanner).
_IDENT = re.compile(r"(?:\w|:|\+|-|\.|\[|\]|\\|/)+")
#: Quoted keyword-argument values, as in ``-m "device(serial='123')"``; not identifiers.
_QUOTED = re.compile(r"'[^']*'|\"[^\"]*\"")

SLOW_REASON = "slow test: run with -m slow"


def names_marker(markexpr: str | None, marker: str = "slow") -> bool:
    """True if the ``-m`` expression ``markexpr`` contains ``marker`` as a whole identifier.

    ``slow`` counts in ``slow``, ``"slow and not network"`` or ``"not slow"`` (the last selects
    no slow test anyway) but not in ``"slowish"`` or ``"not network"``.
    """
    return marker in _IDENT.findall(_QUOTED.sub(" ", markexpr or ""))


@pytest.hookimpl(trylast=True)
def pytest_collection_modifyitems(config: pytest.Config, items: list[pytest.Item]) -> None:
    """Skip the selected ``slow`` tests unless the ``-m`` expression names the marker.

    ``trylast``: runs after pytest's own ``-m`` deselection, so the added ``skip`` marker
    never takes part in matching the expression.
    """
    if names_marker(config.getoption("markexpr")):
        return
    skip = pytest.mark.skip(reason=SLOW_REASON)
    for item in items:
        if item.get_closest_marker("slow") is not None:
            item.add_marker(skip)
