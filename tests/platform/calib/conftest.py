"""Shared fixtures of the M0.3 calibration tests (synthetic sessions only, README section 9).

Tests marked ``slow`` run only when the ``-m`` expression names them (for example
``pytest -m slow tests/platform/calib``), as the ``slow`` marker in pyproject.toml describes.
"""

from __future__ import annotations

import pytest

from dpt.platform.calib import (
    BootstrapOptions,
    CalibData,
    CalibrationOptions,
    CalibrationResult,
    SyntheticTruth,
    calibrate,
    generate_synthetic,
)
from dpt.platform.so101 import SO101, default_so101


@pytest.fixture(autouse=True)
def _skip_slow_unless_selected(request: pytest.FixtureRequest) -> None:
    if request.node.get_closest_marker("slow") and "slow" not in (
        request.config.getoption("-m") or ""
    ):
        pytest.skip("slow test: run with -m slow")


@pytest.fixture(scope="session")
def robot() -> SO101:
    return default_so101()


@pytest.fixture(scope="session")
def session() -> tuple[CalibData, SyntheticTruth]:
    """The default synthetic session (60 poses, 0.3 px corner noise, no FK error; est.)."""
    return generate_synthetic(rng=0)


@pytest.fixture(scope="session")
def calibrated(session: tuple[CalibData, SyntheticTruth], robot: SO101) -> CalibrationResult:
    """The full pipeline on the default session with a short bootstrap (n_boot = 60)."""
    data, _ = session
    return calibrate(data, robot, CalibrationOptions(bootstrap=BootstrapOptions(60, seed=0)))
