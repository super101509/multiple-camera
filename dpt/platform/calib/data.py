"""Observation containers for the joint hand-eye / robot-world calibration (README section 5).

One calibration session is a list of robot poses ``q`` (recorded joint angles, URDF rad,
README section 4) and a list of board views. Three kinds of view enter the BA (README section
5, "Joint BA objective"):

* ``("W", "anchor")``: the wrist camera sees the anchor board at pose ``i``;
* ``("G", "flag")``: the global camera sees the flag board on the gripper at pose ``j``;
* ``("G", "anchor")``: the global camera sees the static anchor board (no pose, ``pose = -1``).

A W view and a G view taken at the same pose share that pose's joint (FK) error, so the
bootstrap and the 60 / 40 training / held-out split work on poses, not on single images
(README section 9, days 5-7: "fit on 60 % of poses, residuals on 40 %").
"""

from __future__ import annotations

from dataclasses import dataclass, field, replace

import numpy as np
from numpy.typing import ArrayLike, NDArray

from dpt.core.camera import PinholeCamera
from dpt.platform.calib.boards import ANCHOR_BOARD, FLAG_BOARD, BoardSpec

F64 = NDArray[np.float64]
I64 = NDArray[np.int64]
BoolArray = NDArray[np.bool_]

WA = ("W", "anchor")
GF = ("G", "flag")
GA = ("G", "anchor")
KINDS = (WA, GF, GA)
KIND_NAMES = {WA: "W_anchor", GF: "G_flag", GA: "G_anchor"}


@dataclass(frozen=True)
class BoardView:
    """Undistorted ChArUco corners of one board in one image.

    ``pose`` indexes :attr:`CalibData.q` (``-1`` for the static G view of the anchor),
    ``ids`` are ChArUco corner ids and ``uv`` the matching pixels ``(K, 2)``.
    """

    camera: str
    board: str
    pose: int
    ids: I64
    uv: F64

    def __post_init__(self) -> None:
        if (self.camera, self.board) not in KINDS:
            raise ValueError(f"unsupported view kind {(self.camera, self.board)}")
        if self.uv.shape != (len(self.ids), 2):
            raise ValueError(f"uv must be ({len(self.ids)}, 2), got {self.uv.shape}")
        if (self.camera, self.board) == GA and self.pose != -1:
            raise ValueError("a static G view of the anchor has pose -1")
        if (self.camera, self.board) != GA and self.pose < 0:
            raise ValueError("W views and G flag views need a pose index")

    @property
    def kind(self) -> tuple[str, str]:
        return self.camera, self.board

    @staticmethod
    def make(camera: str, board: str, pose: int, ids: ArrayLike, uv: ArrayLike) -> BoardView:
        """Build a view from array-likes (ids sorted, dtypes fixed)."""
        ids = np.asarray(ids, dtype=np.int64).reshape(-1)
        uv = np.asarray(uv, dtype=np.float64).reshape(-1, 2)
        order = np.argsort(ids, kind="stable")
        return BoardView(camera, board, int(pose), ids[order], uv[order])


@dataclass(frozen=True)
class CalibData:
    """One calibration session: poses, views, fixed intrinsics and pixel noise.

    Intrinsics are fixed in the BA (README section 5). ``sigma_W_px`` and ``sigma_G_px`` are
    the isotropic corner-noise standard deviations that whiten the residuals (``R_W``,
    ``R_G`` in the README objective); they are estimates until M0.2 measures them.
    """

    q: F64
    views: tuple[BoardView, ...]
    camera_W: PinholeCamera
    camera_G: PinholeCamera
    anchor: BoardSpec = ANCHOR_BOARD
    flag: BoardSpec = FLAG_BOARD
    sigma_W_px: float = 0.3
    sigma_G_px: float = 0.3
    meta: dict[str, object] = field(default_factory=dict, compare=False)

    def __post_init__(self) -> None:
        q = np.asarray(self.q, dtype=np.float64)
        if q.ndim != 2 or q.shape[1] != 5:
            raise ValueError(f"q must be (N, 5), got {q.shape}")
        object.__setattr__(self, "q", q)
        object.__setattr__(self, "views", tuple(self.views))
        n = len(q)
        for v in self.views:
            if v.pose >= n:
                raise ValueError(f"view pose {v.pose} out of range for {n} poses")
            spec = self.board_spec(v.board)
            if len(v.ids) and (v.ids.min() < 0 or v.ids.max() >= spec.n_corners):
                raise ValueError(f"corner ids out of range for board {spec.name}")

    @property
    def n_poses(self) -> int:
        return len(self.q)

    def board_spec(self, board: str) -> BoardSpec:
        if board == "anchor":
            return self.anchor
        if board == "flag":
            return self.flag
        raise ValueError(f"unknown board {board!r}")

    def camera(self, name: str) -> PinholeCamera:
        if name == "W":
            return self.camera_W
        if name == "G":
            return self.camera_G
        raise ValueError(f"unknown camera {name!r}")

    def sigma_px(self, name: str) -> float:
        return self.sigma_W_px if name == "W" else self.sigma_G_px

    def view_indices(self, kind: tuple[str, str]) -> I64:
        """Indices of the views of one kind."""
        return np.array([i for i, v in enumerate(self.views) if v.kind == kind], dtype=np.int64)

    def counts(self) -> dict[str, int]:
        """Number of views per kind."""
        return {KIND_NAMES[k]: int(len(self.view_indices(k))) for k in KINDS}

    def pose_kinds(self) -> list[frozenset[tuple[str, str]]]:
        """For every pose, the set of view kinds taken at it."""
        out: list[set[tuple[str, str]]] = [set() for _ in range(self.n_poses)]
        for v in self.views:
            if v.pose >= 0:
                out[v.pose].add(v.kind)
        return [frozenset(s) for s in out]

    def select_poses(self, pose_mask: ArrayLike, *, keep_static: bool = True) -> CalibData:
        """Views at the poses where ``pose_mask`` is true (pose indices are unchanged), plus
        the static G anchor views if ``keep_static``."""
        mask = np.asarray(pose_mask, dtype=bool)
        if mask.shape != (self.n_poses,):
            raise ValueError("pose_mask must have one entry per pose")
        views = tuple(
            v for v in self.views if (v.pose >= 0 and mask[v.pose]) or (v.pose < 0 and keep_static)
        )
        return replace(self, views=views)

    def select_views(self, view_mask: ArrayLike) -> CalibData:
        """A copy with only the views where ``view_mask`` is true."""
        mask = np.asarray(view_mask, dtype=bool)
        return replace(self, views=tuple(v for v, m in zip(self.views, mask, strict=True) if m))


def split_poses(
    data: CalibData, train_fraction: float = 0.6, seed: int = 0
) -> tuple[BoolArray, BoolArray]:
    """Random training / held-out split of the poses, stratified by the view kinds at a pose.

    README section 9 (days 5-7): "fit on 60 % of poses, residuals on 40 %". Within every
    stratum (poses with a W view only, a G flag view only, or both) ``round(f * n)`` poses
    go to training, at least one when the stratum is not empty. Poses without views are in
    neither set. Static G anchor views have no pose and always belong to training.
    """
    if not 0.0 < train_fraction <= 1.0:
        raise ValueError("train_fraction must be in (0, 1]")
    rng = np.random.default_rng(seed)
    kinds = data.pose_kinds()
    train = np.zeros(data.n_poses, dtype=bool)
    held = np.zeros(data.n_poses, dtype=bool)
    for stratum in sorted({k for k in kinds if k}, key=lambda s: sorted(s)):
        idx = np.array([i for i, k in enumerate(kinds) if k == stratum], dtype=np.int64)
        idx = idx[rng.permutation(len(idx))]
        n_tr = max(1, int(round(train_fraction * len(idx))))
        train[idx[:n_tr]] = True
        held[idx[n_tr:]] = True
    return train, held
