"""手臂-躯干碰撞检测运行时（只依赖 numpy）。

模型文件由 scripts/build_model.py 离线生成，内含：
  * 刚体组的运动学参数（22 个受控关节 + 基座）；
  * 躯干侧各刚体组的带符号距离场（SDF 体素网格，在该组自身坐标系下）；
  * 手臂侧各 link 的外表面采样点、按空间小块聚成的簇、整 link 的包围球；
  * 每个（手臂点, 躯干组）是否参与检测（结构上碰不到的点已在建模时剔除）。

一次检测：正运动学 → 对每个躯干组，把手臂点变换到该组坐标系查 SDF，得到该点到躯干表面的净距。
为了快，分三层筛选：link 包围球到该组包围盒的距离 → 簇心 SDF ± 簇半径（上下界）→ 只展开可能含最小值的簇里的点。
净距只在 cap 以内有意义，更远一律报 cap。
"""

from __future__ import annotations

import json
from dataclasses import dataclass
from typing import Dict, List, Optional, Sequence

import numpy as np

from .kinematics import GroupKinematics
from .sdf import SdfGrid

_ARRAYS = ("parent", "X_parent", "axis", "lower", "upper", "arm_groups", "body_groups",
           "pts", "pt_arm", "pt_active", "c_rep", "c_radius", "c_arm", "c_start", "c_count",
           "gs_center", "gs_radius")


class CollisionModel:
    def __init__(self, meta: dict, group_names: List[str], joint_names: List[str], grids: List[SdfGrid], **arrays) -> None:
        self.meta = meta
        self.group_names = list(group_names)
        self.joint_names = list(joint_names)        # 与组一一对应，根组为 ""
        self.grids = grids
        for key in _ARRAYS:
            setattr(self, key, arrays[key])
        self.cap = float(meta["report_cap_m"])

    def save(self, path: str) -> None:
        out = {key: getattr(self, key) for key in _ARRAYS}
        out["meta"] = np.array(json.dumps(self.meta, ensure_ascii=False))
        out["group_names"] = np.array(self.group_names)
        out["joint_names"] = np.array(self.joint_names)
        for b, grid in enumerate(self.grids):
            for k, v in grid.pack().items():
                out[f"grid{b}_{k}"] = v
        np.savez_compressed(path, **out)

    @classmethod
    def load(cls, path: str) -> "CollisionModel":
        with np.load(path, allow_pickle=False) as z:
            arrays = {key: z[key] for key in _ARRAYS}
            n_body = len(arrays["body_groups"])
            grids = [SdfGrid.unpack({k: z[f"grid{b}_{k}"] for k in ("origin", "h", "pad", "data")}) for b in range(n_body)]
            return cls(json.loads(str(z["meta"])), [str(s) for s in z["group_names"]], [str(s) for s in z["joint_names"]],
                       grids, **arrays)


@dataclass
class CheckResult:
    clearance: float                      # 所有参与检测的（手臂 link, 躯干组）中的最小净距（米），上限 cap
    arm: str                              # 最近的一对：手臂 link 名、躯干组名；cap 以内没有任何一对时为 ""
    body: str
    matrix: Optional[np.ndarray]          # (手臂 link 数, 躯干组数) 每对的净距，上限 cap；只在 full=True 时给出
    arm_point: Optional[np.ndarray]       # 最近点对在基座系下的坐标
    body_point: Optional[np.ndarray]


class ArmBodyChecker:
    def __init__(self, model) -> None:
        self.model = m = model if isinstance(model, CollisionModel) else CollisionModel.load(model)
        self.kin = GroupKinematics(m.parent, m.X_parent, m.axis)
        self.joint_names: List[str] = m.joint_names[1:]
        self.arm_names = [m.group_names[g] for g in m.arm_groups]
        self.body_names = [m.group_names[g] for g in m.body_groups]
        self.cap = m.cap
        self._slack = float(m.meta["sdf_voxel_m"])       # 簇上下界的余量：吸收体素插值误差
        self._pt_group = m.arm_groups[m.pt_arm]
        self._c_group = m.arm_groups[m.c_arm]
        self._pts = m.pts.astype(np.float64)
        self._c_point = self._pts[m.c_rep]               # 簇代表点（簇内的一个真实点）
        self._c_active = m.pt_active[m.c_rep]            # 同一簇的点参与检测的躯干组相同
        self._gs_center = m.gs_center.astype(np.float64)
        self._pair_active = np.zeros((len(m.arm_groups), len(m.body_groups)), dtype=bool)
        for b in range(len(m.body_groups)):
            self._pair_active[:, b] = np.bincount(m.c_arm[self._c_active[:, b]], minlength=len(m.arm_groups)) > 0
        # 各躯干组 mesh 的包围盒（= 网格范围内缩 pad），用于第一层筛选
        self._box_lo = np.array([g.lower + g.pad for g in m.grids])
        self._box_hi = np.array([g.upper - g.pad for g in m.grids])

    # ------------------------------------------------------------------ #
    def make_q(self, joints: Dict[str, float], base: Optional[np.ndarray] = None) -> np.ndarray:
        """{关节名: 弧度} → 关节向量（顺序同 joint_names）；未给出的关节取 base（默认 0）。"""
        q = np.zeros(len(self.joint_names)) if base is None else np.array(base, dtype=np.float64)
        for i, name in enumerate(self.joint_names):
            if name in joints:
                q[i] = joints[name]
        return q

    def index_map(self, names: Sequence[str]) -> np.ndarray:
        """names 中每个关节在 joint_names 里的下标（不认识的为 -1），供话题回调按名字填 q。"""
        lookup = {n: i for i, n in enumerate(self.joint_names)}
        return np.array([lookup.get(n, -1) for n in names], dtype=np.int64)

    # ------------------------------------------------------------------ #
    def check(self, q: np.ndarray, full: bool = False) -> CheckResult:
        """q: (受控关节数,) 弧度，顺序同 joint_names。不做关节限位钳位：给什么角度就按什么角度算。

        默认只求全局最小净距和对应的一对（实时用，快）；full=True 时把每一对（手臂 link, 躯干组）的净距
        都算准并放进 matrix（诊断用，慢几倍）。
        """
        m, cap = self.model, self.cap
        R, t = self.kin.fk(np.concatenate(([0.0], np.asarray(q, dtype=np.float64))))
        n_arm, n_body = self._pair_active.shape

        cw = np.einsum("kij,kj->ki", R[self._c_group], self._c_point) + t[self._c_group]
        gw = np.einsum("aij,aj->ai", R[m.arm_groups], self._gs_center) + t[m.arm_groups]

        # 第一遍（簇）：代表点的净距 s 是该对（link, 躯干组）最小净距的上界，s − 簇半径 是簇内各点净距的下界
        pair_upper = np.full((n_arm, n_body), cap)
        candidates = []
        for b, gb in enumerate(m.body_groups):
            Rb, tb = R[gb], t[gb]
            g_local = (gw - tb) @ Rb
            excess = np.maximum(np.maximum(self._box_lo[b] - g_local, g_local - self._box_hi[b]), 0.0)
            near = (np.sqrt(np.einsum("ij,ij->i", excess, excess)) - m.gs_radius < cap) & self._pair_active[:, b]
            if not near.any():
                continue
            ksel = np.flatnonzero(near[m.c_arm] & self._c_active[:, b])
            s = m.grids[b].query((cw[ksel] - tb) @ Rb)
            np.minimum.at(pair_upper[:, b], m.c_arm[ksel], s)
            candidates.append((b, ksel, s - m.c_radius[ksel] - self._slack))
        global_upper = pair_upper.min()

        # 第二遍（点）：只展开下界不高于上界的簇
        matrix = np.full((n_arm, n_body), cap)
        best = (cap, -1, -1, None)                     # (净距, 点下标, 躯干组序号, 点在基座系的坐标)
        for b, ksel, lower in candidates:
            ksel = ksel[lower <= (pair_upper[m.c_arm[ksel], b] if full else global_upper)]
            if ksel.size == 0:
                continue
            gb = m.body_groups[b]
            counts = m.c_count[ksel]
            idx = np.arange(int(counts.sum())) + np.repeat(m.c_start[ksel] - (np.cumsum(counts) - counts), counts)
            pg = self._pt_group[idx]
            pw = np.einsum("nij,nj->ni", R[pg], self._pts[idx]) + t[pg]
            d = m.grids[b].query((pw - t[gb]) @ R[gb])
            np.minimum.at(matrix[:, b], m.pt_arm[idx], d)
            j = int(np.argmin(d))
            if d[j] < best[0]:
                best = (float(d[j]), int(idx[j]), b, pw[j])

        if best[1] < 0:
            return CheckResult(cap, "", "", matrix if full else None, None, None)
        d, k, b, p = best
        gb = m.body_groups[b]
        normal = R[gb] @ m.grids[b].gradient((p - t[gb]) @ R[gb])          # 躯干表面 → 手臂点 的方向
        return CheckResult(d, self.arm_names[int(m.pt_arm[k])], self.body_names[b], matrix if full else None,
                           p, p - d * normal)

    def check_bruteforce(self, q: np.ndarray) -> np.ndarray:
        """不做任何筛选、逐点计算的净距矩阵（上限 cap）；只用于测试与校核分层筛选。"""
        m = self.model
        R, t = self.kin.fk(np.concatenate(([0.0], np.asarray(q, dtype=np.float64))))
        pw = np.einsum("nij,nj->ni", R[self._pt_group], self._pts) + t[self._pt_group]
        matrix = np.full(self._pair_active.shape, np.inf)
        for b, gb in enumerate(m.body_groups):
            d = m.grids[b].query((pw - t[gb]) @ R[gb])
            d[~m.pt_active[:, b]] = np.inf
            np.minimum.at(matrix[:, b], m.pt_arm, d)
        return np.minimum(matrix, self.cap)
