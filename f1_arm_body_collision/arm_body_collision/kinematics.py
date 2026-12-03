"""刚体组的正运动学（纯 numpy）。组的定义见 urdf_model.build_groups；组 0 是根（base_link），位姿恒为单位阵。"""

from __future__ import annotations

import numpy as np


class GroupKinematics:
    def __init__(self, parent: np.ndarray, X_parent: np.ndarray, axis: np.ndarray) -> None:
        """parent: (G,) 父组下标（根为 -1，父组在前）；X_parent: (G,4,4) 关节系→父组根系；axis: (G,3) 关节轴。"""
        self.parent = np.asarray(parent, dtype=np.int64)
        self.n = len(self.parent)
        X = np.asarray(X_parent, dtype=np.float64)
        self._XR, self._Xt = X[:, :3, :3].copy(), X[:, :3, 3].copy()
        a = np.asarray(axis, dtype=np.float64)
        K = np.zeros((self.n, 3, 3))
        K[:, 0, 1], K[:, 0, 2] = -a[:, 2], a[:, 1]
        K[:, 1, 0], K[:, 1, 2] = a[:, 2], -a[:, 0]
        K[:, 2, 0], K[:, 2, 1] = -a[:, 1], a[:, 0]
        self._K, self._K2 = K, K @ K
        self._eye = np.eye(3)

    def fk(self, q: np.ndarray):
        """q: (G,) 各组关节角（弧度，q[0] 不用）。返回 R (G,3,3)、t (G,3)：组根系 → 基座系。"""
        s, c = np.sin(q)[:, None, None], (1.0 - np.cos(q))[:, None, None]
        local = self._XR @ (self._eye + s * self._K + c * self._K2)      # 罗德里格斯公式，逐组
        R = np.empty((self.n, 3, 3))
        t = np.empty((self.n, 3))
        R[0], t[0] = self._eye, 0.0
        for g in range(1, self.n):
            p = self.parent[g]
            R[g] = R[p] @ local[g]
            t[g] = R[p] @ self._Xt[g] + t[p]
        return R, t

    def path_joints(self, a: int, b: int) -> list:
        """组 a 与组 b 之间（经最近公共祖先）的关节所属的组下标。"""
        def ancestors(g):
            out = []
            while g > 0:
                out.append(g)
                g = int(self.parent[g])
            return out
        pa, pb = ancestors(a), ancestors(b)
        common = set(pa) & set(pb)
        return [g for g in pa if g not in common] + [g for g in pb if g not in common]
