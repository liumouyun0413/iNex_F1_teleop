"""带符号距离场（SDF）体素网格：离线从三角网格构建，运行时三线性插值查询。

约定
----
* 网格在 mesh 包围盒外各留 pad 米；场值截断到 [-neg_cap, pad]。
* 网格外的查询点返回 pad + 到网格包围盒的距离（真实距离的下界，只用于“离得远”的判断）。
* 符号用“外部连通域灌水”确定：离表面不到约 0.7 个体素的节点当作壁，从网格边界出发 6 邻域连通的
  非壁节点是外部，其余都算实体内部（中空壳体的内腔、内部零件一并算实体）。
  这样不依赖 mesh 是否水密、法向是否一致。壁上的节点保留无符号距离，所以紧贴表面一个体素以内的
  数值不准（可能把 -3 mm 报成 +3 mm）；报警阈值在厘米级，这个区域的精度不影响判定。
* 封口（close_radius）：壳体上的开孔、敞口的底面会让“灌水”漏进内腔，整个壳体变成一层薄皮，手臂伸进
  壳体内部反而报“有间隙”。所以只把半径 close_radius 的球能到达的空间算外部，球进不去的都算实体。
"""

from __future__ import annotations

import numpy as np

from .mesh_io import sample_surface, voxel_downsample

_QUANT = 5e-5      # 存盘量化步长（米）


class SdfGrid:
    def __init__(self, origin, h: float, data: np.ndarray, pad: float) -> None:
        self.origin = np.asarray(origin, dtype=np.float64)
        self.h = float(h)
        self.pad = float(pad)
        self.data = np.ascontiguousarray(data, dtype=np.float32)
        self._flat = self.data.reshape(-1)
        self._top = np.asarray(self.data.shape, dtype=np.float64) - 1.0
        nx, ny, nz = self.data.shape
        self._ny, self._nz = ny, nz
        self._corner = np.array([0, 1, nz, nz + 1, ny * nz, ny * nz + 1, ny * nz + nz, ny * nz + nz + 1])

    @property
    def lower(self) -> np.ndarray:
        return self.origin

    @property
    def upper(self) -> np.ndarray:
        return self.origin + self._top * self.h

    def query(self, p: np.ndarray) -> np.ndarray:
        """p: (N, 3)，网格所在刚体坐标系；返回 (N,) 带符号距离（米）。"""
        g = (p - self.origin) / self.h
        gc = np.minimum(np.maximum(g, 0.0), self._top)
        i0 = np.minimum(gc.astype(np.int64), (self._top - 1).astype(np.int64))
        f = gc - i0
        base = (i0[:, 0] * self._ny + i0[:, 1]) * self._nz + i0[:, 2]
        v = self._flat[base[:, None] + self._corner[None, :]]
        fx, fy, fz = f[:, 0], f[:, 1], f[:, 2]
        c00 = v[:, 0] + (v[:, 1] - v[:, 0]) * fz
        c01 = v[:, 2] + (v[:, 3] - v[:, 2]) * fz
        c10 = v[:, 4] + (v[:, 5] - v[:, 4]) * fz
        c11 = v[:, 6] + (v[:, 7] - v[:, 6]) * fz
        c0 = c00 + (c01 - c00) * fy
        c1 = c10 + (c11 - c10) * fy
        val = c0 + (c1 - c0) * fx
        out = g - gc
        d_out = np.sqrt(np.einsum("ij,ij->i", out, out)) * self.h
        return np.where(d_out > 0.0, self.pad + d_out, val)

    def gradient(self, p: np.ndarray) -> np.ndarray:
        """p: (3,)；中心差分的单位梯度方向（指向远离表面）。"""
        e = 0.5 * self.h
        probe = p[None, :] + e * np.vstack([np.eye(3), -np.eye(3)])
        v = self.query(probe)
        g = v[:3] - v[3:]
        n = np.linalg.norm(g)
        return g / n if n > 1e-12 else np.zeros(3)

    def pack(self) -> dict:
        return {"origin": self.origin, "h": np.float64(self.h), "pad": np.float64(self.pad),
                "data": np.round(self.data / _QUANT).astype(np.int16)}

    @classmethod
    def unpack(cls, d: dict) -> "SdfGrid":
        return cls(d["origin"], float(d["h"]), d["data"].astype(np.float32) * _QUANT, float(d["pad"]))


def build_sdf(tris: np.ndarray, h: float, pad: float, close_radius: float = 0.0, neg_cap: float = 0.05) -> SdfGrid:
    """tris: (T, 3, 3)，刚体坐标系下的三角形。需要 scipy（只在离线建模时用）。

    close_radius > 0 时，半径为它的球进不去的开口、缝隙和内腔一律算实体（壳体上的孔洞、敞开的底部等），
    外形上宽于 2×close_radius 的凹陷不受影响。须小于 pad。
    """
    from scipy import ndimage
    from scipy.spatial import cKDTree

    if close_radius >= pad:
        raise ValueError("close_radius 须小于 pad")
    spacing = h / 3.0
    surf = voxel_downsample(sample_surface(tris, spacing), 0.7 * spacing)
    lo = tris.reshape(-1, 3).min(axis=0) - pad
    hi = tris.reshape(-1, 3).max(axis=0) + pad
    shape = np.ceil((hi - lo) / h).astype(np.int64) + 1
    axes = [lo[k] + h * np.arange(shape[k]) for k in range(3)]
    nodes = np.stack(np.meshgrid(*axes, indexing="ij"), axis=-1).reshape(-1, 3)

    far = pad + 2.0 * h
    dist = cKDTree(surf).query(nodes, k=1, distance_upper_bound=far, workers=-1)[0]
    dist = np.minimum(dist, far).reshape(shape)

    wall_thr = 0.5 * h + 0.6 * spacing
    exterior = _connected_to_border(dist > wall_thr)
    sdf = dist.copy()
    capped = np.zeros(shape, dtype=bool)                 # 只因“封口”才算实体的节点
    if close_radius > 0.0:
        # 半径 close_radius 的球心能到的地方，再把球扫过的范围算作外部。
        # 扫掠半径多给一个体素：球心只能取在节点上，不加的话所有表面外都会多出一层体素厚的“实体”。
        reach = _connected_to_border(dist > wall_thr + close_radius)
        closed_exterior = exterior & (ndimage.distance_transform_edt(~reach) * h <= close_radius + h)
        capped = exterior & ~closed_exterior
        exterior = closed_exterior
        if capped.any():
            # 封口面不是真实 mesh 表面：外部节点到它的距离用体素距离（封口面取在两节点正中）
            to_cap = ndimage.distance_transform_edt(~capped) * h - 0.5 * h
            sdf[exterior] = np.minimum(dist, to_cap)[exterior]
    solid = ~exterior
    deep = solid & ~ndimage.binary_dilation(exterior, structure=np.ones((3, 3, 3), dtype=bool))
    depth = ndimage.distance_transform_edt(solid) * h

    sdf[capped & ~deep] = -0.5 * h
    # depth 量到的是最近的外部节点，它离真实表面还有 wall_thr ~ wall_thr + h，取中值扣掉
    sdf[deep] = -(depth[deep] - wall_thr - 0.5 * h)
    return SdfGrid(lo, h, np.clip(sdf, -neg_cap, pad), pad)


def _connected_to_border(free: np.ndarray) -> np.ndarray:
    from scipy import ndimage

    labels, _ = ndimage.label(free)
    border = np.unique(np.concatenate([labels[0].ravel(), labels[-1].ravel(), labels[:, 0].ravel(),
                                       labels[:, -1].ravel(), labels[:, :, 0].ravel(), labels[:, :, -1].ravel()]))
    return np.isin(labels, border[border > 0])
