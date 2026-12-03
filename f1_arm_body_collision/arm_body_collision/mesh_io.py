"""STL 读取与三角网格表面均匀采样（纯 numpy）。"""

from __future__ import annotations

import struct

import numpy as np


def load_stl(path: str) -> np.ndarray:
    """返回 (T, 3, 3) 三角形顶点；二进制、ASCII 两种 STL 都支持。"""
    with open(path, "rb") as f:
        data = f.read()
    if len(data) >= 84:
        n = struct.unpack("<I", data[80:84])[0]
        if 84 + 50 * n == len(data):
            rec = np.dtype([("normal", "<f4", 3), ("v", "<f4", (3, 3)), ("attr", "<u2")])
            return np.asarray(np.frombuffer(data, dtype=rec, count=n, offset=84)["v"], dtype=np.float64)
    tris, cur = [], []
    for line in data.decode("ascii", "ignore").splitlines():
        parts = line.split()
        if parts[:1] == ["vertex"]:
            cur.append([float(x) for x in parts[1:4]])
            if len(cur) == 3:
                tris.append(cur)
                cur = []
    if not tris:
        raise ValueError(f"无法解析 STL: {path}")
    return np.asarray(tris, dtype=np.float64)


def sample_surface(tris: np.ndarray, spacing: float) -> np.ndarray:
    """在每个三角形上按重心坐标格点采样，相邻采样点间距不超过 spacing；返回 (N, 3)。"""
    a, b, c = tris[:, 0], tris[:, 1], tris[:, 2]
    longest = np.maximum.reduce([np.linalg.norm(b - a, axis=1), np.linalg.norm(c - b, axis=1), np.linalg.norm(a - c, axis=1)])
    n_sub = np.maximum(1, np.ceil(longest / spacing)).astype(np.int64)
    out = []
    for n in np.unique(n_sub):
        sel = n_sub == n
        i, j = np.meshgrid(np.arange(n + 1), np.arange(n + 1), indexing="ij")
        keep = (i + j) <= n
        u, v = i[keep] / n, j[keep] / n                       # (m,)
        A, AB, AC = a[sel], b[sel] - a[sel], c[sel] - a[sel]  # (t, 3)
        chunk = max(1, int(2_000_000 // len(u)))              # 限制单次临时数组的大小
        for s in range(0, len(A), chunk):
            e = s + chunk
            pts = A[s:e, None, :] + u[None, :, None] * AB[s:e, None, :] + v[None, :, None] * AC[s:e, None, :]
            out.append(pts.reshape(-1, 3))
    return np.concatenate(out, axis=0)


def voxel_downsample(points: np.ndarray, cell: float) -> np.ndarray:
    """每个边长 cell 的体素只保留一个点（离体素中心最近的那个真实采样点）。"""
    lo = points.min(axis=0)
    idx = np.floor((points - lo) / cell).astype(np.int64)
    dims = idx.max(axis=0) + 1
    key = (idx[:, 0] * dims[1] + idx[:, 1]) * dims[2] + idx[:, 2]
    dist = np.linalg.norm(points - (lo + (idx + 0.5) * cell), axis=1)
    order = np.lexsort((dist, key))
    first = np.ones(len(order), dtype=bool)
    first[1:] = key[order][1:] != key[order][:-1]
    return points[order[first]]
