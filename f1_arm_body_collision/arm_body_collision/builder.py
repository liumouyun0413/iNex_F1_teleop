"""离线建模：URDF + collision mesh → CollisionModel（运行时用的 .npz）。需要 scipy。

步骤
----
1. 按受控关节把 URDF 切成刚体组（urdf_model.build_groups）。
2. 躯干侧每组建一个 SDF 体素网格（sdf.build_sdf，带封口）。
3. 手臂侧每组取外表面采样点：细采样 → 用该组自己的 SDF 去掉内部零件的面 → 降采样到 arm_point_spacing。
4. 结构性筛选（手臂组与躯干组之间隔的关节数很少时）：
     只隔 1 个关节（直接相连，如 link1 与装着手臂底座的胸部）→ 整对不检测；
     隔 2 ~ structural.max_joints 个关节 → 把这几个关节在限位内按 step_deg 扫一遍，只保留能穿进该躯干组
     至少 structural.penetrate_m 的点（真能撞上的点）。肩部关节壳体按设计就贴着胸部转（间隙只有几毫米），
     但穿不进去，这样就不会误报；上臂远端这类真能碰到的点仍然保留。
5. exclude_pairs 里的（手臂组, 躯干组）整对不检测。
6. 手臂点按 cluster_size 的空间小块聚簇，算簇代表点、簇半径和整组包围球（运行时分层筛选用）。
"""

from __future__ import annotations

import hashlib
import itertools
import re
import time
from typing import Callable, List

import numpy as np

from .checker import CollisionModel
from .kinematics import GroupKinematics
from .mesh_io import load_stl, sample_surface, voxel_downsample
from .sdf import build_sdf
from .urdf_model import Group, UrdfModel


def _group_triangles(group: Group) -> np.ndarray:
    return np.concatenate([(load_stl(m.path) * m.scale) @ m.origin[:3, :3].T + m.origin[:3, 3] for m in group.meshes])


def _outer_surface_points(tris: np.ndarray, spacing: float, close_radius: float) -> np.ndarray:
    fine = min(0.004, 0.5 * spacing)
    pts = voxel_downsample(sample_surface(tris, fine), fine)
    own = build_sdf(tris, h=0.005, pad=max(0.03, close_radius + 0.01), close_radius=close_radius)
    return voxel_downsample(pts[own.query(pts) > -0.0025], spacing)


def _clusters(pts: np.ndarray, active: np.ndarray, cell: float):
    """把一个 link 的点分簇：同一簇的点落在同一个边长 cell 的体素里，且参与检测的躯干组完全相同。

    返回（重排后的点, 重排后的 active, 每簇点数, 每簇代表点下标）。代表点取簇内最靠近簇中心的真实点：
    它的净距本身就是簇内最小净距的上界，减去簇半径（其余点到它的最大距离）就是下界。
    """
    idx = np.floor((pts - pts.min(axis=0)) / cell).astype(np.int64)
    dims = idx.max(axis=0) + 1
    pattern = np.unique(active, axis=0, return_inverse=True)[1].reshape(-1)
    key = ((pattern * dims[0] + idx[:, 0]) * dims[1] + idx[:, 1]) * dims[2] + idx[:, 2]
    order = np.argsort(key, kind="stable")
    pts, active = pts[order], active[order]
    counts = np.unique(key, return_counts=True)[1]
    rep = []
    for start, n in zip(np.cumsum(counts) - counts, counts):
        chunk = pts[start:start + n]
        center = 0.5 * (chunk.min(axis=0) + chunk.max(axis=0))
        rep.append(start + int(np.argmin(np.linalg.norm(chunk - center, axis=1))))
    return pts, active, counts, np.array(rep)


def build_model(cfg: dict, urdf_path: str, log: Callable[[str], None] = print) -> CollisionModel:
    """cfg: collision_config.yaml 的 model 段。"""
    t_start = time.time()
    urdf = UrdfModel(urdf_path, mesh_fallbacks=cfg.get("mesh_fallbacks") or {})
    for name, xyz in (cfg.get("joint_origin_offsets") or {}).items():
        joint = next((j for j in urdf.joints if j.name == name), None)
        if joint is None:
            raise ValueError(f"joint_origin_offsets: URDF 里没有关节 {name}")
        joint.origin[:3, 3] += xyz
        log(f"[build] 关节 {name} 原点修正 {xyz} → {joint.origin[:3, 3].round(4).tolist()}")
    groups = urdf.build_groups(cfg["actuated_joints"])
    arm_re = [re.compile(p) for p in cfg["arm_links"]]
    arm_groups = [i for i, g in enumerate(groups) if any(p.fullmatch(g.name) for p in arm_re)]
    body_groups = [i for i in range(len(groups)) if i not in arm_groups]
    if not arm_groups:
        raise ValueError("arm_links 没有匹配到任何刚体组")
    for i in body_groups:
        if groups[i].parent in arm_groups:
            raise ValueError(f"躯干组 {groups[i].name} 挂在手臂组下面，arm_links 配置不完整")
    log(f"[build] {urdf.name}: {len(groups)} 个刚体组（手臂 {len(arm_groups)}，躯干 {len(body_groups)}）")

    h, pad, close_r, cap = cfg["sdf_voxel_m"], cfg["sdf_pad_m"], cfg["close_radius_m"], cfg["report_cap_m"]
    spacing, cell = cfg["arm_point_spacing_m"], cfg["cluster_size_m"]
    if pad < cap + cell + h:
        raise ValueError("sdf_pad_m 须不小于 report_cap_m + cluster_size_m + sdf_voxel_m")

    grids = []
    for i in body_groups:
        t0 = time.time()
        grids.append(build_sdf(_group_triangles(groups[i]), h, pad, close_radius=close_r))
        log(f"[build] 躯干 {groups[i].name:<34s} SDF {'x'.join(map(str, grids[-1].data.shape)):>12s} "
            f"({len(groups[i].links)} 个 link, {time.time() - t0:.1f}s)")

    arm_pts = []
    for i in arm_groups:
        arm_pts.append(_outer_surface_points(_group_triangles(groups[i]), spacing, close_r))
        log(f"[build] 手臂 {groups[i].name:<34s} {len(arm_pts[-1]):5d} 点")

    parent = np.array([g.parent for g in groups])
    kin = GroupKinematics(parent, np.array([g.X_parent for g in groups]), np.array([g.axis for g in groups]))
    lower = np.array([g.lower for g in groups])
    upper = np.array([g.upper for g in groups])

    st = cfg["structural"]
    arm_active = [np.ones((len(p), len(body_groups)), dtype=bool) for p in arm_pts]
    for (a, ga), (b, gb) in itertools.product(enumerate(arm_groups), enumerate(body_groups)):
        if any(re.fullmatch(pa, groups[ga].name) and re.fullmatch(pb, groups[gb].name)
               for pa, pb in cfg.get("exclude_pairs") or []):
            arm_active[a][:, b] = False
            log(f"[build] 排除 {groups[ga].name} × {groups[gb].name}（exclude_pairs）")
            continue
        path = kin.path_joints(ga, gb)
        if len(path) > st["max_joints"]:
            continue
        if len(path) == 1:
            arm_active[a][:, b] = False
            log(f"[build] 结构筛选 {groups[ga].name} × {groups[gb].name}: 直接相连，不检测")
            continue
        d_min = _sweep(kin, grids[b], arm_pts[a], ga, gb, path, lower, upper, np.deg2rad(st["step_deg"]))
        keep = d_min <= -st["penetrate_m"]
        arm_active[a][:, b] = keep
        log(f"[build] 结构筛选 {groups[ga].name} × {groups[gb].name}（隔 {len(path)} 个关节）: 保留 {int(keep.sum())}/{len(keep)} 点")

    pts, pt_arm, pt_active, c_rep, c_radius, c_arm, c_count, gs_center, gs_radius = [], [], [], [], [], [], [], [], []
    offset = 0
    for a, (p, active) in enumerate(zip(arm_pts, arm_active)):
        p, active, counts, rep = _clusters(p, active, cell)
        pts.append(p)
        pt_arm.append(np.full(len(p), a))
        pt_active.append(active)
        for start, n, r in zip(np.cumsum(counts) - counts, counts, rep):
            c_radius.append(np.linalg.norm(p[start:start + n] - p[r], axis=1).max())
        c_rep.append(rep + offset)
        c_arm.append(np.full(len(counts), a))
        c_count.append(counts)
        center = 0.5 * (p.min(axis=0) + p.max(axis=0))
        gs_center.append(center)
        gs_radius.append(np.linalg.norm(p - center, axis=1).max())
        offset += len(p)
    pts, pt_arm, pt_active = np.concatenate(pts), np.concatenate(pt_arm), np.concatenate(pt_active)
    c_rep, c_arm, c_count = np.concatenate(c_rep), np.concatenate(c_arm), np.concatenate(c_count)
    c_start = np.cumsum(c_count) - c_count

    with open(urdf.path, "rb") as f:
        urdf_md5 = hashlib.md5(f.read()).hexdigest()
    meta = dict(cfg, urdf=urdf.path, urdf_md5=urdf_md5, built_at=time.strftime("%Y-%m-%d %H:%M:%S"))
    log(f"[build] 完成：{len(pts)} 点 / {len(c_count)} 簇，用时 {time.time() - t_start:.0f}s")
    return CollisionModel(
        meta, [g.name for g in groups], [g.joint or "" for g in groups], grids,
        parent=parent, X_parent=np.array([g.X_parent for g in groups]), axis=np.array([g.axis for g in groups]),
        lower=lower, upper=upper, arm_groups=np.array(arm_groups), body_groups=np.array(body_groups),
        pts=pts.astype(np.float32), pt_arm=pt_arm, pt_active=pt_active,
        c_rep=c_rep, c_radius=np.array(c_radius, dtype=np.float32), c_arm=c_arm, c_start=c_start, c_count=c_count,
        gs_center=np.array(gs_center, dtype=np.float32), gs_radius=np.array(gs_radius, dtype=np.float32),
    )


def _sweep(kin: GroupKinematics, grid, pts: np.ndarray, ga: int, gb: int, path: List[int],
           lower: np.ndarray, upper: np.ndarray, step: float):
    """把 path 上的关节在限位内按 step 扫一遍，返回手臂组各点到躯干组的最小净距。"""
    axes = []
    for g in path:
        lo, hi = (lower[g], upper[g]) if np.isfinite(lower[g]) and np.isfinite(upper[g]) else (-np.pi, np.pi)
        axes.append(np.linspace(lo, hi, max(2, int(np.ceil((hi - lo) / step)) + 1)))
    d_min = np.full(len(pts), np.inf)
    q = np.zeros(kin.n)
    for values in itertools.product(*axes):
        q[path] = values
        R, t = kin.fk(q)
        np.minimum(d_min, grid.query(((pts @ R[ga].T + t[ga]) - t[gb]) @ R[gb]), out=d_min)
    return d_min
