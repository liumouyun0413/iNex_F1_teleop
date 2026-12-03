"""URDF 解析与刚体分组。

只在离线建模（build_model）时使用；运行时检测只读建好的模型文件，不解析 URDF。

分组规则：每个“受控关节”的子 link 开一个刚体组，其余关节（fixed、轮子、传感器支架等）
一律锁在 0 位，子 link 并入父 link 所在的组。组内所有 collision mesh 都换算到组根 link 的坐标系。
"""

from __future__ import annotations

import os
import re
import xml.etree.ElementTree as ET
from dataclasses import dataclass, field
from typing import Dict, List, Optional, Sequence

import numpy as np


def rpy_matrix(roll: float, pitch: float, yaw: float) -> np.ndarray:
    cr, sr, cp, sp, cy, sy = np.cos(roll), np.sin(roll), np.cos(pitch), np.sin(pitch), np.cos(yaw), np.sin(yaw)
    return np.array([
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp, cp * sr, cp * cr],
    ])


def _origin(elem: Optional[ET.Element]) -> np.ndarray:
    T = np.eye(4)
    if elem is not None:
        T[:3, :3] = rpy_matrix(*[float(v) for v in elem.get("rpy", "0 0 0").split()])
        T[:3, 3] = [float(v) for v in elem.get("xyz", "0 0 0").split()]
    return T


@dataclass
class CollisionMesh:
    link: str
    path: str                 # 已解析的 mesh 文件绝对路径
    scale: np.ndarray
    origin: np.ndarray        # 4x4，mesh → link


@dataclass
class Joint:
    name: str
    type: str
    parent: str
    child: str
    origin: np.ndarray        # 4x4，子 link（关节零位）→ 父 link
    axis: np.ndarray
    lower: float
    upper: float


@dataclass
class Group:
    name: str                 # 组根 link 名
    joint: Optional[str]      # 驱动该组的受控关节（根组为 None）
    parent: int               # 父组下标（根组为 -1）
    X_parent: np.ndarray      # 4x4，关节坐标系 → 父组根坐标系
    axis: np.ndarray
    lower: float
    upper: float
    links: List[str] = field(default_factory=list)
    meshes: List[CollisionMesh] = field(default_factory=list)   # origin 已换算为 mesh → 组根


class UrdfModel:
    def __init__(self, urdf_path: str, mesh_fallbacks: Optional[Dict[str, str]] = None) -> None:
        self.path = os.path.abspath(urdf_path)
        self._dir = os.path.dirname(self.path)
        self._fallbacks = mesh_fallbacks or {}
        root = ET.parse(self.path).getroot()
        self.name = root.get("name", "robot")

        self.link_meshes: Dict[str, List[CollisionMesh]] = {}
        for link in root.findall("link"):
            name = link.get("name")
            meshes = []
            for col in link.findall("collision"):
                mesh = col.find("./geometry/mesh")
                if mesh is None:
                    raise ValueError(f"link {name}: 只支持 mesh 类型的 collision 几何")
                scale = np.array([float(v) for v in mesh.get("scale", "1 1 1").split()])
                meshes.append(CollisionMesh(name, self._resolve_mesh(mesh.get("filename")), scale, _origin(col.find("origin"))))
            self.link_meshes[name] = meshes

        self.joints: List[Joint] = []
        for j in root.findall("joint"):
            axis_elem, limit = j.find("axis"), j.find("limit")
            axis = np.array([float(v) for v in axis_elem.get("xyz").split()]) if axis_elem is not None else np.array([1.0, 0, 0])
            norm = np.linalg.norm(axis)
            self.joints.append(Joint(
                name=j.get("name"), type=j.get("type"),
                parent=j.find("parent").get("link"), child=j.find("child").get("link"),
                origin=_origin(j.find("origin")), axis=axis / norm if norm > 0 else np.array([1.0, 0, 0]),
                lower=float(limit.get("lower", "-inf")) if limit is not None else -np.inf,
                upper=float(limit.get("upper", "inf")) if limit is not None else np.inf,
            ))
        children = {j.child for j in self.joints}
        roots = [n for n in self.link_meshes if n not in children]
        if len(roots) != 1:
            raise ValueError(f"URDF 应只有一个根 link，实际 {roots}")
        self.root_link = roots[0]

    def _resolve_mesh(self, filename: str) -> str:
        rel = filename
        if rel.startswith("package://"):
            rel = rel[len("package://"):].split("/", 1)[1]          # 去掉包名，相对包根目录
            candidates = [os.path.join(self._dir, "..", rel)]
        else:
            candidates = [os.path.join(self._dir, rel)]
        base = os.path.basename(rel)
        if base in self._fallbacks:
            candidates.append(os.path.join(os.path.dirname(candidates[0]), self._fallbacks[base]))
        for i, path in enumerate(candidates):
            if os.path.isfile(path):
                if i > 0:
                    print(f"[urdf] mesh {base} 不存在，按 mesh_fallbacks 改用 {os.path.basename(path)}")
                return os.path.abspath(path)
        raise FileNotFoundError(f"找不到 mesh: {filename}（已尝试 {[os.path.abspath(c) for c in candidates]}）")

    def build_groups(self, actuated_patterns: Sequence[str]) -> List[Group]:
        """按受控关节名的正则列表分组；返回的列表满足“父组在前”。"""
        patterns = [re.compile(p) for p in actuated_patterns]
        by_parent: Dict[str, List[Joint]] = {}
        for j in self.joints:
            by_parent.setdefault(j.parent, []).append(j)

        groups: List[Group] = [Group(self.root_link, None, -1, np.eye(4), np.array([0.0, 0, 1]), 0.0, 0.0)]

        def visit(link: str, gi: int, T_link_in_group: np.ndarray) -> None:
            g = groups[gi]
            g.links.append(link)
            for m in self.link_meshes[link]:
                g.meshes.append(CollisionMesh(link, m.path, m.scale, T_link_in_group @ m.origin))
            for j in by_parent.get(link, []):
                X = T_link_in_group @ j.origin
                if any(p.fullmatch(j.name) for p in patterns):
                    if j.type not in ("revolute", "continuous"):
                        raise ValueError(f"受控关节 {j.name} 类型为 {j.type}，只支持转动关节")
                    groups.append(Group(j.child, j.name, gi, X, j.axis, j.lower, j.upper))
                    visit(j.child, len(groups) - 1, np.eye(4))
                else:
                    visit(j.child, gi, X)

        visit(self.root_link, 0, np.eye(4))
        return groups
