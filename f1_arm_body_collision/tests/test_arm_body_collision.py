"""python3 -m pytest tests -q

依赖 scipy（建 SDF）；FK 对照需要 pinocchio，模型相关用例需要先跑过 scripts/build_model.py，缺了就跳过。
"""

import os
import sys

import numpy as np
import pytest
import yaml

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)

from arm_body_collision.checker import ArmBodyChecker  # noqa: E402
from arm_body_collision.kinematics import GroupKinematics  # noqa: E402
from arm_body_collision.sdf import build_sdf  # noqa: E402
from arm_body_collision.urdf_model import UrdfModel  # noqa: E402

CONFIG_DIR = os.path.join(ROOT, "config")
with open(os.path.join(CONFIG_DIR, "collision_config.yaml"), encoding="utf-8") as _f:
    CFG = yaml.safe_load(_f)
MODEL_FILE = os.path.normpath(os.path.join(CONFIG_DIR, CFG["model_file"]))
URDF_FILE = os.path.normpath(os.path.join(CONFIG_DIR, CFG["model"]["urdf"]))

LEFT = [f"AR10-10_08L-W4C1C15_joint_{i}" for i in range(1, 8)]
RIGHT = [f"AR10-10_08R-W4C1C15_joint_{i}" for i in range(1, 8)]
HOME = dict(zip(LEFT + RIGHT, np.radians([90, 90, -90, 90, 0, 0, 0, -90, 90, 90, 90, 0, 0, 0])))


# --------------------------------------------------------------------------- #
def _box_triangles(half, open_top=False):
    hx, hy, hz = half
    v = np.array([[sx * hx, sy * hy, sz * hz] for sx in (-1, 1) for sy in (-1, 1) for sz in (-1, 1)])
    quads = [(0, 1, 3, 2), (4, 5, 7, 6), (0, 1, 5, 4), (2, 3, 7, 6), (0, 2, 6, 4)] + ([] if open_top else [(1, 3, 7, 5)])
    return np.array([[v[a], v[b], v[c]] for q in quads for a, b, c in ((q[0], q[1], q[2]), (q[0], q[2], q[3]))])


def _box_sdf(p, half):
    d = np.abs(p) - np.asarray(half)
    return np.linalg.norm(np.maximum(d, 0.0), axis=1) + np.minimum(d.max(axis=1), 0.0)


def test_sdf_matches_analytic_box():
    half = (0.10, 0.06, 0.08)
    grid = build_sdf(_box_triangles(half), h=0.006, pad=0.08)
    p = np.random.default_rng(0).uniform(-0.17, 0.17, size=(5000, 3))
    exact = _box_sdf(p, half)
    got = grid.query(p)
    outside = (exact > 0.006) & (exact < 0.07)
    assert np.abs(got[outside] - exact[outside]).max() < 0.002
    assert (got[exact < -0.012] < 0).all()                       # 实心内部为负
    inside = (exact < -0.012) & (exact > -0.045)                 # 更深处截断在 -neg_cap
    assert np.abs(got[inside] - exact[inside]).max() < 0.004


def test_sdf_closing_fills_open_shell():
    half = (0.10, 0.02, 0.08)                                    # 顶面敞开、口宽 4 cm 的薄壳
    tris = _box_triangles(half, open_top=True)
    inside = np.array([[0.0, 0.0, 0.0], [0.05, 0.0, -0.03]])
    assert (build_sdf(tris, h=0.006, pad=0.08).query(inside) > 0).all()                      # 不封口：内腔算外部
    assert (build_sdf(tris, h=0.006, pad=0.08, close_radius=0.03).query(inside) < 0).all()   # 封口：算实体
    above = np.array([[0.0, 0.0, 0.08 + 0.05]])                  # 开口正上方 5 cm：到封口面的距离
    assert abs(build_sdf(tris, h=0.006, pad=0.08, close_radius=0.03).query(above)[0] - 0.05) < 0.008


# --------------------------------------------------------------------------- #
@pytest.mark.skipif(not os.path.isfile(URDF_FILE), reason="没有 URDF")
def test_fk_matches_pinocchio():
    pin = pytest.importorskip("pinocchio")
    urdf = UrdfModel(URDF_FILE, mesh_fallbacks=CFG["model"]["mesh_fallbacks"])
    groups = urdf.build_groups(CFG["model"]["actuated_joints"])
    kin = GroupKinematics([g.parent for g in groups], np.array([g.X_parent for g in groups]), np.array([g.axis for g in groups]))
    model = pin.buildModelFromUrdf(URDF_FILE)
    data = model.createData()
    rng = np.random.default_rng(0)
    for _ in range(20):
        q_pin = pin.neutral(model)
        q = np.zeros(len(groups))
        for i, g in enumerate(groups[1:], start=1):
            q[i] = rng.uniform(-2.0, 2.0)
            q_pin[model.joints[model.getJointId(g.joint)].idx_q] = q[i]
        pin.forwardKinematics(model, data, q_pin)
        pin.updateFramePlacements(model, data)
        R, t = kin.fk(q)
        for i, g in enumerate(groups):
            ref = data.oMf[model.getFrameId(g.name)]
            assert np.abs(R[i] - ref.rotation).max() < 1e-9 and np.abs(t[i] - ref.translation).max() < 1e-9


# --------------------------------------------------------------------------- #
@pytest.fixture(scope="module")
def checker():
    if not os.path.isfile(MODEL_FILE):
        pytest.skip("没有模型文件，先运行 scripts/build_model.py")
    return ArmBodyChecker(MODEL_FILE)


def test_hierarchy_equals_bruteforce(checker):
    rng = np.random.default_rng(1)
    lo = np.maximum(checker.model.lower[1:], -np.pi)
    hi = np.minimum(checker.model.upper[1:], np.pi)
    for _ in range(200):
        q = rng.uniform(lo, hi)
        brute = checker.check_bruteforce(q)
        assert np.array_equal(checker.check(q, full=True).matrix, brute)
        res = checker.check(q)
        assert res.clearance == brute.min()
        if res.arm:
            pair = (checker.arm_names.index(res.arm), checker.body_names.index(res.body))
            assert brute[pair] == brute.min()


def test_home_pose_is_clear_of_stop_margin(checker):
    res = checker.check(checker.make_q(HOME))
    assert res.clearance > CFG["monitor"]["release_margin_m"] + 0.01


def test_nearest_points_span_the_clearance(checker):
    q = checker.make_q({LEFT[1]: np.radians(95)}, base=checker.make_q(HOME))      # 左肘向躯干内收 5°
    res = checker.check(q)
    assert res.arm.startswith("AR10-10_08L") and 0.02 < res.clearance < 0.045
    assert abs(np.linalg.norm(res.arm_point - res.body_point) - res.clearance) < 0.004


def test_measured_contact_pose_reads_zero(checker):
    # 2026-12-02 真机实测：左肘贴住机身不动时的关节反馈（度）
    body = dict(zip([f"body_joint_{i}" for i in range(1, 6)], np.radians([-0.117, -0.042, -0.006, 0.232, -0.291])))
    head = dict(zip([f"head_joint_{i}" for i in range(1, 4)], np.radians([1.015, -26.746, 0.882])))
    left = dict(zip(LEFT, np.radians([75.11, 102.26, -56.70, 116.67, 26.57, -8.16, 18.0])))
    right = dict(zip(RIGHT, np.radians([-89.9, 87.66, 87.92, 90.5, 1.5, -0.1, -1.2])))
    res = checker.check(checker.make_q({**body, **head, **left, **right}))
    assert abs(res.clearance) < 0.01 and res.arm.startswith("AR10-10_08L")


def test_known_collisions_are_detected(checker):
    home = checker.make_q(HOME)
    # 左臂内收到关节 2 限位附近：上臂贴到胸侧（肩部结构性筛选后这一对仍然有效），前臂穿进胸部
    res = checker.check(checker.make_q({LEFT[1]: np.radians(120)}, base=home), full=True)
    link2 = checker.arm_names.index("AR10-10_08L-W4C1C15_link2")
    assert res.matrix[link2, checker.body_names.index("body_link_5")] < 0.015
    assert res.clearance < 0 and res.arm.startswith("AR10-10_08L")
    # 左手折回胸前（肘 133°，超过旧模型 96° 的钳位）：夹爪穿进胸部
    left = dict(zip(LEFT, np.radians([59, 71, -23, 133, 27, 4, -27])))
    res = checker.check(checker.make_q(left, base=home))
    assert res.clearance < 0 and res.arm.endswith("L-W4C1C15_link7") and res.body == "body_link_5"


def test_inex_generic_joint_names_cover_the_model(checker):
    """iNex v1.0 的 26 轴通用名换成模型名后，模型的受控关节一个不缺，补零轴不在模型里。"""
    pytest.importorskip("rclpy")
    pytest.importorskip("inex_ros2_interface")
    from realtime_joint_safety_monitor import canonical_joint_names

    generic = ([f"body_{i}" for i in range(1, 7)] + [f"head_{i}" for i in range(1, 7)]
               + [f"left_{i}" for i in range(1, 8)] + [f"right_{i}" for i in range(1, 8)])
    names = canonical_joint_names(generic)
    idx = checker.index_map(names)
    assert set(checker.joint_names) <= set(names)
    assert [g for g, i in zip(generic, idx) if i < 0] == ["body_6", "head_4", "head_5", "head_6"]
    assert names[12] == LEFT[0] and names[25] == RIGHT[6]
    assert canonical_joint_names(checker.joint_names) == checker.joint_names
