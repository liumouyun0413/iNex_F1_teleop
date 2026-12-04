#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""手臂-躯干碰撞检测节点，发布 /f1_safety/is_safe（std_msgs/Bool）与 /f1_safety/collision_clearance（Float64，米）。

话题、消息类型、文件名都与 cyb_safe_control_real 的同名节点一致，遥操侧（SafetyGuard）不用改；
用 start_teleop.sh 启动时指定 CYB_DIR=<本目录> 即可换成本节点。

被检查的构型（与原节点相同）：
  * 双臂 —— 遥操下发的 ServoJ 指令 /inex/servo_cmd（q_deg，度）；某只手臂的指令停流超过 cmd_stale_sec 后，
            该手臂改用 /inex/joint_states 反馈。
  * 腰、头 —— 始终用 /inex/joint_states 反馈。
/inex/joint_states 的关节名既可以是模型（URDF）关节名，也可以是 iNex v1.0 的通用名 body_N/head_N/left_N/right_N
（按序号一一对应；补零的 body_6、head_4~6 不在模型里，不参与检测）。

判定：净距 < stop_margin_m → is_safe=False；之后净距 ≥ release_margin_m 才恢复 True。
状态翻转时打印最近的（手臂 link × 躯干 link）、净距和当时的全部关节角；每 report_period_sec 打印一行统计（含周期内最小净距）。
只订阅和发布上述话题，不下发任何控制指令。

    /usr/bin/python3 realtime_joint_safety_monitor.py [--config config/collision_config.yaml]
        [--safe-topic T] [--clearance-topic T] [--check-hz HZ]

依赖：numpy、pyyaml、rclpy、inex_ros2_interface（需先 source iNex 工作区）。模型文件由 scripts/build_model.py 生成。
"""

from __future__ import annotations

import argparse
import os
import re
import sys
import time

import numpy as np
import rclpy
import yaml

ROOT = os.path.dirname(os.path.abspath(__file__)) 
sys.path.insert(0, os.path.join(ROOT, "arm_body_collision_dist"))

from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, Float64

from inex_ros2_interface.msg import ServoCommand

from arm_body_collision.checker import ArmBodyChecker

ROOT = os.path.dirname(os.path.abspath(__file__))
LEFT_JOINTS = [f"AR10-10_08L-W4C1C15_joint_{i}" for i in range(1, 8)]
RIGHT_JOINTS = [f"AR10-10_08R-W4C1C15_joint_{i}" for i in range(1, 8)]
PART_JOINTS = {1: LEFT_JOINTS, 2: RIGHT_JOINTS}          # ServoCommand.part → 关节名

# iNex v1.0 驱动没有 inex_ros2_mechanical_description，/inex/joint_states 用通用名 <分区>_<序号>
_GENERIC_NAME = re.compile(r"(body|head|left|right)_(\d+)")
_GENERIC_TO_MODEL = {
    "body": "body_joint_{}",
    "head": "head_joint_{}",
    "left": "AR10-10_08L-W4C1C15_joint_{}",
    "right": "AR10-10_08R-W4C1C15_joint_{}",
}


def canonical_joint_names(names) -> list:
    """/inex/joint_states 关节名 → 模型关节名；通用名按序号换成模型名，其余原样返回。"""
    out = []
    for name in names:
        m = _GENERIC_NAME.fullmatch(name)
        out.append(_GENERIC_TO_MODEL[m.group(1)].format(m.group(2)) if m else name)
    return out


def _fmt(values_rad) -> str:
    return "[" + " ".join(f"{v:.1f}" for v in np.degrees(values_rad)) + "]"


class ArmBodyCollisionMonitor(Node):
    def __init__(self, checker: ArmBodyChecker, cfg: dict) -> None:
        super().__init__("arm_body_collision_monitor")
        self.checker = checker
        self.stop_margin = float(cfg["stop_margin_m"])
        self.release_margin = float(cfg["release_margin_m"])
        self.cmd_stale = float(cfg["cmd_stale_sec"])
        self.report_period = float(cfg["report_period_sec"])
        self.joint_state_topic = cfg["joint_state_topic"]

        self._part_idx = {part: checker.index_map(names) for part, names in PART_JOINTS.items()}
        for part, idx in self._part_idx.items():
            if (idx < 0).any():
                raise RuntimeError(f"模型里没有关节 {[n for n, i in zip(PART_JOINTS[part], idx) if i < 0]}")
        self._fb_names = None            # 最近一帧 joint_states 的关节名（用于检测布局变化）
        self._fb_src = self._fb_dst = None
        self._fb_position = None
        self._cmd_rad = {1: None, 2: None}
        self._cmd_time = {1: 0.0, 2: 0.0}

        self._unsafe = False
        self._source = None
        self._n_fb = self._n_cmd = 0
        self._times_ms = []
        self._period_min = (np.inf, "")            # 本报告周期内的最小净距及对应的一对
        self._last_report = time.monotonic()

        self.safe_pub = self.create_publisher(Bool, cfg["is_safe_topic"], qos_profile_sensor_data)
        self.clearance_pub = self.create_publisher(Float64, cfg["clearance_topic"], qos_profile_sensor_data)
        self.create_subscription(JointState, self.joint_state_topic, self.on_joint_state, qos_profile_sensor_data)
        self.create_subscription(ServoCommand, cfg["servo_cmd_topic"], self.on_servo_cmd, qos_profile_sensor_data)
        self.create_timer(1.0 / float(cfg["check_hz"]), self.on_timer)

    # 回调里只存数据，计算都在定时器里做 ------------------------------------ #
    def on_joint_state(self, msg: JointState) -> None:
        if msg.name != self._fb_names:
            names = canonical_joint_names(msg.name)
            idx = self.checker.index_map(names)
            missing = sorted(set(self.checker.joint_names) - set(names))
            self._fb_names = msg.name
            if missing or len(msg.position) != len(names):
                self._fb_src = self._fb_position = None
                print(f"[Safety] ❌ {self.joint_state_topic} 缺少关节 {missing}，无法检测（不发布 is_safe）", flush=True)
            else:
                self._fb_src = np.flatnonzero(idx >= 0)
                self._fb_dst = idx[self._fb_src]
                if names != list(msg.name):
                    unused = [n for n, i in zip(msg.name, idx) if i < 0]
                    print(f"[Safety] {self.joint_state_topic} 为 iNex 通用关节名，已按序号对应到模型关节；不参与检测的轴：{unused}", flush=True)
        if self._fb_src is not None:
            self._fb_position = msg.position
            self._n_fb += 1

    def on_servo_cmd(self, msg) -> None:
        if msg.cmd_type != 0 or msg.part not in self._cmd_rad or len(msg.q_deg) < 7:
            return
        self._cmd_rad[msg.part] = np.radians(np.asarray(msg.q_deg[:7], dtype=np.float64))
        self._cmd_time[msg.part] = time.monotonic()
        self._n_cmd += 1

    # ------------------------------------------------------------------ #
    def on_timer(self) -> None:
        if self._fb_position is None:
            return
        now = time.monotonic()
        q = np.zeros(len(self.checker.joint_names))
        q[self._fb_dst] = np.asarray(self._fb_position, dtype=np.float64)[self._fb_src]
        source = []
        for part, label in ((1, "L"), (2, "R")):
            fresh = self._cmd_rad[part] is not None and now - self._cmd_time[part] <= self.cmd_stale
            if fresh:
                q[self._part_idx[part]] = self._cmd_rad[part]
            source.append(f"{label}:{'cmd' if fresh else 'fb'}")
        source = " ".join(source)
        if source != self._source:
            self._source = source
            print(f"[Safety] 双臂检查对象 → {source}（cmd = ServoJ 指令，fb = 关节反馈）", flush=True)

        if not np.isfinite(q).all():                  # 输入异常（NaN/Inf）：按不安全处理
            self.safe_pub.publish(Bool(data=False))
            if not self._unsafe:
                self._unsafe = True
                print(f"[Safety] ⚠️ UNSAFE: 关节数据含 NaN/Inf | {source}", flush=True)
            return

        t0 = time.perf_counter()
        res = self.checker.check(q)
        self._times_ms.append((time.perf_counter() - t0) * 1000.0)

        safe = bool(res.clearance >= (self.release_margin if self._unsafe else self.stop_margin))
        self.safe_pub.publish(Bool(data=safe))
        self.clearance_pub.publish(Float64(data=float(res.clearance)))

        pair = f"{res.arm} × {res.body}" if res.arm else "无（都在量程外）"
        if res.clearance < self._period_min[0] or not self._period_min[1]:
            self._period_min = (res.clearance, pair)
        if safe == self._unsafe:                      # 状态翻转
            self._unsafe = not safe
            idx = self.checker.index_map
            head = "✅ 恢复 SAFE" if safe else f"⚠️ UNSAFE（阈值 {self.stop_margin * 100:.1f} cm）"
            print(f"[Safety] {head}: 净距 {res.clearance * 100:.1f} cm | {pair} | {source} | "
                  f"L={_fmt(q[self._part_idx[1]])} R={_fmt(q[self._part_idx[2]])} "
                  f"body={_fmt(q[idx([f'body_joint_{i}' for i in range(1, 6)])])} "
                  f"head={_fmt(q[idx([f'head_joint_{i}' for i in range(1, 4)])])}", flush=True)

        elapsed = now - self._last_report
        if elapsed >= self.report_period and self._times_ms:
            t = np.asarray(self._times_ms)
            print(f"[Safety] feedback_rx={self._n_fb / elapsed:.1f}Hz servo_cmd_rx={self._n_cmd / elapsed:.1f}Hz "
                  f"src={source} compute={len(t) / elapsed:.1f}Hz mean={t.mean():.2f}ms max={t.max():.2f}ms "
                  f"status={'SAFE' if safe else 'UNSAFE'} min_clearance={self._period_min[0] * 100:.1f}cm ({self._period_min[1]})",
                  flush=True)
            self._n_fb = self._n_cmd = 0
            self._times_ms = []
            self._period_min = (np.inf, "")
            self._last_report = now


def main() -> int:
    ap = argparse.ArgumentParser(description="手臂-躯干碰撞检测节点（发布 is_safe 与净距，不下发控制指令）")
    ap.add_argument("--config", default=os.path.join(ROOT, "config", "collision_config.yaml"))
    ap.add_argument("--safe-topic", default=None, help="覆盖 monitor.is_safe_topic")
    ap.add_argument("--clearance-topic", default=None, help="覆盖 monitor.clearance_topic")
    ap.add_argument("--check-hz", type=float, default=None, help="覆盖 monitor.check_hz")
    args = ap.parse_args()

    with open(args.config, encoding="utf-8") as f:
        cfg = yaml.safe_load(f)
    mon = cfg["monitor"]
    for key, value in (("is_safe_topic", args.safe_topic), ("clearance_topic", args.clearance_topic), ("check_hz", args.check_hz)):
        if value is not None:
            mon[key] = value
    if mon["release_margin_m"] < mon["stop_margin_m"]:
        raise SystemExit("配置错误：release_margin_m 不能小于 stop_margin_m")

    model_path = os.path.normpath(os.path.join(os.path.dirname(os.path.abspath(args.config)), os.path.expanduser(cfg["model_file"])))
    checker = ArmBodyChecker(model_path)
    meta = checker.model.meta
    print(f"[Safety] 模型 {model_path}（{os.path.basename(meta['urdf'])}，建于 {meta['built_at']}）| "
          f"{len(checker.arm_names)} 个手臂 link × {len(checker.body_names)} 个躯干 link | "
          f"stop {mon['stop_margin_m'] * 100:.1f} cm / release {mon['release_margin_m'] * 100:.1f} cm | "
          f"{mon['check_hz']:.0f} Hz → {mon['is_safe_topic']}", flush=True)

    rclpy.init()
    node = ArmBodyCollisionMonitor(checker, mon)
    # start_teleop.sh 以日志里出现“[Safety] 等待”作为节点就绪的标志
    print(f"[Safety] 等待 {mon['joint_state_topic']}；只发布 is_safe 与净距，不下发控制指令", flush=True)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
