#!/usr/bin/env python3
"""查一个姿态的手臂-躯干净距（调 stop_margin、核对报警时用）。角度单位：度，顺序同驱动。

    python3 scripts/check_pose.py --left 90 90 -90 90 0 0 0 --right -90 90 90 90 0 0 0
                                  [--body b1 b2 b3 b4 b5] [--head h1 h2 h3] [--config ...]

输出最小净距、最近的一对，以及每个（手臂 link × 躯干 link）的净距表（cm，"." 表示超出量程）。
"""

import argparse
import os
import sys

import numpy as np
import yaml

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)
from arm_body_collision.checker import ArmBodyChecker  # noqa: E402


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--config", default=os.path.join(ROOT, "config", "collision_config.yaml"))
    ap.add_argument("--left", type=float, nargs=7, default=[90, 90, -90, 90, 0, 0, 0])
    ap.add_argument("--right", type=float, nargs=7, default=[-90, 90, 90, 90, 0, 0, 0])
    ap.add_argument("--body", type=float, nargs=5, default=[0] * 5)
    ap.add_argument("--head", type=float, nargs=3, default=[0] * 3)
    args = ap.parse_args()

    with open(args.config, encoding="utf-8") as f:
        cfg = yaml.safe_load(f)
    checker = ArmBodyChecker(os.path.normpath(os.path.join(os.path.dirname(os.path.abspath(args.config)), cfg["model_file"])))

    names = ([f"AR10-10_08L-W4C1C15_joint_{i}" for i in range(1, 8)] + [f"AR10-10_08R-W4C1C15_joint_{i}" for i in range(1, 8)]
             + [f"body_joint_{i}" for i in range(1, 6)] + [f"head_joint_{i}" for i in range(1, 4)])
    res = checker.check(checker.make_q(dict(zip(names, np.radians(args.left + args.right + args.body + args.head)))), full=True)

    stop = cfg["monitor"]["stop_margin_m"]
    print(f"最小净距 {res.clearance * 100:.1f} cm（{res.arm} × {res.body}）" if res.arm else f"所有部位净距 ≥ {checker.cap * 100:.0f} cm")
    print(f"stop_margin {stop * 100:.1f} cm → {'SAFE' if res.clearance >= stop else 'UNSAFE'}")
    width = max(len(n) for n in checker.body_names) + 1
    print(" " * 28 + "".join(f"{n:>{width}s}" for n in checker.body_names))
    for name, row in zip(checker.arm_names, res.matrix):
        print(f"{name:<28s}" + "".join(f"{'.' if v >= checker.cap else format(v * 100, '.1f'):>{width}s}" for v in row))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
