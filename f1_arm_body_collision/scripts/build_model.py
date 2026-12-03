#!/usr/bin/env python3
"""离线建模：读 config/collision_config.yaml 的 model 段，生成运行时用的模型文件（.npz）。

    python3 scripts/build_model.py [--config config/collision_config.yaml] [--urdf <urdf>] [--out <npz>]

需要 numpy、scipy、pyyaml；约 1~2 分钟。URDF 或 model 段任何一项改了都要重新跑。
"""

import argparse
import os
import sys

import yaml

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)
from arm_body_collision.builder import build_model  # noqa: E402


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--config", default=os.path.join(ROOT, "config", "collision_config.yaml"))
    ap.add_argument("--urdf", default=None, help="覆盖配置里的 model.urdf")
    ap.add_argument("--out", default=None, help="覆盖配置里的 model_file")
    args = ap.parse_args()

    cfg_dir = os.path.dirname(os.path.abspath(args.config))
    with open(args.config, encoding="utf-8") as f:
        cfg = yaml.safe_load(f)

    def resolve(path: str) -> str:
        return os.path.normpath(os.path.join(cfg_dir, os.path.expanduser(path)))

    model_cfg = dict(cfg["model"])
    urdf = os.path.abspath(args.urdf) if args.urdf else resolve(model_cfg.pop("urdf"))
    model_cfg.pop("urdf", None)
    out = os.path.abspath(args.out) if args.out else resolve(cfg["model_file"])

    model = build_model(model_cfg, urdf)
    os.makedirs(os.path.dirname(out), exist_ok=True)
    model.save(out)
    print(f"[build] 已写入 {out}（{os.path.getsize(out) / 1e6:.1f} MB）")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
