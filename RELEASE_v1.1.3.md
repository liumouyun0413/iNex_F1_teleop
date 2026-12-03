# v1.1.3 — Thor 加密部署快照

## 来源与范围

- 以 GitHub 的 `v1.1.2`（`4596443c54f05c56030326130f3493e3a06aeb6a`）为父版本。
- 2026-12-03 从 Thor 的 `~/f1_rokae_teleop` 同步运行文件到本地后发布。
- 不包含录制数据、运行日志、Python 缓存、备份、ROS 工作区 build/install/log 及旧 cyb 厂商源码。
- 除本地发布忽略规则和本说明外，保留 Thor 同步快照的代码、配置和可执行权限；本次没有修改或重启机器人。

## 主要变化

- 新增 `f1_arm_body_collision` 手臂—躯干碰撞检测部署包，以及预构建的 `model/huaqin_20260924_arm_body.npz`。
- 加密算法保留原包名 `arm_body_collision`，位于 `arm_body_collision_dist/arm_body_collision`；PyArmor 运行时与该包同级。
- 节点入口在导入算法前将 `arm_body_collision_dist` 加入 Python 搜索路径，修复找不到 `arm_body_collision` 的部署问题。
- `start_teleop.sh` 默认启动项目内部的碰撞节点；`CYB_DIR` 仍可通过环境变量覆盖。默认路径沿用 Thor 的 `~/f1_rokae_teleop/f1_arm_body_collision`，异地安装时需要覆盖。
- 包含 Thor 已有的 `f1_teleop/common_dist` 加密产物；历史版本已经跟踪的明文模块仍保留。本版本不是全项目加密发布。
- 配置沿用现场值：碰撞停止阈值 0.030 m、解除阈值 0.035 m，名义检测频率 200 Hz。
- 与 v1.1.2 的慢速配置相比，现场运动参数恢复正常速度：规划器 vmax 为 `[165,165,230,255,200,200,200]` °/s，amax 为 `[850,650,1700,2700,4000,4000,4000]` °/s²；末端速度上限为 1.5 m/s、角速度上限为 4.0 rad/s。这些是同步值，不是本次发布重新调参。

## 部署注意

- 加密文件头标记为 PyArmor 9.3.1 trial；需确认试用许可限制适用于实际部署。
- 原生 `pyarmor_runtime.so` 来自 Thor，必须使用兼容的 CPU 架构、操作系统和 Python 小版本；不能假定可在本地 x86 主机直接运行。
- 碰撞节点由启动脚本使用 `/usr/bin/python3` 运行；需要先加载 ROS 2 Jazzy 和对应的 iNex 消息工作区。
- 保留节点入口、`config`、`model` 的相对层级；PyArmor 不会替代数据文件的部署。
- 本次发布核对文件与脚本，不执行机器人遥操或运动测试；上传成功不代表新增的现场安全认证。
- README 中仍有旧 cyb 方案的历史描述，当前碰撞节点以启动脚本及 `f1_arm_body_collision` 配置为准。旧 cyb 源码不随本次发布打包。