#!/bin/bash
# 同步录制：关节指令/反馈/IK + 手柄 /lead/*_tcp + /inex/tcp_pose，固定时长
#   ./rec_all.sh [录制秒数=90] [等待手柄话题的最长秒数=180]
DUR=${1:-90}
WAIT=${2:-180}
cd ~/f1_rokae_teleop || exit 1
source /opt/ros/jazzy/setup.bash
source ~/workspace/inex_ros/install/setup.bash
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp RCUTILS_LOGGING_MAX_SEVERITY=ERROR

# /lead/*_tcp 要等遥操进入主循环且收到手柄数据后才有消息；没等到就开录会丢手柄数据
echo "[rec] 等待 /lead/left_tcp、/lead/right_tcp 出数据（最长 ${WAIT}s）..."
_deadline=$((SECONDS + WAIT))
for _topic in /lead/left_tcp /lead/right_tcp; do
    until timeout 3 ros2 topic echo --once "${_topic}" >/dev/null 2>&1; do
        if (( SECONDS >= _deadline )); then
            echo "[rec] ❌ ${WAIT}s 内没有收到 ${_topic}（遥操未运行或 PICO 未连接），未录制"; exit 1
        fi
        sleep 1
    done
done
echo "[rec] 手柄话题就绪，开始录制 ${DUR}s"

TS=$(date +%Y%m%d_%H%M%S); OUT=data/joint_csv; mkdir -p "$OUT"
timeout $((DUR+2)) ros2 topic echo --csv /lead/left_tcp  > "$OUT/lead_left_$TS.csv"  2>/dev/null &
timeout $((DUR+2)) ros2 topic echo --csv /lead/right_tcp > "$OUT/lead_right_$TS.csv" 2>/dev/null &
timeout $((DUR+2)) ros2 topic echo --csv /inex/tcp_pose  > "$OUT/tcp_pose_$TS.csv"   2>/dev/null &
# 每 5 s 一次的进程 CPU 快照（查遥操循环卡顿用）
top -b -d 5 -n $((DUR/5)) -o %CPU -w 180 2>/dev/null | awk '/^top -/{n=0} {if (++n<=32) print}' > "$OUT/top_$TS.txt" &
./record_joints_csv.sh --duration "$DUR" --ik --out "$OUT/joints_$TS.csv" 2>&1 | tail -3
wait
wc -l "$OUT"/*_$TS.csv
echo "TS=$TS"
