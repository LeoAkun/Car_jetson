# 轻量实车录包测试聊天交接

## 职责边界

本聊天只负责按操作者指令启动和停止轻量 rosbag，并检查录包产物。

- 收到“开始录包”后才启动录包。
- 收到“停止录包”后，向本聊天启动的录包进程组发送 `SIGINT`，等待其完成落盘。
- 不启动或停止导航、LIO、传感器驱动、底盘、无录包监测器或其他车辆进程。
- 不运行 `nav_task_monitor.py`、`no_bag_monitor.py`，避免把监测负载混入本轮。
- 不录制 costmap 和派生大点云。
- 只管理本轮保存的 PID/PGID，不能按进程名批量结束其他进程。

工作目录：

```text
/home/akun/workspace/Car_jetson
```

## 开始录包

先确认没有由本聊天遗留的活动录包。若发现其他录包进程，只报告 PID 和命令，
不要自动结束；等待操作者决定。

在项目目录执行：

```bash
set +u
source /opt/ros/humble/setup.bash
source /home/akun/workspace/Car_jetson/install/setup.bash
set -u

RUN_ID="$(date '+%Y-%m-%d_%H-%M-%S')_lightweight_core_bag"
RUN_DIR="/home/akun/workspace/Car_jetson/navigation_monitoring/runs/${RUN_ID}"
BAG_DIR="${RUN_DIR}/navigation_core_bag"
REC_NODE="lightweight_recorder_$(date '+%Y_%m_%d_%H_%M_%S')"
mkdir -p "$RUN_DIR"

TOPICS=(
  /imu
  /vehicle_status
  /rslidar_Pointcloud2
  /odom
  /odom_incremental
  /lio_sam/mapping/odometry
  /lio_sam/mapping/odometry_incremental
  /lio_sam/mapping/pose_with_identity
  /lio_sam/mapping/correction_event
  /lio_sam/correction_event
  /lio_sam/epoch_odometry
  /lio_sam/map_odom_correction
  /lio_sam/map_odom_status
  /lio_sam/localization_fault
  /lio_sam/imu_preintegration_ready
  /lio_sam/imu_preintegration_readiness
  /lio_sam/pipeline_timing
  /tf
  /tf_static
  /sensing/gnss/pose_with_covariance
  /odometry/gpsz
  /static_map/constraint
  /localization_session
  /localization_result
  /laser/scan_front
  /laser/scan_back
  /laser/scan_merge_laser
  /laser/scan_merge_laser_filtered
  /local_costmap/published_footprint
  /cmd_vel_raw
  /cmd_vel
  /cmd_vel_nav
  /plan
  /navigate_to_pose/_action/status
  /process_manager/fault
  /rosout
)

setsid ros2 bag record \
  --storage sqlite3 \
  --compression-mode none \
  --include-hidden-topics \
  --polling-interval 100 \
  --max-bag-size 1073741824 \
  --max-bag-duration 30 \
  --max-cache-size 16777216 \
  --node-name "$REC_NODE" \
  --output "$BAG_DIR" \
  "${TOPICS[@]}" \
  >"${RUN_DIR}/bag_record.log" 2>&1 < /dev/null &

BAG_PID=$!
BAG_PGID="$(ps -o pgid= -p "$BAG_PID" | tr -d ' ')"
printf '%s\n' "$BAG_PID" >"${RUN_DIR}/bag_record.pid"
printf '%s\n' "$BAG_PGID" >"${RUN_DIR}/bag_record.pgid"
printf '%s\n' "$REC_NODE" >"${RUN_DIR}/bag_record.node"
printf '%s\n' "$RUN_DIR" > /home/akun/workspace/Car_jetson/navigation_monitoring/current_lightweight_bag_run

ps -o pid,pgid,etimes,pcpu,pmem,args -p "$BAG_PID" \
  >"${RUN_DIR}/recorder_process_start.tsv"
```

启动后等待约 3 秒，确认：

1. PID 仍存在；
2. `bag_record.log` 出现订阅信息且没有 storage 错误；
3. 输出目录已经产生 SQLite 分片；
4. 报告 `RUN_DIR`、PID、PGID，不声称所有话题已有 publisher。

不要录制以下高负载或重复话题：

```text
/global_costmap/costmap_raw
/local_costmap/costmap_raw
/lio_sam/feature/cloud_info
/lio_sam/deskew/cloud_deskewed
/lio_sam/deskew/cloud_info
/lio_sam/feature/cloud_corner
/lio_sam/feature/cloud_surface
/lio_sam/mapping/map_global
/lio_sam/mapping/map_local
/lio_sam/mapping/cloud_registered
/lio_sam/mapping/cloud_registered_raw
```

## 停止录包

收到“停止录包”后读取固定指针，并验证目录、PID、PGID 都是具体值：

```bash
RUN_DIR="$(cat /home/akun/workspace/Car_jetson/navigation_monitoring/current_lightweight_bag_run)"
BAG_PID="$(cat "${RUN_DIR}/bag_record.pid")"
BAG_PGID="$(cat "${RUN_DIR}/bag_record.pgid")"

ps -o pid,pgid,etimes,pcpu,pmem,args -p "$BAG_PID" \
  >"${RUN_DIR}/recorder_process_before_stop.tsv" || true

kill -INT -- "-${BAG_PGID}"

for _ in $(seq 1 20); do
  if ! kill -0 "$BAG_PID" 2>/dev/null; then
    break
  fi
  sleep 0.5
done
```

若 10 秒后仍存在，先报告，不得直接 `SIGKILL`。只有操作者明确要求继续清理时，
才可对同一个已验证 PGID 发送 `SIGTERM`。

停止后执行：

```bash
set +u
source /opt/ros/humble/setup.bash
source /home/akun/workspace/Car_jetson/install/setup.bash
set -u

ros2 bag info "${RUN_DIR}/navigation_core_bag" \
  >"${RUN_DIR}/bag_info.txt" 2>&1
du -sh "${RUN_DIR}/navigation_core_bag" \
  >"${RUN_DIR}/bag_size.txt"
tail -100 "${RUN_DIR}/bag_record.log" \
  >"${RUN_DIR}/bag_record_tail.txt"
```

最终报告：

- 录包目录、时长、总大小和分片数；
- `/rslidar_Pointcloud2`、`/imu`、`/vehicle_status`、两个 correction event、
  `/lio_sam/map_odom_correction`、`/tf` 的消息数；
- 哪些指定话题为 0 条，并区分“没有 publisher”和“录包错误”；
- recorder 是否通过 `SIGINT` 正常退出；
- `bag_record.log` 是否存在丢帧、cache、storage 或 QoS 告警。

## 负载依据

11 月 26 日实车包的一个 14.4 秒分片约为 75.1 MiB/s。其中 global costmap
约 54.7 MiB/s、原始 3D 点云约 10.1 MiB/s、CloudInfo 约 4.7 MiB/s、map_local
约 2.6 MiB/s。本方案保留原始 3D 点云，预计约 10.5 MiB/s，比原方案降低约
86%。原始点云用于重跑 LIO 和检查点云空窗，不能由里程计事件替代。

