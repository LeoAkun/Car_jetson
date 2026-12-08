# 2026-12-06 独立自动充电实车监控测试

## 结论

本轮未完成实际倒车或自动对接。静态预检成功返回 `READY sensors_and_target_valid`；运动模式随后进入 `APPROACH`，但当前已安装的 `cmdvel_2_ecu` 以 `control_context=managed` 启动，而 `/lio_sam/map_odom_status` 没有发布者，因此最终 ECU 层的定位安全锁始终保持。整个运动窗口内 2543 帧 ECU 消息全部为 `motor=0`、`steer=0`、`brake=true`，车辆没有实际倒车。监控确认无继续等待价值后，通过 `/standalone_docking/stop` 主动停止；最终为 `STOPPED reason=operator_stop`、控制权释放、车辆实测速度为零。

没有绕过定位安全锁，也没有修改或优化运行代码。测试结束后 `/ecu` 发布者数量恢复为 0。

## 测试步骤

1. 启动前确认 `/sensors_ready=true`、`is_autodrive=true`、`cur_speed=0`、IMU与后雷达数据新鲜，且 `/ecu` 发布者为 0。
2. 默认 `dry_run:=true` 启动独立包；捕获 P0 后返回 `READY sensors_and_target_valid`。
3. 结束静态实例并确认 `/ecu` 发布者释放。
4. 以 `dry_run:=false calibrated:=true sensors_ready_timeout_sec:=0.75` 启动运动实例，同时录制 rosbag并监控车辆、ECU、目标观测、控制状态和本地里程计。
5. 发现控制器处于 `APPROACH`、但 ECU 始终零速制动后，调用软件停止服务并关闭本轮节点。

## 运动窗口统计

- 从首个独立包状态到 `STOPPED`：36.548 s。
- 状态：`WAIT_SENSORS -> SENDING -> DOCKING`；控制核心 `PRECHECK -> APPROACH`。
- ECU：2543 帧，最大电机命令 0，最大转角命令 0，全部 `brake=true`、N挡。
- 主车速：3654 帧全部 `cur_speed=0`，`is_autodrive=true`。
- 雷达观测：989 帧，其中 985 帧有效；充电面距离 2.52185～2.52690 m，横向 -0.11948～-0.11348 m，偏航 -0.024～1.418°，质量 0.671～0.783。
- `/sensors_ready` 未出现 false。
- 控制器停止前出现一次 `vehicle_pose_stale`；约 0.095 s 后操作员停止请求生效。
- 活动窗口本地里程计 x 从 0 漂移至 -2.917 mm，但车辆主速度始终为 0。

## 发现的问题

### 1. 当前直接阻断：独立包与已安装 ECU 转换器的运行上下文不匹配

运行时 `/lio_sam/map_odom_status` 的发布者数量为 0。已安装转换器默认 `managed`，会在缺少新鲜 `ACTIVE` 定位状态时保持最终速度禁止；独立启动文件没有覆盖 `control_context`，却仍使用 `/cmd_vel_selected`。因此上层能够获得控制权并进入 `APPROACH`，但最终 ECU 层只输出制动停车。

此外，当前已安装转换器与工作区源码／build 产物不一致：安装文件 SHA-256 为 `f9bf628a...`，源码与 build 均为 `35a93685...`。直接重编译可能改变当前安全语义，故本轮没有擅自重编译或绕过互锁。

### 2. 轮速反馈存在周期性异常，可能制造虚假里程计运动

车辆静止期间有 11/3654 帧轮速绝对值超过 0.01 m/s，多数表现为左右轮约 `-0.28/+0.28 m/s`；其中一帧为左轮 `-0.292 m/s`、右轮 `0`。当前独立里程计使用左右有符号均值，该非对称帧产生了约 `-0.146 m/s` 的瞬时估计，并累计约 2.9 mm 虚假倒车位移。若发生在锁定或末段，可能触发 `actual_motion_limit`、`odometry_jump`、锁定位置漂移或错误的剩余距离判断。

### 3. TF／车辆位姿新鲜度仍可能中断倒车

本轮在操作员停止前记录到 `vehicle_pose_stale`。本地里程计消息总体连续，但控制节点采用零等待的最新 TF 查询，短暂查询失败或时间戳超出 0.20 s 即会失败停车。需要后续单独区分是真实 TF 发布间隙、执行器调度延迟还是停止时序的偶发现象。

### 4. 无运动时缺少上层进度看门狗

总超时和锁定末段超时当前均为 0。上层已进入 `APPROACH`，但实际 ECU 命令和车辆位移持续为零时，不会自动报告“命令被最终安全层抑制”，会无限等待，必须依靠外部监控或人工停止。

### 5. 真实倒车开始后仍需重点关注的失败来源

- 当前 P0 观测横向偏差约 11.3～11.9 cm，需在有限转向能力下收敛到锁定门限 3 cm；若纠偏不足，可能触发 `insufficient_alignment_space`，到 0.60 m 仍未锁定则触发 `lock_alignment_not_achieved`。
- 目标轮廓丢失、遮挡、关联到相似物体或扫描／TF时间不一致，会进入观测保持并最终触发 `dock_observation_reacquire_timeout`。
- CAN、IMU、轮速、TF或控制权超过新鲜度门限，会触发 `vehicle_feedback_stale`、`vehicle_pose_stale`、`control_not_owned` 等停车。
- 障碍进入扫掠车体包络或预测制动轨迹，会触发 `obstacle`／碰撞保护。
- 停车确认、静止多帧锁定、锁定后横向3 cm／航向3°、0.70 m末段行程、目标越界和最终几何容差均可能安全终止倒车。

### 6. 进程退出不够干净

在先完成软件停止、确认零速制动后，对 launch 发送 Ctrl-C；`cmdvel_2_ecu` 正常退出，但控制器和 mux 出现“context invalid／shutdown already called”异常，另外两个节点以 SIGINT 退出。该问题没有造成车辆运动，但会把正常测试结束记录成进程错误并干扰故障诊断。

## 数据位置

- `actual_run_bag/`：124.82 s、50,772 条消息、59.1 MiB。
- `dry_run_ros_logs/`：静态预检日志。
- `actual_run_ros_logs/`：运动实例日志。

