# 独立自动充电实车监控（偏差累计检查）

日期：2026-12-07

## 结果

本轮未形成有效倒车测试。独立对接控制器进入 `APPROACH` 并持续发布倒车指令，但 `cmdvel_2_ecu` 仍使用默认 `require_localization=true`；现场没有 `/lio_sam/map_odom_status=ACTIVE`，所以最终 ECU 输出始终为零电机、N 档和制动。车辆主车速始终为 0，未发生实际倒车。

对接状态随后因一次 `vehicle_pose_stale` 进入安全停车并返回 `FAILED`。失败后 `emergency_stop=true`、控制权释放、命令归零。测试进程和记录器均已结束；退出后车辆反馈为主车速及双轮速全零、N 档、自动驾驶 ON、驻车释放，未残留对接控制节点。

## 状态时间线

- `PRECHECK -> APPROACH`
- `OBSTACLE_HOLD(swept_footprint_obstacle)` 持续约 0.56 s 后，满足连续净空条件并以 `obstacle_cleared_resume` 返回 `APPROACH`，证明新保持/恢复逻辑在实车数据链中被执行。
- 两次短暂 `OBSERVATION_HOLD(dock_observation_invalid)`，均在目标稳定重获后返回 `APPROACH`。
- 最终 `STOPPING(vehicle_pose_stale) -> FAILED(vehicle_pose_stale)`。

## 偏差分析

分析窗口约 128 s，ECU非零电机命令数为 0，车辆主速度始终为 0，因此以下变化不是倒车中的机械累计误差：

- 雷达在 `base_link` 中测得的充电面纵向均值约 -2.5314 m，前后 10 s 均值变化约 -0.01 cm；横向均值约 +3.11 cm，前后变化约 +0.02 cm。雷达相对车体的桩体测量基本稳定。
- 局部里程计自身累计约 -0.58 cm 纵向漂移、+0.71° 航向漂移。
- 将稳定的雷达相对测量投到漂移的 `dock_odom` 后，固定桩位前后 10 s 均值表现为纵向约 -0.59 cm、横向约 -3.12 cm、航向约 +0.85° 的变化。
- 其中约 3.1 cm 横向变化主要由 2.53 m 距离乘以约 0.71° 航向漂移产生，并非雷达把桩体中心横向测偏。
- 车辆静止时前轮反馈偶发出现大小接近、符号相反的约 ±0.22～0.30 m/s 脉冲；均值多数接近零，但少量不对称样本会被短程积分器积成毫米级位移，需要单独处理。

## 数据

- ROS bag：`run1/run1_0.db3`
- 大小约 102 MiB，包含后雷达、IMU、车辆反馈、TF、控制状态、命令和 ECU 输出。

## 后续阻塞项

1. 独立包是无地图模式，应明确决定是否仅在该入口把 `cmdvel_2_ecu.require_localization` 设为 `false`；正式导航入口继续保留定位门禁。不能用伪造 `ACTIVE` 消息绕过。
2. 增强局部位姿查询对单次 TF 查询失败的诊断，区分“确实陈旧”和“瞬时查询失败”。
3. 在重新运动测试前，处理静止轮速毛刺和 IMU零偏，否则锁定后的里程计末段可能继续累计横向误差。
