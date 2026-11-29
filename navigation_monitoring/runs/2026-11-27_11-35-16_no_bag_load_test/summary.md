# 2026-11-27 实车无录包负载测试

本轮无原始 rosbag，无法完整离线回放，不能替代实车安全验收。

## 结果

- 12:22:41 收到退出信号后，本轮监控进程正常退出，两份重启后采集文件均有停止标记。首次启动遇到 Humble 日志级别类型不兼容，修正后于 11:36:01 开始保留主记录。该短段保存在 `startup_attempt_1/`。主机随后重启，ROS 记录缺少约 333 s，重启原因未能从现有证据确定。
- 重启后四次 Nav2 bringup 均在 `collision_monitor` 配置阶段中止。`EmergencyStop.points` 要求 `double_array`，配置提供了字符串，随后 ProcessManager 健康检查超时。两路 costmap footprint 均为零样本，且未收到控制循环超期日志，本轮缺少 Nav2 正常运行负载数据。[四次容器日志摘录](nav2_container_evidence.txt)
- 重启后 2,031 条最终 LIO correction 中有 291 条 `arrival_delay_sec > 0.5 s`。11:59:26，第二个实例在三次 scan-to-map 修正连续被拒（0.339、0.306、0.569 m）后报 `LIO_SCAN_TO_MAP_UNRELIABLE`。该实例共 453 条 scan-to-map 拒绝，最大被拒绝的平移残差为 36.361 m，表示估计修正量。0.554 s 延迟的已接受小残差样本出现在首次 scan-to-map 拒绝之前，现有证据无法确定延迟触发了后续拒绝。
- 排除三个含跨会话步长的窗口后，`map→odom` 相邻 XY 最大差值为约 1.01 cm，未发现会话内达到观测阈值的步长标记。重启后 IMU、原始点云、融合激光及活跃时 `map→odom` 的典型接收频率见分段统计。
- 重启前主机 CPU 峰值 36.08%，1 分钟 load 峰值 5.07。重启后对应峰值为 37.08% 和 4.62，CPU 封装温度峰值 50°C，可用内存最低 25,369 MiB，CPU PSI `some avg10` 峰值 4.35%。异常 LIO 实例的 `mapOptimization` 进程平均占 94.90% 的单逻辑 CPU，采样峰值 290.49%。观察进程自身平均占用一颗逻辑 CPU 的 25.34%，该开销包含在主机 CPU 中。

[重启前分段汇总](segment_1_summary.md) · [重启后分段汇总](segment_2_summary.md) · [定位及管理器日志摘录](node_log_evidence.txt)

## 采集完整性

| 阶段 | 文件 | 有效行 | 解析失败行 | 尾部 NUL 字节 | 首末记录（北京时间） | 停止标记 |
|---|---|---:|---:|---:|---|---|
| 重启前 | `ros.jsonl` | 112 | 1 | 3389 | 11:36:01.149–11:44:42.739 | 缺少 |
| 重启前 | `system.jsonl` | 261 | 1 | 1733 | 11:36:01.151–11:44:39.204 | 缺少 |
| 重启后 | `ros.jsonl` | 6227 | 0 | 0 | 11:50:15.626–12:22:41.831 | 有 |
| 重启后 | `system.jsonl` | 975 | 0 | 0 | 11:50:15.628–12:22:41.808 | 有 |

- `ros.jsonl` 重启前末条至恢复首条间隔 332.9 s。
- `system.jsonl` 重启前末条至恢复首条间隔 336.4 s。

## 重启后 LIO 实例

每行按最终 correction 事件的首末到达时间取同段系统样本。`arrival_delay_sec` 来自对应 LIO 节点，以事件 Header 为基准。0.5 s 用于比较历次测试。拒绝数包含诊断中的所有拒绝原因。

| 实例 / generation | 最终 correction 首末（北京时间） | 原始 / 最终 / map correction 数 | 最终有效延迟数 | 最终 P95 / 最大 (s) | 最终 >0.5 s | 最终拒绝数 | 拒绝平移 / 偏航残差最大 (m / °) | 主机 CPU 中位数 / 峰值 (%) | 1 分钟 load 中位数 / 峰值 | 系统样本数 |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| `e7ed8bb2ee544f3db379aa6d392ee825` / 3 | 11:52:27.039–11:55:03.697 | 525 / 526 / 397 | 526 | 0.550 / 1.036 | 52 | 1 | 0.000 / 0.000 | 14.68 / 31.28 | 3.24 / 4.14 | 78 |
| `00cae60f5f734ef9aaeb76cc6904ca3b` / 3 | 11:59:07.687–12:01:42.368 | 501 / 501 / 166 | 501 | 0.687 / 2.897 | 160 | 470 | 36.361 / 0.127 | 16.23 / 31.49 | 2.13 / 3.73 | 78 |
| `0771c964817c41e195e4224c6da7591c` / 7 | 12:02:31.170–12:05:08.205 | 495 / 495 / 364 | 495 | 0.630 / 1.026 | 52 | 1 | 0.000 / 0.000 | 14.84 / 29.98 | 3.65 / 4.41 | 79 |
| `b2e9db32e606427f8385947937b631d1` / 3 | 12:09:26.293–12:12:00.810 | 509 / 509 / 435 | 509 | 0.536 / 0.844 | 27 | 1 | 0.000 / 0.000 | 14.78 / 29.24 | 3.07 / 4.24 | 77 |

- `e7ed8bb2ee544f3db379aa6d392ee825` 的原始 correction P95 / 最大延迟为 0.549 / 1.034 s，map correction 拒绝 0 条。 最终拒绝原因包括 scan-to-map skipped × 1。
- `00cae60f5f734ef9aaeb76cc6904ca3b` 的原始 correction P95 / 最大延迟为 0.684 / 2.896 s，map correction 拒绝 0 条。 最终拒绝原因包括 scan-to-map correction rejected × 453，loop rejected: repeated equivalent history constraint × 15，scan-to-map skipped × 1，loop candidate passed ICP and is pending graph update × 1。
  - 首个早于 scan-to-map 拒绝的已接受 >0.5 s 样本为 11:59:08.102，延迟 0.554 s，平移残差 0.0057 m。
  - 首个 scan-to-map 拒绝为 11:59:26.187，平移残差 0.339 m。此实例的 scan-to-map P95 / 最大延迟为 0.635 / 1.538 s。
  - 最大全类型延迟事件为 12:00:19.347 的 `loop rejected: repeated equivalent history constraint`。
- `0771c964817c41e195e4224c6da7591c` 的原始 correction P95 / 最大延迟为 0.629 / 1.026 s，map correction 拒绝 0 条。 最终拒绝原因包括 scan-to-map skipped × 1。
- `b2e9db32e606427f8385947937b631d1` 的原始 correction P95 / 最大延迟为 0.535 / 0.843 s，map correction 拒绝 0 条。 最终拒绝原因包括 scan-to-map skipped × 1。

## 重启后 map→odom 连续性

已知跨会话步长 3 条。按新定位接受后 1 s 内的首条间隔标记匹配。汇总最大值时排除含跨会话步长的 3 个窗口。

- 11:59:03.713 的跨会话间隔为 237.862 s，XY 差 0.1461 m，偏航角差 0.256°。
- 12:02:28.110 的跨会话间隔为 44.500 s，XY 差 1.4775 m，偏航角差 1.322°。
- 12:09:23.544 的跨会话间隔为 254.332 s，XY 差 0.2514 m，偏航角差 0.391°。

其余 130 个有效窗口合计 6351 对相邻样本，XY 步长最大 0.0101 m，偏航角最大 0.0381°，Header 间隔最大 0.1072 s。未发现会话内达到观测阈值的步长标记。

## 重启后健康检查和导航生命周期

收到健康检查日志 62 条、控制超期日志 0 条、costmap 相关日志 0 条。控制超期按收到的日志计数。

ProcessManager 报告 4 次启动健康检查超时，时间为 11:55:02.766、12:01:40.517、12:05:06.061、12:11:58.702。

首次超时详情为 navigation2健康检查失败: startup health check timed out: lifecycle nodes not active: /controller_server=inactive, /smoother_server=inactive, /planner_server=inactive, /behavior_server=inactive, /bt_navigator=inactive, /waypoint_follower=inactive, /velocity_smoother=inactive, /collision_monitor=unconfigured。

`TFUSION_TARGET_QUARANTINED` 日志 260 条，首末时间 11:52:28.021 至 12:11:58.798。

容器日志中，`collision_monitor` 读取 `EmergencyStop.points` 时要求 `double_array`，实际提供 `string`。记录到同一错误的容器日志如下。

- 11:52:50.338，`component_container_isolated_5948_1795751553813.log`。
- 11:59:26.675，`component_container_isolated_7023_1795751951334.log`。
- 12:02:52.415，`component_container_isolated_7338_1795752156800.log`。
- 12:09:47.797，`component_container_isolated_8091_1795752570077.log`。
