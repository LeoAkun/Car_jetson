# 2026-12-04 传感器健康失败与下午修改复核

- 检查日期：2026-12-04，现场时间 UTC+8。
- 范围：只读检查源代码、下午工作树修改、ROS bag、ProcessManager 日志、systemd 状态和实时 `/sensors_ready`/`diagnostics`。未修改代码或运行配置，未重启服务，未清理进程。
- 结论：下午的已知修改修复了 Nav2 参数转发和坑洞 costmap 参数重试，但没有修改传感器健康判定、点云链路或 Linux/FastDDS 缓冲。Nav2 参数修改后曾完成全栈启动；之后 `/sensors_ready` 仍多次变为 false，说明传感器间歇健康失败仍在。

## 当前判定为健康的条件

来源：[sensor_health_monitor.py](/home/akun/workspace/Car_jetson/real_ws/src/launch_real/launch_real/sensor_health_monitor.py:43)、[sensors.launch.py](/home/akun/workspace/Car_jetson/real_ws/src/launch_real/launch/sensors.launch.py:64)。传感器启动参数文件和当前 monitor 进程参数确认 `sensor_data_timeout_sec=1.0`、`heartbeat_hz=5.0`、`diagnostics_hz=1.0`。

必须同时满足以下所有条件，`/sensors_ready` 才发布 `true`：

1. 最近 1 秒内都收到以下 7 路有效输入，且各消息 header 时间戳大于 0 并严格递增：
   - `/imu`：方向、角速度、线加速度字段均为有限数。
   - `/rslidar_Pointcloud2`：宽、高、每点步长有效，行步长足够，数据长度覆盖所有行。
   - `/laser/scan_front`、`/laser/scan_back`、`/laser/scan_merge_laser`、`/laser/scan_merge_laser_filtered`：ranges 非空，角度元数据有限、增量为正、最大角大于最小角。range 中的 NaN/Inf 不会单独使其失效。
   - `/vehicle_status`：`cur_speed` 和 `cur_steer` 为有限数。
2. TF buffer 可立即查询到 `base_link` 到 `imu_link`、`rslidar`、`front_laser`、`rear_laser`、`laser_link` 的变换。

有任一路从未收到有效消息、消息无效、时间戳为零/不递增、数据年龄超过 1 秒，或 TF 查询失败，就会判 `false`。该检查不看障碍点数量。`/sensors_ready` 每秒发布 5 次；ProcessManager 另要求其心跳新鲜度不超过 0.75 秒，且最近值必须为 true。启动门禁目前是瞬时检查，**没有 3 秒连续稳定观察**。

## 今天失败时间线和可确认原因

ProcessManager 在 15:49 至 16:57 期间多次记录启动拒绝、启动期间传感器失效或运行健康检查失败。提取的全部相关事件见 [process_manager_events.json](process_manager_events.json)。其中有若干启动失败属于 `/sensors_ready=false`，不能只从 ProcessManager 的通用错误文本确定是哪一路。

15:54 至 15:55 左右，现场采样的 `/diagnostics` 明确报告 `/rslidar_Pointcloud2` 连续变 stale，记录值包括 1.41 秒、2.31 秒和 1.40 秒，超过 1 秒门限后会直接使 ready 为 false。原始诊断摘录见 [earlier_live_diagnostic_evidence.json](earlier_live_diagnostic_evidence.json)。

下午轻量 bag 于 15:56:49 至 16:32:09 录制，但没有包含 `/sensors_ready` 或 `/diagnostics`，也没有记录原始 `/rslidar_points`。按 bag 的接收时间戳离线比对，最终点云有 3966 帧、平均约 1.87 Hz，620 次接收间隔大于 1 秒，最大间隔 13.249 秒。多个传感器话题也有长间隔，统计详情见 [bag_sensor_timing.json](bag_sensor_timing.json)。

在 ProcessManager 报传感器 false 的相邻时刻，bag 中点云分别至少有以下可直接对应的超时：

| 时间（UTC+8） | 上一帧点云年龄 | 之后测得的接收间隔 |
| --- | ---: | ---: |
| 15:57:30.648 | 3.730 秒 | 3.826 秒 |
| 16:25:39.370 | 1.139 秒 | 1.400 秒 |
| 16:26:00.173 | 1.352 秒 | 1.800 秒 |
| 16:26:09.100 | 1.979 秒 | 3.912 秒 |
| 16:26:15.487 | 1.353 秒 | 2.898 秒 |
| 16:26:55.492 | 3.570 秒 | 3.700 秒 |
| 16:31:10.102 | 4.279 秒 | 4.399 秒 |

16:25:18.386 的一次 false 附近，bag 中七路话题年龄都小于 0.1 秒，因此仅凭这份 bag 不能解释那次 false；当时 TF 状态和 `/diagnostics` 未录制，仍无法排除 TF 短暂不可查或记录/执行时序差异。16:56 导航退出及 16:57 再次重定位失败发生在 bag 结束后，既有轻量包也没有当时诊断明细，不能事后指定具体失效项。

## 与前几天的捕获频率对比

各轻量 bag 按同一方式用 SQLite 记录接收时间戳重算相邻帧间隔。这里的 Hz 是**rosbag 订阅端实际写入率**，不是传感器网络口或驱动发布端的直接测量。

| 日期与来源 | 点云帧数 / 观测跨度 | 平均捕获率 | P95 接收间隔 | 大于 1 秒间隔 | 最大间隔 |
| --- | ---: | ---: | ---: | ---: | ---: |
| 2026-11-27，无 bag 的实时监视 | 实时窗口统计 | 9.39 Hz | — | 0/115 个 5 秒窗口无点云 | 0.80 秒 |
| 2026-11-29 轻量 bag | 10997 / 1893.9 秒 | 5.81 Hz | 0.399 秒 | 165 次 | 24.600 秒 |
| 2026-12-01 12:17 轻量 bag | 5575 / 672.0 秒 | 8.29 Hz | 0.210 秒 | 3 次 | 2.058 秒 |
| 2026-12-01 12:52 短 bag | 686 / 77.5 秒 | 8.84 Hz | 0.110 秒 | 1 次 | 7.114 秒 |
| 2026-12-02 轻量 bag | 11261 / 1249.8 秒 | 9.01 Hz | 0.200 秒 | 1 次 | 1.704 秒 |
| 2026-12-04 轻量 bag | 3966 / 2119.0 秒 | 1.87 Hz | 2.199 秒 | 620 次（15.64%） | 13.249 秒 |

完整重算数据见 [previous_bag_cloud_timing.json](previous_bag_cloud_timing.json)。短 bag 的最大间隔容易受到开始/结束切片影响；11 月 29 日的 bag 平均值和长间隔也不应当当成健康基线。因此，“前几天完全没问题”并不符合录包证据：11 月 29 日和 12 月 1 日已有低捕获率或长空洞，**12 月 2 日在接近 9 Hz 的情况下仍有一次 1.704 秒间隔，已经超过当前 1 秒门限**。较可信的健康参考是 11 月 27 日无 bag 实时监视，以及 12 月 2 日的大部分连续区间：约 9 Hz，典型/P95 间隔约 0.1/0.2 秒。

12 月 4 日不是只被一个跨服务重启的大间隔拉低：间隔中位数约 0.199 秒，但 P95 已达 2.199 秒，P99 达 4.499 秒，620 个间隔超过门限。首个最大间隔 13.249 秒出现在 15:58:11.719 至 15:58:24.968，恰逢传感器启动批次切换；这解释了该处长洞，但解释不了之后持续的高比例间隔超限。

## 今天相较历史恶化的可见条件

- bag 的 `/rosout` 有 76,085 条记录，其中 **70,726 条**是 ProcessManager 对未声明的 `pothole_layer.enabled` 参数进行无间隔重试的重复警告；发生在 15:59:28 至 16:01:55，平均约 480 条/秒。12 月 2 日同类 bag 的 ProcessManager 日志只有 12 条，且没有该警告洪流。按分钟对齐的日志和点云计数见 [recording_minute_density.json](recording_minute_density.json)。
- 参数警告洪流发生时，bag 每分钟只收到 409–465 帧点云（约 6.8–7.8 Hz），已经低于近 9–10 Hz 的常见水平；洪流结束后，点云捕获仍只有每分钟约 35–98 帧（约 0.6–1.6 Hz）。因此无界重试是明确的额外负载，**但不能单独解释洪流结束后的持续点云缺帧**。下午已加入的指数退避修复针对这一项；本次 bag 在修复生效和 ProcessManager 重启之前录制。
- 传感器服务在本轮 bag 中途重新启动，造成了首个 13.249 秒空洞。数次导航启动/清理和重复传感器故障也让本轮不是与先前静态采集相同的负载条件。
- 当前复核到的 `rmem_max/default` 仍只有 212,992 字节，RoboSense 实际 socket 和 FastDDS/ROS UDP sockets 也仍使用小缓冲；在另一段空闲态 65 秒观测中，全局 UDP 接收缓冲错误还增加了 3,293 次，同时多个 DDS/ROS UDP socket 的 drop 计数上升。此状态与大 PointCloud2 的 Best-Effort 交付丢失相符，是持续缺帧的重要嫌疑，但全局计数和这段稍后的采样不能证明 15:59–16:32 每个丢失帧的具体链路。

综合判断：12 月 4 日同时叠加了可直接确认的服务重启空洞、导航启动期间 70,726 条参数重试日志、未修复的 UDP/DDS 接收缓冲压力，以及全点云 Python 健康订阅的 CPU 成本。历史 bag 证明间歇长空洞并非当天才出现；12 月 4 日恶化到 15.64% 的相邻帧间隔超出 1 秒，远高于 12 月 2 日的 1/11260。记录缺少原始 `/rslidar_points`，因此目前不能严谨地把主因精确归到 RoboSense UDP 输入、转换器处理、DDS 分发或 rosbag 订阅其中某一环。

### 对丢包层级的判断边界

截至 16:59:35 本轮系统启动后，65 秒只读采样期间系统全局 `Udp RcvbufErrors` 从 54,318 增至 57,611（增加 3,293，约 50.7 次/秒）。同一时段内，`ss` 的 per-socket drop 计数在多个 DDS/ROS UDP participant socket 上继续增加；RoboSense 原始 UDP 端口 6699/7788 在采样快照的 socket drop 字段为 0。采样前后原始快照保存在 `before_snmp.txt`、`after_snmp.txt`、`before_sockets.txt`、`after_sockets.txt`。

这支持当前 DDS/本机 UDP 接收队列存在丢弃压力，但系统全局累计数不能唯一归因到 RoboSense 原始端口；采样快照的 0 也不能证明更早的原始雷达窗口没有丢包。由于 bag 未记录 `/rslidar_points`，无法从现有证据把最终点云缺帧定性为转换发布端、DDS 传输端或两者共同作用。

## 下午修改做了什么、实际效果如何

今天下午工作树的主要修改在：

- [run.real_launch.py](/home/akun/workspace/Car_jetson/nav2/src/nav2/launch/run.real_launch.py:40) 及 [navigation_launch.py](/home/akun/workspace/Car_jetson/nav2/src/navigation2/nav2_bringup/launch/navigation_launch.py)：把 Nav2 和坑洞检测的参数入口分开命名，并用独立参数作用域传给各自子启动，处理通用 `params_file` 冲突。
- [process_manager.py](/home/akun/workspace/Car_jetson/multi_map_navigation/src/multi_map_navigation/multi_map_navigation/process_manager.py:80) 及 [navigation_config.yaml](/home/akun/workspace/Car_jetson/multi_map_navigation/src/multi_map_navigation/config/navigation_config.yaml:64)：给可选坑洞 costmap 参数重试加入退避和单代次尝试上限。

进程管理日志显示：16:47 左右随后依次报告 `re_localization`、`nav2_init_pose`、LIO-SAM 和 Navigation2 启动成功；因此 Nav2 参数链问题在那次运行中确实越过了此前缺少 `/follow_waypoints` 的失败点。但 16:56:03 Navigation2 仍因 `/sensors_ready=false` 被关闭；16:57 左右重定位启动期间也继续因同一 readiness 布尔值失败。Nav2 修改有效没有消除传感器健康失败。

传感器监视器源码最后修改时间为 2026-12-01；今天没有观察到其判定逻辑被改。当前 systemd 传感器服务在 16:59:35 启动，驱动日志确认 RoboSense socket 接收缓冲仍为 212,992 字节；运行参数仍是 1.0 秒。当前 `net.core.rmem_max/default` 也是 212,992 字节；`car-sensors.service` 没有加载项目 `nav2/fastdds.xml`。下午修改没有部署既有计划中的 UDP/FastDDS 缓冲统一配置。

另一个未解决的负载项：`sensor_health_monitor` 持续订阅完整 PointCloud2；当前进程约占单核 40%。这有成本，但现有采样不能单独证明它就是点云断流的根因。

## 现在的运行状态（只读采样）

检查时传感器服务为 active/running，当前实例从 16:59:35 起运行；`NRestarts=0`。17:12:17 至 17:13:22 的 65 秒只读观察中：

- `/sensors_ready` 收到 325 条，全为 `true`，期间没有状态切换。
- `car_sensors/navigation_inputs` 收到 65 条 diagnostics，全为 `OK / ready`。
- ProcessManager、重定位、LIO-SAM 和 Nav2 当前没有运行；因此这是无导航负载下的恢复证据，不是导航负载稳定性验收。
- UDP 全局接收缓冲错误仍持续增加；接收缓冲配置也未改变。

实时心跳和诊断逐条记录见 [live_ready_diagnostics.jsonl](live_ready_diagnostics.jsonl)，汇总见 [live_summary.json](live_summary.json)。

## 后续需要处理/复测

- [ ] 保持 1 秒数据超时的真实故障保护；只对“开始导航”加约 3 秒连续 ready 稳定观察，任一 false 重置窗口。
- [ ] 让监视器只在 ready 状态变化时记录失效话题及 age、恢复原因，后续包录 `/sensors_ready` 和 `car_sensors/navigation_inputs` diagnostics。
- [ ] 分层核对 UDP 缓冲设置和 FastDDS 配置是否实际加载；按端口 6699/7788 与各 DDS socket 分别记录前后 drop 增量。
- [ ] 评估完整点云订阅造成的 CPU 开销及小型健康心跳替代方案，一次只保留一种健康判定方案。
- [ ] 先确认现场残留测试订阅的用途；获得确认后再清理。其后开展至少 30 分钟静态和导航负载复测。
- [ ] 对未录到 diagnostics 的失败单独保留不确定性；不要将 LIO 匹配问题和 sensor readiness 故障混为一谈。

