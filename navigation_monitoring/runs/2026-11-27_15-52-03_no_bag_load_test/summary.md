# 2026-11-27 下午实车无录包负载测试

本轮无原始 rosbag，无法完整离线回放，不能替代实车安全验收。

## 采集区间与落盘核对

采集时间为 2026-11-27 15:52:04 至 2026-11-27 16:01:38（北京时间），最长记录跨度 574.2 s。

- `system.jsonl` 解析出 289 条记录，启动标记存在，末行停止标记存在，读取或解析错误 0 条。
- `ros.jsonl` 解析出 1843 条记录，启动标记存在，末行停止标记存在，读取或解析错误 0 条。

## 两次任务的退出原因

两次任务均使用 map2 路线 21 → 22 → 23，两次都完成初始定位并通过 LIO 10/10 启动门槛。第一轮终止于 LIO 连续拒绝，第二轮终止于 Nav2 组件加载响应超时。现有导航日志未记录这两次任务向 Nav2 发出首个行驶目标。

### 第一次任务

- 15:52:19.623，LIO 预积分检测到 0.327 s 的 IMU 时间戳间隔，超过 0.200 s 门限，执行内部重置。监控同一窗口也看到 IMU 最大接收间隔约 0.336 s。imageProjection 在 LIO 启动后的数秒内报告等待 IMU 时间覆盖。15:52:23，LIO 随后通过稳定门槛，ProcessManager 开始启动 Nav2。[预积分启动日志](/home/akun/.ros/log/lio_sam_imuPreintegration_59478_1795765936827.log#L3)
- 故障前，监控端原始 3D 点云连续两个 5 s 窗口降至 5.4 和 5.6 Hz，最大接收间隔约 0.60 s。此时 IMU 和 odom 已恢复到约 100 Hz。15:52:35.222 最后一条正常匹配后，约 6.0 s 才观察到下一条 scan-to-map 事件。该间隔是监控端两个修正事件的到达间隔，期间仍收到点云和里程计。
- 15:52:41.227 起三次平移修正为 0.603、0.555、0.590 m，均超过 0.30 m 门限。第三次后，15:52:42.924 触发 `LIO_SCAN_TO_MAP_UNRELIABLE`。首条拒绝时零速更新日志给出底盘反馈 0.000 km/h，估计速度由 0.181 降到 0.130 m/s。该记录描述估计状态与底盘反馈，不能用于推算实际位移。[首轮 LIO 修正与零速更新日志](/home/akun/.ros/log/lio_sam_imuPreintegration_59478_1795765936827.log#L99)
- 43 条实际 scan-to-map 中有 6 条被拒，延迟 P95 / 最大为 0.821 / 0.937 s。43 条逐帧配对的原始至最终修正年龄增量 P95 为 1.75 ms，长延迟在原始修正发布时已经存在。恢复后的 IMU、变稀的点云接收和 correction 停顿共同限定了异常窗口，现有数据无法确定点云发布端、DDS 或节点回调哪一环首先出现间隔，也无法从时间先后确认它们造成残差增大。
- Nav2 成功加载全部组件，在 15:52:44.720 确认生命周期就绪，晚于 LIO 报故障。任务在 15:52:46.439 因该定位故障终止。期间记录 50 条局部、5 条全局 costmap footprint。局部在约 2.45 s 的活跃段接近 20 Hz，后文整窗频率受启停切片影响。[首轮 Nav2 启动日志](../2026-11-14_11-38-38_manual_publish_monitor/nav2_2026-11-27_15-52-23.log) · [导航管理器日志](/home/akun/.ros/log/python3_59303_1795765885332.log#L18)

### 第二次任务

- 539 条实际 scan-to-map 全被接受，最大平移残差 0.033 m，延迟 P95 / 最大为 0.537 / 0.746 s。其中 32 条超过 0.5 s，仍全部接受。531 条逐帧配对的原始至最终年龄增量 P95 为 1.10 ms。选择实际 scan-to-map 事件时排除了两次启动中的 `scan-to-map skipped` 及其他来源事件。
- 15:53:39.620 和 15:53:39.788，Nav2 容器两次报告向 `/nav2_container/_container/load_node` 发送服务响应超时。launch 无组件加载成功回执。组件加载器需等当前响应后才会继续同一序列的下一项，健康检查在约 150 s 后仍缺少九个节点，包括两个 lifecycle manager，15:56:08.480 判启动失败。容器自身平均只用单个逻辑 CPU 的 0.34%，峰值 1.50%。现场证据定位到加载响应环节，无法从这些日志确认 DDS 发现、通信或线程调度中的具体起因。[第二轮 Nav2 启动日志](../2026-11-14_11-38-38_manual_publish_monitor/nav2_2026-11-27_15-53-38.log) · [ProcessManager 日志](/home/akun/.ros/log/python3_59295_1795765885199.log#L47)
- 上午的故障发生在 `collision_monitor` 参数配置阶段。本轮第一次已成功加载并激活该组件，第二次超时发生在此前的组件加载阶段。

### Costmap 告警与负载

- 第一次首条 `722 个点、0 个被标记` 告警在 15:52:42.504，晚于首次 scan-to-map 拒绝约 1.28 s。计数属于局部障碍层标记过程。源码会检查高度、距传感器的距离和地图边界。实车配置的局部标记量程为 0.1–7 m，`inf_is_valid` 开启，正无穷回波会按接近扫描最大量程处理。当前扫描最大量程为 10 m，超出标记范围的回波不会写成障碍。现有日志没有各过滤分支计数或原始扫描，无法确认 722 个点分别被哪条规则挡下。[障碍层过滤源码](../../../nav2/src/navigation2/nav2_costmap_2d/plugins/obstacle_layer.cpp#L496) · [实车局部代价地图参数](../../../nav2/src/nav2/config/nav2_real_params.yaml#L395)
- 整机中位 CPU 8.80%，峰值 40.91% 出现在首轮启动阶段（15:52:18），早于 Nav2 启动请求。第一次定位故障附近的整机采样约 8.5%–14.5%。1 分钟 load 峰值 5.52 出现在第二次 Nav2 启动附近，CPU PSI `some avg10` 峰值为 5.17%，封装温度最高 58°C，可用内存最低约 22,838 MiB。采样未显示持续的整机饱和，Nav2 首轮配置期间容器曾使用约 2.10 颗逻辑 CPU。观察进程全轮平均使用单个逻辑 CPU 的 22.34%。
- 唯一 `map→odom` 步长标记出现在新定位会话的首帧，跨越 47.10 s，XY 差 0.396 m。排除含该事件的窗口后，相邻 TF 最大 XY 差 1.00 cm，最大 yaw 差 0.023°，最大 Header 间隔 0.105 s。
- 未收到 Nav2 控制循环超期日志。第一次只有数秒 costmap 更新，第二次未激活，两次都缺少持续行驶样本，本轮无法评估持续控制负载或无录包相对于有录包的开销差。

## 系统负载

系统样本 287 个。

| 指标 | 中位数 / P95 / 最大值 | 峰值或最低值时间 |
|---|---:|---:|
| CPU 使用率 (%) | 8.80 / 28.09 / 40.91 | 40.91（15:52:18） |
| 可用内存 (MiB) | 27380.65 / 27422.39 / 27430.49 | 22838.07（15:52:44） |
| 1 分钟 load | 2.21 / 4.22 / 5.52 | 5.52（15:53:38） |
| 5 分钟 load | 2.93 / 3.60 / 3.72 | 3.72（15:53:38） |
| 15 分钟 load | 2.39 / 2.52 / 2.55 | 2.55（15:54:28） |

- 温度峰值（°C）acpitz 27.8，x86_pkg_temp 58.0。
- PSI `avg10` 峰值（%）cpu/full 0.00%，cpu/some 5.17%，io/full 0.00%，io/some 0.00%，memory/full 0.00%，memory/some 0.00%。

### 进程 CPU

按观测期间的平均 CPU 排序，每组最多列 4 项。100% 为一颗逻辑 CPU。

| 组 | 名称 | PID | TID | 平均 (%) | 峰值 (%) | 样本数 |
|---|---|---:|---:|---:|---:|---:|
| nav2 | component_conta | 59647 | — | 129.62 | 209.49 | 8 |
| navigation_manager | navigation_mana | 59303 | — | 43.23 | 57.00 | 286 |
| liosam | lio_sam_mapOpti | 59798 | — | 37.78 | 69.50 | 76 |
| monitor | python3 | 59459 | — | 22.34 | 38.49 | 286 |
| liosam | lio_sam_mapOpti | 59484 | — | 22.25 | 55.49 | 12 |
| liosam | lio_sam_imagePr | 59794 | — | 17.52 | 26.00 | 76 |
| map_odom_authority | map_odom_author | 59293 | — | 17.21 | 32.00 | 286 |
| liosam | lio_sam_imuPrei | 59792 | — | 16.35 | 25.50 | 76 |
| process_manager | process_manager | 59295 | — | 3.81 | 29.00 | 286 |
| nav2 | component_conta | 59962 | — | 0.34 | 1.50 | 74 |

### 线程 CPU

按观测期间的平均 CPU 排序，每组最多列 4 项。100% 为一颗逻辑 CPU。

| 组 | 名称 | PID | TID | 平均 (%) | 峰值 (%) | 样本数 |
|---|---|---:|---:|---:|---:|---:|
| nav2 | component_conta | 59647 | 59674 | 86.25 | 100.50 | 8 |
| navigation_manager | navigation_mana | 59303 | 59303 | 33.20 | 43.50 | 286 |
| nav2 | component_conta | 59647 | 59668 | 22.94 | 99.50 | 8 |
| monitor | python3 | 59459 | 59459 | 19.32 | 29.50 | 286 |
| map_odom_authority | map_odom_author | 59293 | 59293 | 15.55 | 25.00 | 286 |
| liosam | lio_sam_mapOpti | 59798 | 59945 | 10.47 | 19.50 | 76 |
| liosam | lio_sam_mapOpti | 59798 | 59944 | 10.41 | 19.50 | 76 |
| liosam | lio_sam_mapOpti | 59798 | 59943 | 10.37 | 19.50 | 76 |
| liosam | lio_sam_mapOpti | 59798 | 59798 | 5.66 | 11.00 | 76 |
| nav2 | component_conta | 59647 | 59706 | 4.50 | 4.50 | 1 |
| process_manager | process_manager | 59295 | 59384 | 1.77 | 8.00 | 286 |
| monitor | python3 | 59459 | 59466 | 1.77 | 3.00 | 286 |
| nav2 | component_conta | 59647 | 59690 | 1.69 | 13.00 | 8 |
| navigation_manager | navigation_mana | 59303 | 59790 | 1.61 | 3.50 | 241 |
| navigation_manager | navigation_mana | 59303 | 59476 | 1.54 | 4.00 | 280 |
| navigation_manager | navigation_mana | 59303 | 59380 | 1.54 | 4.00 | 286 |
| map_odom_authority | map_odom_author | 59293 | 59344 | 1.07 | 2.00 | 286 |
| monitor | python3 | 59459 | 59471 | 0.74 | 2.00 | 286 |
| process_manager | process_manager | 59295 | 59404 | 0.42 | 7.50 | 286 |
| process_manager | process_manager | 59295 | 59295 | 0.26 | 1.00 | 286 |
| map_odom_authority | map_odom_author | 59293 | 59341 | 0.24 | 6.50 | 286 |
| monitor | python3 | 59459 | 59463 | 0.18 | 7.50 | 286 |
| process_manager | process_manager | 59295 | 59595 | 0.17 | 5.50 | 278 |
| map_odom_authority | map_odom_author | 59293 | 59343 | 0.15 | 5.00 | 286 |

## 定位话题频率与新鲜度

接收年龄为窗口结束时距最后回调的时间。Header 年龄采用消息时间戳，表中的 P95 最大值是各窗口 P95 的最大值。典型频率取收到消息窗口的中位数。

| 话题或 TF 边 | 接收数 | 零接收窗口 | 典型频率 (Hz) | 接收年龄最大值 (s) | 接收间隔最大值 (s) | Header 年龄 P95 最大值 (s) |
|---|---:|---:|---:|---:|---:|---:|
| `/global_costmap/published_footprint` | 5 | 113/115 | 0.50 | 533.24（16:01:38） | 0.70（15:52:49） | 0.94（15:52:44） |
| `/imu` | 57304 | 0/115 | 100.00 | 0.01（15:52:23） | 0.34（15:52:23） | 0.00（15:52:23） |
| `/laser/scan_merge_laser` | 16983 | 0/115 | 29.74 | 0.03（15:55:29） | 0.33（15:52:23） | 0.01（15:52:23） |
| `/lio_sam/correction_event` | 585 | 78/115 | 3.39 | 330.06（16:01:38） | 51.50（15:53:39） | 0.94（15:52:33） |
| `/lio_sam/map_odom_correction` | 466 | 81/115 | 2.90 | 330.05（16:01:38） | 65.92（15:53:39） | 0.49（15:53:39） |
| `/lio_sam/map_odom_status` | 5737 | 0/115 | 10.00 | 0.10（15:52:23） | 0.11（15:52:28） | — |
| `/lio_sam/mapping/correction_event` | 575 | 78/115 | 3.39 | 330.06（16:01:38） | 53.18（15:53:39） | 0.94（15:52:33） |
| `/local_costmap/published_footprint` | 50 | 113/115 | 5.00 | 533.28（16:01:38） | 0.05（15:52:49） | 0.02（15:52:44） |
| `/odom` | 17636 | 78/115 | 99.99 | 329.35（16:01:38） | 51.37（15:53:39） | 0.00（15:52:28） |
| `/odom_incremental` | 17644 | 78/115 | 99.99 | 329.35（16:01:38） | 51.37（15:53:39） | 0.00（15:52:28） |
| `/rslidar_Pointcloud2` | 5240 | 0/115 | 9.39 | 0.26（15:58:29） | 0.80（15:53:19） | 0.15（15:53:39） |
| `/tf` | 19510 | 75/115 | 109.99 | 328.49（16:01:38） | 47.10（15:53:34） | 0.00（15:52:18） |
| `map->odom` | 1874 | 75/115 | 10.00 | 328.49（16:01:38） | 47.10（15:53:34） | 0.00（15:52:18） |
| `odom->base_link` | 17636 | 78/115 | 99.99 | 329.35（16:01:38） | 51.37（15:53:39） | 0.00（15:53:39） |

## LIO correction 延迟

- `/lio_sam/correction_event` 共 585 条事件，拒绝 8 条，`arrival_delay_sec` 有效值 585 条，中位数 / P95 / 最大值为 0.35 / 0.54 / 0.94 s。
  拒绝原因为 scan-to-map skipped; corner_features=980; surface_features=7474; selected_features=0; iterations=0; correction_translation=0; correction_rotation=0; translation_limit=0.3; rotation_limit=0.0872665 × 1，scan-to-map correction rejected; corner_features=965; surface_features=7983; selected_features=4097; iterations=4; correction_translation=0.602714; correction_rotation=0.00133133; translation_limit=0.3; rotation_limit=0.0872665 × 1，scan-to-map correction rejected; corner_features=954; surface_features=8025; selected_features=6398; iterations=5; correction_translation=0.555312; correction_rotation=0.00133065; translation_limit=0.3; rotation_limit=0.0872665 × 1，scan-to-map correction rejected; corner_features=945; surface_features=7986; selected_features=6413; iterations=5; correction_translation=0.589639; correction_rotation=0.000926859; translation_limit=0.3; rotation_limit=0.0872665 × 1，scan-to-map correction rejected; corner_features=944; surface_features=8037; selected_features=6433; iterations=6; correction_translation=0.607159; correction_rotation=0.00131353; translation_limit=0.3; rotation_limit=0.0872665 × 1。
  超过 0.5 s 共 43 条，首末时间为 15:52:26 至 15:56:03。峰值为 0.94（15:52:32） s。

| 30 s 分箱起点 | 事件数 | P95 (s) | 最大值 (s) | >0.5 s | CPU 峰值 (%) | 1 分钟 load 峰值 |
|---|---:|---:|---:|---:|---:|---:|
| 15:52:00 | 30 | 0.55 | 0.73 | 3 | 40.91 | 3.64 |
| 15:52:30 | 15 | 0.93 | 0.94 | 7 | 16.73 | 3.77 |
| 15:53:30 | 102 | 0.54 | 0.75 | 10 | 36.05 | 5.52 |
| 15:54:00 | 94 | 0.46 | 0.55 | 2 | 14.61 | 4.44 |
| 15:54:30 | 92 | 0.46 | 0.55 | 4 | 14.49 | 4.44 |
| 15:55:00 | 122 | 0.46 | 0.55 | 5 | 15.14 | 3.44 |
| 15:55:30 | 100 | 0.55 | 0.65 | 10 | 15.06 | 2.81 |
| 15:56:00 | 30 | 0.50 | 0.54 | 2 | 14.49 | 2.73 |

- `/lio_sam/map_odom_correction` 共 466 条事件，拒绝 0 条，`arrival_delay_sec` 有效值 0 条，中位数 / P95 / 最大值为 — / — / — s。
- `/lio_sam/mapping/correction_event` 共 575 条事件，拒绝 7 条，`arrival_delay_sec` 有效值 575 条，中位数 / P95 / 最大值为 0.35 / 0.54 / 0.94 s。
  拒绝原因为 scan-to-map skipped; corner_features=980; surface_features=7474; selected_features=0; iterations=0; correction_translation=0; correction_rotation=0; translation_limit=0.3; rotation_limit=0.0872665 × 1，scan-to-map correction rejected; corner_features=965; surface_features=7983; selected_features=4097; iterations=4; correction_translation=0.602714; correction_rotation=0.00133133; translation_limit=0.3; rotation_limit=0.0872665 × 1，scan-to-map correction rejected; corner_features=954; surface_features=8025; selected_features=6398; iterations=5; correction_translation=0.555312; correction_rotation=0.00133065; translation_limit=0.3; rotation_limit=0.0872665 × 1，scan-to-map correction rejected; corner_features=945; surface_features=7986; selected_features=6413; iterations=5; correction_translation=0.589639; correction_rotation=0.000926859; translation_limit=0.3; rotation_limit=0.0872665 × 1，scan-to-map correction rejected; corner_features=944; surface_features=8037; selected_features=6433; iterations=6; correction_translation=0.607159; correction_rotation=0.00131353; translation_limit=0.3; rotation_limit=0.0872665 × 1。
  超过 0.5 s 共 41 条，首末时间为 15:52:26 至 15:56:03。峰值为 0.94（15:52:32） s。

| 30 s 分箱起点 | 事件数 | P95 (s) | 最大值 (s) | >0.5 s | CPU 峰值 (%) | 1 分钟 load 峰值 |
|---|---:|---:|---:|---:|---:|---:|
| 15:52:00 | 29 | 0.55 | 0.73 | 3 | 40.91 | 3.64 |
| 15:52:30 | 15 | 0.93 | 0.94 | 7 | 16.73 | 3.77 |
| 15:53:30 | 93 | 0.54 | 0.74 | 8 | 36.05 | 5.52 |
| 15:54:00 | 94 | 0.45 | 0.54 | 2 | 14.61 | 4.44 |
| 15:54:30 | 92 | 0.46 | 0.55 | 4 | 14.49 | 4.44 |
| 15:55:00 | 122 | 0.46 | 0.55 | 5 | 15.14 | 3.44 |
| 15:55:30 | 100 | 0.55 | 0.65 | 10 | 15.06 | 2.81 |
| 15:56:00 | 30 | 0.50 | 0.54 | 2 | 14.49 | 2.73 |


## map→odom 连续性

共计算 1873 个连续性样本，监控写入 1 条触发阈值的单步事件。

| 窗口指标 | 最大值及时间 |
|---|---:|
| `flagged` | 1.00（15:53:34） |
| `max_interval_sec` | 47.10（15:53:34） |
| `max_translation_m` | 0.40（15:53:34） |
| `max_xy_m` | 0.40（15:53:34） |
| `max_yaw_deg` | 1.43（15:53:34） |
| `samples` | 51.00（15:52:28） |
| 异常事件 `translation_m` 绝对值 | 0.40（15:53:33） |
| 异常事件 `xy_m` 绝对值 | 0.40（15:53:33） |
| 异常事件 `yaw_deg` 绝对值 | 1.43（15:53:33） |
| 异常事件 `interval_sec` 绝对值 | 47.10（15:53:33） |

## Nav2 控制循环、costmap 与健康检查日志

- `lio_warning` 共 67 条，时间 15:52:19 至 15:56:02。
  - lio_sam_imuPreintegration × 29，TFUSION_TARGET_QUARANTINED stable_samples=1/3; holding map->odom
  - lio_sam_imuPreintegration × 3，TFUSION_TARGET_QUARANTINED age=0.538 s; holding map->odom
  - lio_sam_imuPreintegration × 3，TFUSION_TARGET_QUARANTINED age=0.548 s; holding map->odom
- `health` 共 15 条，时间 15:52:16 至 15:56:10。
  - navigation_manager × 2，本轮定位结果与 map -> odom TF 连续一致，TF 已就绪
  - process_manager × 2，未找到进程 navigation2
  - navigation_manager × 1，Navigation2关键节点和生命周期状态均已就绪
- `nav_warning` 共 10 条，时间 15:52:42 至 15:56:10。
  - navigation_manager × 2，其他导航栈事务仍在运行，保持清理门禁并延迟重试
  - controller_server × 1，Parameter controller_server.verbose not found
  - navigation_manager × 1，检测到导航栈故障: LIO_SCAN_TO_MAP_UNRELIABLE: consecutive_rejects=3; consecutive_degenerate=0
- `costmap` 共 3 条，时间 15:52:42 至 15:52:44。
  - local_costmap.local_costmap × 3，    \|- [过滤告警] 收到 722 个雷达点，但没有点进入代价地图；请检查障碍层高度、量程与地图范围。

控制循环超期日志经过节流，表中计数为收到的日志数。Costmap 足迹话题频率反映对外发布，结合更新循环日志观察内部更新。
