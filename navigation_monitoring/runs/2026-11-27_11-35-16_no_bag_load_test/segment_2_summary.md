# 实车无录包负载测试

本轮无原始 rosbag，无法完整离线回放，不能替代实车安全验收。

## 采集区间与落盘核对

采集时间为 2026-11-27 11:50:15 至 2026-11-27 12:22:41（北京时间），最长记录跨度 1946.6 s。

- `system.jsonl` 解析出 975 条记录，启动标记存在，末行停止标记存在，读取或解析错误 0 条。
- `ros.jsonl` 解析出 6227 条记录，启动标记存在，末行停止标记存在，读取或解析错误 0 条。

## 系统负载

系统样本 973 个。

| 指标 | 中位数 / P95 / 最大值 | 峰值或最低值时间 |
|---|---:|---:|
| CPU 使用率 (%) | 8.63 / 19.28 / 37.08 | 37.08（11:52:17） |
| 可用内存 (MiB) | 29351.50 / 29511.29 / 29735.95 | 25369.49（12:09:35） |
| 1 分钟 load | 2.36 / 3.98 / 4.62 | 4.62（12:19:49） |
| 5 分钟 load | 2.31 / 2.92 / 3.03 | 3.03（12:04:55） |
| 15 分钟 load | 1.78 / 2.19 / 2.24 | 2.24（12:19:49） |

- 温度峰值（°C）acpitz 27.8，x86_pkg_temp 50.0。
- PSI `avg10` 峰值（%）cpu/full 0.00%，cpu/some 4.35%，io/full 1.44%，io/some 1.81%，memory/full 0.00%，memory/some 0.00%。

### 进程 CPU

按观测期间的平均 CPU 排序，每组最多列 4 项。100% 为一颗逻辑 CPU。

| 组 | 名称 | PID | TID | 平均 (%) | 峰值 (%) | 样本数 |
|---|---|---:|---:|---:|---:|---:|
| liosam | lio_sam_mapOpti | 6857 | — | 94.90 | 290.49 | 77 |
| navigation_manager | navigation_mana | 7787 | — | 44.21 | 56.47 | 420 |
| navigation_manager | navigation_mana | 5487 | — | 42.66 | 56.00 | 235 |
| navigation_manager | navigation_mana | 6719 | — | 41.54 | 61.50 | 290 |
| liosam | lio_sam_mapOpti | 5782 | — | 35.94 | 69.50 | 78 |
| liosam | lio_sam_mapOpti | 7925 | — | 35.48 | 68.99 | 76 |
| liosam | lio_sam_mapOpti | 7175 | — | 34.02 | 66.00 | 78 |
| nav2 | component_conta | 5948 | — | 26.06 | 203.49 | 74 |
| nav2 | component_conta | 8091 | — | 25.86 | 212.99 | 74 |
| monitor | python3 | 5627 | — | 25.34 | 38.99 | 972 |
| nav2 | component_conta | 7023 | — | 24.49 | 203.99 | 75 |
| nav2 | component_conta | 7338 | — | 23.80 | 202.99 | 74 |
| map_odom_authority | map_odom_author | 6709 | — | 18.63 | 29.50 | 290 |
| map_odom_authority | map_odom_author | 5477 | — | 18.49 | 31.00 | 235 |
| map_odom_authority | map_odom_author | 7777 | — | 17.01 | 31.50 | 420 |
| process_manager | process_manager | 6711 | — | 6.34 | 25.98 | 290 |
| process_manager | process_manager | 5479 | — | 4.58 | 27.00 | 235 |
| process_manager | process_manager | 7779 | — | 2.47 | 27.00 | 420 |

### 线程 CPU

按观测期间的平均 CPU 排序，每组最多列 4 项。100% 为一颗逻辑 CPU。

| 组 | 名称 | PID | TID | 平均 (%) | 峰值 (%) | 样本数 |
|---|---|---:|---:|---:|---:|---:|
| navigation_manager | navigation_mana | 7787 | 7787 | 35.48 | 41.50 | 420 |
| navigation_manager | navigation_mana | 5487 | 5487 | 32.70 | 42.00 | 235 |
| navigation_manager | navigation_mana | 6719 | 6719 | 30.27 | 42.50 | 290 |
| liosam | lio_sam_mapOpti | 6857 | 6857 | 24.43 | 73.50 | 77 |
| liosam | lio_sam_mapOpti | 6857 | 7004 | 23.37 | 72.00 | 76 |
| liosam | lio_sam_mapOpti | 6857 | 7006 | 23.34 | 72.50 | 76 |
| liosam | lio_sam_mapOpti | 6857 | 7005 | 23.30 | 72.50 | 76 |
| monitor | python3 | 5627 | 5627 | 22.27 | 33.50 | 972 |
| map_odom_authority | map_odom_author | 6709 | 6709 | 16.78 | 27.00 | 290 |
| map_odom_authority | map_odom_author | 5477 | 5477 | 16.63 | 27.50 | 235 |
| map_odom_authority | map_odom_author | 7777 | 7777 | 15.56 | 26.99 | 420 |
| nav2 | component_conta | 8091 | 8110 | 9.65 | 100.50 | 72 |
| nav2 | component_conta | 7023 | 7041 | 8.81 | 100.49 | 73 |
| nav2 | component_conta | 5948 | 5966 | 8.65 | 100.50 | 72 |
| nav2 | component_conta | 7338 | 7356 | 8.62 | 100.50 | 73 |
| process_manager | process_manager | 5479 | 5569 | 2.22 | 12.00 | 235 |
| process_manager | process_manager | 6711 | 7072 | 2.05 | 17.00 | 260 |
| navigation_manager | navigation_mana | 5487 | 5774 | 2.03 | 5.50 | 171 |
| process_manager | process_manager | 6711 | 7007 | 1.90 | 13.00 | 269 |
| monitor | python3 | 5627 | 5634 | 1.79 | 3.50 | 972 |
| process_manager | process_manager | 7779 | 8073 | 1.25 | 17.50 | 396 |
| map_odom_authority | map_odom_author | 6709 | 6760 | 1.14 | 2.00 | 290 |
| monitor | python3 | 5627 | 5638 | 0.75 | 3.00 | 972 |
| monitor | python3 | 5627 | 5631 | 0.19 | 6.50 | 972 |

## 定位话题频率与新鲜度

接收年龄为窗口结束时距最后回调的时间。Header 年龄采用消息时间戳，表中的 P95 最大值是各窗口 P95 的最大值。典型频率取收到消息窗口的中位数。

| 话题或 TF 边 | 接收数 | 零接收窗口 | 典型频率 (Hz) | 接收年龄最大值 (s) | 接收间隔最大值 (s) | Header 年龄 P95 最大值 (s) |
|---|---:|---:|---:|---:|---:|---:|
| `/global_costmap/published_footprint` | 0 | 390/390 | — | — | — | — |
| `/imu` | 194609 | 0/390 | 100.00 | 0.03（11:52:25） | 0.34（11:52:30） | 0.00（12:07:25） |
| `/laser/scan_merge_laser` | 57739 | 0/390 | 29.60 | 0.04（12:22:16） | 0.37（12:09:06） | 0.07（12:09:06） |
| `/lio_sam/correction_event` | 2031 | 263/390 | 3.20 | 641.00（12:22:41） | 258.09（12:09:31） | 2.90（12:00:20） |
| `/lio_sam/map_odom_correction` | 1362 | 274/390 | 2.40 | 641.00（12:22:41） | 259.39（12:09:31） | 0.49（12:00:40） |
| `/lio_sam/map_odom_status` | 18985 | 8/390 | 10.00 | 26.69（12:08:36） | 30.23（12:08:41） | — |
| `/lio_sam/mapping/correction_event` | 2030 | 263/390 | 3.20 | 641.00（12:22:41） | 258.09（12:09:31） | 2.90（12:00:20） |
| `/local_costmap/published_footprint` | 0 | 390/390 | — | — | — | — |
| `/odom` | 62240 | 263/390 | 99.99 | 640.99（12:22:41） | 258.41（12:09:31） | 0.00（12:04:45） |
| `/odom_incremental` | 62269 | 263/390 | 99.99 | 640.99（12:22:41） | 258.41（12:09:31） | 0.00（12:04:45） |
| `/rslidar_Pointcloud2` | 17423 | 0/390 | 9.20 | 0.37（11:52:00） | 1.10（12:02:50） | 0.35（12:09:06） |
| `/tf` | 68664 | 257/390 | 109.99 | 639.97（12:22:41） | 254.33（12:09:26） | 0.00（12:02:30） |
| `map->odom` | 6424 | 257/390 | 10.00 | 639.97（12:22:41） | 254.33（12:09:26） | 0.01（11:54:25） |
| `odom->base_link` | 62240 | 263/390 | 99.99 | 640.99（12:22:41） | 258.41（12:09:31） | 0.00（12:04:45） |

## LIO correction 延迟

- `/lio_sam/correction_event` 共 2031 条事件，拒绝 473 条，`arrival_delay_sec` 有效值 2031 条，中位数 / P95 / 最大值为 0.36 / 0.61 / 2.90 s。
  拒绝原因为 loop rejected: repeated equivalent history constraint; current_key=24; previous_key=0; last_current_key=19; minimum_key_separation=25 × 3，loop rejected: repeated equivalent history constraint; current_key=20; previous_key=0; last_current_key=19; minimum_key_separation=25 × 2，loop rejected: repeated equivalent history constraint; current_key=21; previous_key=0; last_current_key=19; minimum_key_separation=25 × 2，loop rejected: repeated equivalent history constraint; current_key=22; previous_key=0; last_current_key=19; minimum_key_separation=25 × 2，loop rejected: repeated equivalent history constraint; current_key=23; previous_key=0; last_current_key=19; minimum_key_separation=25 × 2。
  超过 0.5 s 共 291 条，首末时间为 11:52:28 至 12:11:58。峰值为 2.90（12:00:19） s。

| 30 s 分箱起点 | 事件数 | P95 (s) | 最大值 (s) | >0.5 s | CPU 峰值 (%) | 1 分钟 load 峰值 |
|---|---:|---:|---:|---:|---:|---:|
| 11:52:00 | 7 | 0.52 | 0.54 | 1 | 37.08 | 2.70 |
| 11:52:30 | 62 | 0.83 | 1.04 | 13 | 26.22 | 4.05 |
| 11:53:00 | 98 | 0.55 | 0.85 | 14 | 15.53 | 4.14 |
| 11:53:30 | 104 | 0.54 | 0.56 | 7 | 16.46 | 4.13 |
| 11:54:00 | 121 | 0.55 | 0.65 | 10 | 16.36 | 3.77 |
| 11:54:30 | 117 | 0.46 | 0.65 | 4 | 16.02 | 3.37 |
| 11:55:00 | 17 | 0.59 | 0.74 | 3 | 18.53 | 3.37 |
| 11:59:00 | 41 | 1.43 | 1.54 | 16 | 35.47 | 1.76 |
| 11:59:30 | 113 | 0.63 | 0.74 | 38 | 21.96 | 2.33 |
| 12:00:00 | 105 | 1.90 | 2.90 | 39 | 17.50 | 2.26 |
| 12:00:30 | 91 | 0.65 | 0.69 | 21 | 19.71 | 2.48 |
| 12:01:00 | 102 | 0.58 | 0.76 | 34 | 20.81 | 3.73 |
| 12:01:30 | 49 | 0.60 | 0.71 | 12 | 23.64 | 3.70 |
| 12:02:30 | 66 | 0.73 | 1.03 | 13 | 29.98 | 3.74 |
| 12:03:00 | 106 | 0.54 | 0.66 | 9 | 15.31 | 3.75 |
| 12:03:30 | 110 | 0.60 | 0.75 | 13 | 15.86 | 4.39 |
| 12:04:00 | 88 | 0.64 | 0.75 | 9 | 16.43 | 4.02 |
| 12:04:30 | 86 | 0.63 | 0.75 | 8 | 16.01 | 4.41 |
| 12:05:00 | 39 | 0.45 | 0.46 | 0 | 17.65 | 4.03 |
| 12:09:00 | 17 | 0.61 | 0.84 | 2 | 35.73 | 3.17 |
| 12:09:30 | 87 | 0.73 | 0.75 | 7 | 29.24 | 3.38 |
| 12:10:00 | 103 | 0.46 | 0.55 | 4 | 16.01 | 3.58 |
| 12:10:30 | 95 | 0.45 | 0.54 | 1 | 16.15 | 3.21 |
| 12:11:00 | 95 | 0.45 | 0.55 | 2 | 15.90 | 4.24 |
| 12:11:30 | 108 | 0.55 | 0.75 | 11 | 17.60 | 4.24 |
| 12:12:00 | 4 | 0.42 | 0.44 | 0 | 13.66 | 3.49 |

- `/lio_sam/map_odom_correction` 共 1362 条事件，拒绝 0 条，`arrival_delay_sec` 有效值 0 条，中位数 / P95 / 最大值为 — / — / — s。
- `/lio_sam/mapping/correction_event` 共 2030 条事件，拒绝 473 条，`arrival_delay_sec` 有效值 2030 条，中位数 / P95 / 最大值为 0.36 / 0.61 / 2.90 s。
  拒绝原因为 loop rejected: repeated equivalent history constraint; current_key=24; previous_key=0; last_current_key=19; minimum_key_separation=25 × 3，loop rejected: repeated equivalent history constraint; current_key=20; previous_key=0; last_current_key=19; minimum_key_separation=25 × 2，loop rejected: repeated equivalent history constraint; current_key=21; previous_key=0; last_current_key=19; minimum_key_separation=25 × 2，loop rejected: repeated equivalent history constraint; current_key=22; previous_key=0; last_current_key=19; minimum_key_separation=25 × 2，loop rejected: repeated equivalent history constraint; current_key=23; previous_key=0; last_current_key=19; minimum_key_separation=25 × 2。
  超过 0.5 s 共 284 条，首末时间为 11:52:28 至 12:11:58。峰值为 2.90（12:00:19） s。

| 30 s 分箱起点 | 事件数 | P95 (s) | 最大值 (s) | >0.5 s | CPU 峰值 (%) | 1 分钟 load 峰值 |
|---|---:|---:|---:|---:|---:|---:|
| 11:52:00 | 6 | 0.52 | 0.54 | 1 | 37.08 | 2.70 |
| 11:52:30 | 62 | 0.82 | 1.03 | 13 | 26.22 | 4.05 |
| 11:53:00 | 98 | 0.55 | 0.85 | 14 | 15.53 | 4.14 |
| 11:53:30 | 104 | 0.54 | 0.56 | 7 | 16.46 | 4.13 |
| 11:54:00 | 121 | 0.55 | 0.65 | 10 | 16.36 | 3.77 |
| 11:54:30 | 117 | 0.46 | 0.65 | 4 | 16.02 | 3.37 |
| 11:55:00 | 17 | 0.59 | 0.74 | 3 | 18.53 | 3.37 |
| 11:59:00 | 41 | 1.43 | 1.54 | 16 | 35.47 | 1.76 |
| 11:59:30 | 113 | 0.63 | 0.74 | 35 | 21.96 | 2.33 |
| 12:00:00 | 105 | 1.90 | 2.90 | 38 | 17.50 | 2.26 |
| 12:00:30 | 91 | 0.65 | 0.69 | 21 | 19.71 | 2.48 |
| 12:01:00 | 102 | 0.58 | 0.76 | 33 | 20.81 | 3.73 |
| 12:01:30 | 49 | 0.59 | 0.71 | 10 | 23.64 | 3.70 |
| 12:02:30 | 66 | 0.73 | 1.03 | 13 | 29.98 | 3.74 |
| 12:03:00 | 106 | 0.54 | 0.65 | 9 | 15.31 | 3.75 |
| 12:03:30 | 110 | 0.60 | 0.75 | 13 | 15.86 | 4.39 |
| 12:04:00 | 88 | 0.64 | 0.75 | 9 | 16.43 | 4.02 |
| 12:04:30 | 86 | 0.63 | 0.75 | 8 | 16.01 | 4.41 |
| 12:05:00 | 39 | 0.45 | 0.46 | 0 | 17.65 | 4.03 |
| 12:09:00 | 17 | 0.61 | 0.84 | 2 | 35.73 | 3.17 |
| 12:09:30 | 87 | 0.73 | 0.75 | 7 | 29.24 | 3.38 |
| 12:10:00 | 103 | 0.46 | 0.55 | 4 | 16.01 | 3.58 |
| 12:10:30 | 95 | 0.45 | 0.54 | 1 | 16.15 | 3.21 |
| 12:11:00 | 95 | 0.45 | 0.55 | 2 | 15.90 | 4.24 |
| 12:11:30 | 108 | 0.55 | 0.75 | 11 | 17.60 | 4.24 |
| 12:12:00 | 4 | 0.42 | 0.44 | 0 | 13.66 | 3.49 |


## map→odom 连续性

共计算 6423 个连续性样本，监控写入 3 条触发阈值的单步事件。

| 窗口指标 | 最大值及时间 |
|---|---:|
| `flagged` | 1.00（11:59:05） |
| `max_interval_sec` | 254.33（12:09:26） |
| `max_translation_m` | 1.48（12:02:30） |
| `max_xy_m` | 1.48（12:02:30） |
| `max_yaw_deg` | 1.32（12:02:30） |
| `samples` | 51.00（11:52:30） |
| 异常事件 `translation_m` 绝对值 | 1.48（12:02:28） |
| 异常事件 `xy_m` 绝对值 | 1.48（12:02:28） |
| 异常事件 `yaw_deg` 绝对值 | 1.32（12:02:28） |
| 异常事件 `interval_sec` 绝对值 | 254.33（12:09:23） |

## Nav2 控制循环、costmap 与健康检查日志

- `lio_warning` 共 314 条，时间 11:52:27 至 12:11:58。
  - lio_sam_imuPreintegration × 124，TFUSION_TARGET_QUARANTINED stable_samples=1/3; holding map->odom
  - lio_sam_imuPreintegration × 8，TFUSION_TARGET_QUARANTINED age=0.550 s; holding map->odom
  - lio_sam_imuPreintegration × 8，TFUSION_TARGET_QUARANTINED stable_samples=2/3; holding map->odom
- `health` 共 62 条，时间 11:52:01 至 12:12:02。
  - process_manager × 10，未找到进程 navigation2
  - process_manager × 6，未找到进程 liosam
  - process_manager × 6，未找到进程 nav2_init_pose
- `nav_warning` 共 24 条，时间 11:55:02 至 12:12:02。
  - navigation_manager × 4，其他导航栈事务仍在运行，保持清理门禁并延迟重试
  - navigation_manager × 4，启动navigation2失败
  - navigation_manager × 4，导航堆栈启动事务失败: navigation2 startup failed

控制循环超期日志经过节流，表中计数为收到的日志数。Costmap 足迹话题频率反映对外发布，结合更新循环日志观察内部更新。
