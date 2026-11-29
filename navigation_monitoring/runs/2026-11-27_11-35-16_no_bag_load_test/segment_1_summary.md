# 实车无录包负载测试

本轮无原始 rosbag，无法完整离线回放，不能替代实车安全验收。

## 采集区间与落盘核对

采集时间为 2026-11-27 11:36:01 至 2026-11-27 11:44:42（北京时间），最长记录跨度 521.6 s。

- `system.jsonl` 解析出 261 条记录，启动标记存在，末行停止标记缺失，读取或解析错误 1 条。 第 262 行 Expecting value: line 1 column 1 (char 0)
- `ros.jsonl` 解析出 112 条记录，启动标记存在，末行停止标记缺失，读取或解析错误 1 条。 第 113 行 Expecting value: line 1 column 1 (char 0)

## 重启中断

主机更换了 boot ID。重启前最后保留的系统样本时间是 11:44:39.205，最后保留的 ROS 记录时间是 11:44:42.740。两份原始文件各保留一个全 NUL 的尾部，未写入正常停止标记；统计使用可解析记录。现有证据无法确定主机重启的原因。

map2 在 11:44:41.637 接受初始定位（fitness 0.007442），11:44:42.739 报告本次 `map→odom` TF 就绪，11:44:42.775 登记 LIO 启动进程组。紧接着创建的 LIO 日志文件为空，缺少 LIO 就绪、correction、连续 TF 数据和活跃 Nav2 的样本。详见 [现有节点日志摘录](node_log_evidence.txt)。

11:44:21 结束的窗口中，IMU、原始点云和融合激光的接收间隔峰值分别为 0.338、0.590、0.335 s。采集记录无法区分发布端、DDS 和观察者回调对间隔的贡献。后续 11:44:33 至 11:44:39 的主机 CPU 样本升到 34.00%–36.08%。

## 系统负载

系统样本 260 个。

| 指标 | 中位数 / P95 / 最大值 | 峰值或最低值时间 |
|---|---:|---:|
| CPU 使用率 (%) | 8.31 / 9.22 / 36.08 | 36.08（11:44:35） |
| 可用内存 (MiB) | 29469.26 / 29484.50 / 29496.82 | 26536.68（11:44:33） |
| 1 分钟 load | 1.70 / 4.14 / 5.07 | 5.07（11:40:57） |
| 5 分钟 load | 1.15 / 2.00 / 2.12 | 2.12（11:44:37） |
| 15 分钟 load | 0.54 / 1.01 / 1.14 | 1.14（11:44:37） |

- 温度峰值（°C）acpitz 27.8，x86_pkg_temp 44.0。
- PSI `avg10` 峰值（%）cpu/full 0.00%，cpu/some 0.98%，io/full 0.51%，io/some 0.51%，memory/full 0.00%，memory/some 0.00%。

### 进程 CPU

按观测期间的平均 CPU 排序，每组最多列 4 项。100% 为一颗逻辑 CPU。

| 组 | 名称 | PID | TID | 平均 (%) | 峰值 (%) | 样本数 |
|---|---|---:|---:|---:|---:|---:|
| navigation_manager | navigation_mana | 11697 | — | 43.06 | 50.00 | 259 |
| monitor | python3 | 11847 | — | 24.03 | 30.00 | 259 |
| map_odom_authority | map_odom_author | 11687 | — | 15.60 | 20.50 | 259 |
| process_manager | process_manager | 11689 | — | 0.65 | 8.50 | 259 |

### 线程 CPU

按观测期间的平均 CPU 排序，每组最多列 4 项。100% 为一颗逻辑 CPU。

| 组 | 名称 | PID | TID | 平均 (%) | 峰值 (%) | 样本数 |
|---|---|---:|---:|---:|---:|---:|
| navigation_manager | navigation_mana | 11697 | 11697 | 35.39 | 41.50 | 259 |
| monitor | python3 | 11847 | 11847 | 21.38 | 24.00 | 259 |
| map_odom_authority | map_odom_author | 11687 | 11687 | 14.20 | 16.00 | 259 |
| monitor | python3 | 11847 | 11855 | 1.56 | 2.50 | 259 |
| navigation_manager | navigation_mana | 11697 | 11777 | 1.53 | 3.00 | 259 |
| navigation_manager | navigation_mana | 11697 | 11778 | 1.53 | 3.00 | 259 |
| navigation_manager | navigation_mana | 11697 | 11776 | 1.53 | 3.00 | 259 |
| map_odom_authority | map_odom_author | 11687 | 11747 | 0.98 | 1.50 | 259 |
| monitor | python3 | 11847 | 11859 | 0.69 | 2.00 | 259 |
| process_manager | process_manager | 11689 | 12068 | 0.46 | 1.00 | 12 |
| map_odom_authority | map_odom_author | 11687 | 11717 | 0.17 | 3.00 | 259 |
| process_manager | process_manager | 11689 | 11689 | 0.15 | 1.00 | 259 |
| process_manager | process_manager | 11689 | 11705 | 0.13 | 1.00 | 259 |
| map_odom_authority | map_odom_author | 11687 | 11719 | 0.12 | 1.00 | 259 |
| monitor | python3 | 11847 | 11853 | 0.12 | 0.50 | 259 |
| process_manager | process_manager | 11689 | 11704 | 0.11 | 3.50 | 259 |

## 定位话题频率与新鲜度

接收年龄为窗口结束时距最后回调的时间。Header 年龄采用消息时间戳，表中的 P95 最大值是各窗口 P95 的最大值。典型频率取收到消息窗口的中位数。

| 话题或 TF 边 | 接收数 | 零接收窗口 | 典型频率 (Hz) | 接收年龄最大值 (s) | 接收间隔最大值 (s) | Header 年龄 P95 最大值 (s) |
|---|---:|---:|---:|---:|---:|---:|
| `/global_costmap/published_footprint` | 0 | 104/104 | — | — | — | — |
| `/imu` | 51810 | 0/104 | 100.00 | 0.01（11:42:16） | 0.34（11:44:21） | 0.01（11:42:56） |
| `/laser/scan_merge_laser` | 15381 | 0/104 | 29.74 | 0.04（11:44:06） | 0.34（11:44:21） | 0.08（11:44:21） |
| `/lio_sam/correction_event` | 0 | 104/104 | — | — | — | — |
| `/lio_sam/map_odom_correction` | 0 | 104/104 | — | — | — | — |
| `/lio_sam/map_odom_status` | 5198 | 0/104 | 9.99 | 0.10（11:38:16） | 0.40（11:36:06） | — |
| `/lio_sam/mapping/correction_event` | 0 | 104/104 | — | — | — | — |
| `/local_costmap/published_footprint` | 0 | 104/104 | — | — | — | — |
| `/odom` | 0 | 104/104 | — | — | — | — |
| `/odom_incremental` | 0 | 104/104 | — | — | — | — |
| `/rslidar_Pointcloud2` | 4934 | 0/104 | 9.60 | 0.27（11:39:41） | 0.59（11:44:21） | 0.12（11:38:16） |
| `/tf` | 0 | 104/104 | — | — | — | — |
| `map->odom` | 0 | 104/104 | — | — | — | — |
| `odom->base_link` | 0 | 104/104 | — | — | — | — |

## LIO correction 延迟

采集文件没有 correction 事件。

## map→odom 连续性

采集文件没有 `map→odom` 连续性样本。

## Nav2 控制循环、costmap 与健康检查日志

- `health` 共 4 条，时间 11:44:21 至 11:44:42。
  - pcl_localization × 1，Initial Map Published; registration target ready
  - process_manager × 1，重定位服务已激活且地图就绪: map=map2, session=721b20ad-7810-4a50-bf7f-9b3315738a95
  - navigation_manager × 1，等待本轮定位结果及 map -> odom TF 变换就绪...

控制循环超期日志经过节流，表中计数为收到的日志数。Costmap 足迹话题频率反映对外发布，结合更新循环日志观察内部更新。
