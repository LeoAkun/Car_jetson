# 基础传感器启动、健康门禁与 RoboSense 点云稳定性记录

- 问题编号：`SENSOR-001`。
- 状态：**仅建档，等待用户后续指令；未开始修复或复测。**
- 现场日期：2026-12-02。本文时间均为现场工控机 UTC+8（Asia/Shanghai）。
- 来源：用户提供的现场检查交接记录，来源聊天 ID 为 `01a2315a-74e2-70c1-9a8e-cde8beb02e63`。
- 本次操作范围：整理本文及项目问题索引；不修改代码、运行配置，不启动或重启服务，不清理用户进程。本文没有重新核验现场运行状态或原始日志。

## 1. 启动门禁波动与安全回滚

| 时间（UTC+8） | 现场记录 |
| --- | --- |
| 12:21:01 附近 | `/sensors_ready` 短暂为 `true`，ProcessManager 开始启动 `re_localization`；约 0.40 秒后收到 `false`，持续健康检查回滚进程。 |
| 12:21:13 附近 | 同类短暂就绪触发启动；约 0.89 秒后收到 `false` 并回滚。 |
| 12:21:52 | 启动入口直接检测到 `false`，拒绝启动。 |
| 12:21:59 附近 | 同类短暂就绪触发启动；约 0.91 秒后收到 `false` 并回滚。 |
| 12:24 至 12:26 | 发生整机重启。 |
| 12:28 | 重启后依次完成 `re_localization`、`nav2_init_pose`、LIO-SAM 和 Navigation2 的完整启动。 |

已确认：当前导航启动门禁只检查一次就绪状态，缺少启动前连续稳定观察窗口，容易在短暂 `true` 后反复拉起进程。启动和运行期间的持续健康检查及安全回滚有效。

完整启动成功发生在整机重启之后，不能解释为原故障在未重启条件下自然恢复。现有 ProcessManager 日志只能证明监视器主动发布了 `false`，不是 `/sensors_ready` 心跳超时；具体失效输入尚不能严格确认。

## 2. 重启后的最终点云更新间隔

重启后约 20 分钟的轻量包中，最终点云 `/rslidar_Pointcloud2` 的捕获统计如下。频率和间隔均指记录端捕获结果，不据此直接定位丢包层级。

| 指标 | 数值 |
| --- | --- |
| 最终点云帧数 | 11261 帧 |
| 捕获平均频率 | 约 9.009 Hz |
| 最大接收间隔 | 1.704472 秒 |
| 其他较大间隔 | 0.902628、0.710810、0.689101、0.608861 秒 |
| IMU 最大间隔 | 约 0.015 秒 |
| 融合扫描最大间隔 | 约 0.039 秒 |
| `vehicle_status` 最大间隔 | 约 0.031 秒 |
| 最终点云每帧大小 | 约 1.21 MiB |
| 当前 `sensor_data_timeout_sec` | 1.0 秒 |

按当前 1.0 秒门限，1.704 秒的最终点云更新中断会真实触发 `false`，不应通过抬高超时掩盖。健康监视器检查数据结构、时间戳和持续更新，**不检查障碍点数量**。

## 3. 独立关联事件：12:51:48 LIO 匹配失败

12:51:48 导航退出的直接原因是 `LIO_SCAN_TO_MAP_UNRELIABLE`：连续 5 次匹配拒绝，`prediction_only` 约 0.699 秒。该次退出不是 ProcessManager 的 `/sensors_ready` 故障。

1.704 秒的点云记录间隔发生在该次故障清理开始附近。时序邻近不足以证明点云间隔是 LIO 故障根因，须单独分析；不要把此事件混入传感器启动门禁修复或当作其验收依据。

## 4. 底层 UDP 与 DDS 的现场只读检查结果

| 检查项 | 现场记录 |
| --- | --- |
| 传感器物理网卡 | 统计未见 RX error/drop |
| Linux `UdpRcvbufErrors` | 累计 869960 |
| `net.core.rmem_max` | 212992 字节 |
| `net.core.rmem_default` | 212992 字节 |
| RoboSense 驱动 socket 实际接收缓冲 | 日志显示 212992 字节 |
| FastDDS 相关 UDP socket | 有大量 drop 计数 |
| 项目 `nav2/fastdds.xml` | 配置 16 MiB 缓冲 |
| 现场 `car-sensors.service` | 当前没有加载上述 FastDDS 配置 |

这些是交接时的累计值和配置状态，不代表本次归档已重新检查。全局 `UdpRcvbufErrors` 累计计数不能独立证明 RoboSense 原始 UDP 丢包，也不能证明全是 DDS 大点云传输丢包。后续应分别采集原始雷达 6699/7788 端口与 DDS socket 的丢包增量，区分原始接收和 DDS 传输阶段。

## 5. 健康监视器开销与残留订阅

`sensor_health_monitor` Python 进程订阅完整 `PointCloud2`，现场 CPU 占用约为单个核心的 37% 至 47%，整机总 CPU 仍有余量。后续评估驱动或转换节点发布小型健康心跳的方案；若采用替代方案，应择一实施，避免同时保留两套健康判断方案。

现场存在残留测试节点 `/rslidar_raw_converted_probe`，自 12:27 起同时订阅 `/rslidar_points`、`/rslidar_Pointcloud2` 和 `/sensors_ready`。正式复测前须确认用途并清理；未经确认不得杀掉用户进程。本次归档未清理该节点。

## 6. 证据缺口

现有轻量包未录制：

- `/sensors_ready`。
- `/diagnostics`。
- 前、后原始扫描。
- filtered 融合扫描。

因此无法仅凭现有资料严格确认 12:21 导致就绪失效的具体输入。后续补录不能倒推还原当时未采集的数据。

本次交接未提供原始轻量包、ProcessManager 日志、驱动日志及 socket 统计快照的精确存档路径。后续分析时应补充证据路径、采集时间、启动批次及对应时间窗口，避免混用重启前后的数据。

## 7. 后续最小处理项（均未执行）

- [ ] 仅对导航“开始启动”增加连续约 3 秒的 ready 稳定观察，任何 `false` 都重置观察窗口；启动和运行期间继续保留现有立即回滚及故障处理，不抬高数据超时。
- [ ] `sensor_health_monitor` 仅在 ready 状态变化时记录一次日志：失效时包含具体失效话题和 age，恢复时也记录一次；不增加新的状态接口。
- [ ] 后续记录加入 `/sensors_ready` 和 `car_sensors/navigation_inputs` diagnostics；不重复录制原始大点云。
- [ ] 核对并部署统一的 Linux UDP/FastDDS 缓冲配置，分别采集 6699/7788 和 DDS socket 丢包增量。
- [ ] 评估完整点云订阅的 CPU 开销及小型健康心跳替代方案，最终只保留一套方案。
- [ ] 确认残留测试节点用途后再清理，随后开展至少 30 分钟的静态与导航负载复测，记录点云最大接收间隔、UDP 丢包增量、CPU 和内存。
- [ ] 另行分析 `LIO_SCAN_TO_MAP_UNRELIABLE`，独立保留证据和结论。

以上是待处理方向，不表示已授权现在执行。等待用户后续指令后再推进。

## 8. 相关主要文件

| 用途 | 路径 |
| --- | --- |
| 传感器健康监视器 | `/home/akun/workspace/Car_jetson/real_ws/src/launch_real/launch_real/sensor_health_monitor.py` |
| 导航启动及进程健康管理 | `/home/akun/workspace/Car_jetson/multi_map_navigation/src/multi_map_navigation/multi_map_navigation/process_manager.py` |
| 导航配置 | `/home/akun/workspace/Car_jetson/multi_map_navigation/src/multi_map_navigation/config/navigation_config.yaml` |
| 现场运行的传感器服务 | `/etc/systemd/system/car-sensors.service`（现场工控机） |
| FastDDS 缓冲配置 | `/home/akun/workspace/Car_jetson/nav2/fastdds.xml` |

## 9. 处理记录

| 日期（UTC+8） | 操作 | 状态 |
| --- | --- | --- |
| 2026-12-02 | 根据用户交接建立独立问题档案，并在 `KNOWN_ISSUES.md` 添加入口；未修改代码或运行配置，未重启服务，未清理进程。 | 已建档，待用户指令 |
| 2026-12-04 | 只读复核当天多次 sensor readiness 失败、下午 Nav2 相关修改和当前空闲态健康情况。 | [复核报告](../2026-12-04_sensor_health_audit/README.md)；传感器判定和 UDP/FastDDS 配置问题仍在，负载复测未通过 |
