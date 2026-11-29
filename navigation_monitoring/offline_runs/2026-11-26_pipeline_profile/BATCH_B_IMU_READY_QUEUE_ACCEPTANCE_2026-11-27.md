# 批次 B：IMU-ready 点云队列验收

日期：2026-11-27  
结论：**批次 B 队列功能子项通过；端到端导航综合验收不通过。**

批次 B 已消除固定两帧等待，正确使用有效点的最大相对时间作为扫描结束，
并在 IMU 覆盖整帧后立即处理。应用内队列在两次完整回放中均无静默丢帧，
点云和修正时延显著下降。但独立进程间的大 `CloudInfo` 仍大量丢失，后段
scan-to-map 长期失效，第二次复验最终触发 IMU 预积分致命保护。因此本批代码
可以保留，但尚不能作为“能够完整导航”的验收版本。

## 实施范围

1. 删除 `imageProjection` 原有固定两帧 `cloudQueue`。
2. 点云回调完成格式转换和有效点过滤后进入待处理队列。
3. 扫描结束时间改为所有有限、非负点时间的 `max(time)`，不再使用末点时间。
4. 点云到达、IMU 到达和 20 ms 定时器均会尝试排空队列。
5. 仅当 IMU 最早点不晚于扫描开始、最新点不早于扫描结束时处理。
6. 扫描年龄或等待时间超过 250 ms 时丢弃，并区分：
   `DROP_SCAN_TOO_OLD`、`DROP_IMU_EMPTY_TIMEOUT`、
   `DROP_IMU_START_TIMEOUT`、`DROP_IMU_END_TIMEOUT`。
7. 增加非单调扫描、队列溢出、转换失败、缺少 ring、空点云和覆盖竞争变化的
   分类诊断。
8. 增加 received/enqueued/processed/dropped 累计计数和分析脚本守恒检查。

未包含同进程组件化、车辆平移去畸变和发布隐藏计算修复。

## 修改位置

- `slam/src/LIO-SAM/src/imageProjection.cpp`
  - IMU-ready 队列、并发锁、定时排空、点云转换、最大点时间、分类丢弃和诊断。
- `slam/src/LIO-SAM/include/lio_sam/imu_ready_cloud_queue.hpp`
  - 可单测的 IMU 覆盖和超时决策函数。
- `slam/src/LIO-SAM/test/test_imu_ready_cloud_queue.cpp`
  - 最大点时间、完整覆盖、乱序等待、分类超时和旧帧丢弃测试。
- `slam/src/LIO-SAM/CMakeLists.txt`
  - 注册新测试。
- `slam/src/LIO-SAM/config/params_rslidar.yaml`
  - `imuReadyScanMaxAgeMs: 250.0`、`imuReadyScanMaxQueueSize: 20`。
- `navigation_monitoring/offline_runs/2026-11-26_pipeline_profile/`
  - 回放脚本参数和自动分析指标。

## 验证环境

- 输入：2026-11-26 第二轮 255.8 秒录包；
- 输入消息：1399 帧点云、25346 条 IMU；
- 回放：1.0 倍速、`mappingProcessInterval=0.05 s`；
- 节点：LIO-SAM 四个独立进程和静态雷达 TF；
- 未启动 Nav2、车辆驱动、ECU、ProcessManager 或控制发布器；
- 首轮：`runs/batch_b_imu_ready250_rate10_r2/`；
- 复验：`runs/batch_b_imu_ready250_rate10_r3/`；
- 对照：`runs/batch_a_budget75_iter12_stall2_rate10/`。

## 静态与单元验证

| 项目 | 结果 | 判定 |
|---|---:|---|
| `lio_sam` 构建 | 成功 | 通过 |
| 功能测试 | 4 套，46/46 | 通过 |
| IMU-ready 专项测试 | 5/5 | 通过 |
| Python 分析脚本编译 | 成功 | 通过 |
| 相关差异空白检查 | 无错误 | 通过 |

全包 `ament_lint_auto` 仍有仓库既有版权、格式、KITTI Python 脚本等失败，
这些不是本批新增的功能回归，未在本批扩大范围清理。

## 扫描结束时间核验

对输入 bag 的 1399 帧、每帧 57600 点直接解析：

| 指标 | 结果 |
|---|---:|
| `max(valid time)` 中位数 | 100.128 ms |
| P95 / P99 | 100.423 / 100.624 ms |
| 最大扫描时长 | 102.058 ms |
| `max(time)` 大于末点时间的帧 | 16 帧 |
| 最大 `max(time)-last(time)` | 0.106 ms |
| 非法点时间 | 103317 / 80582400，约 0.128% |

这说明当前数据总体按时间排序，但确实存在末点并非真正扫描终点的帧。改用
`max(valid time)` 是正确性修复；在本数据上修正量较小，不是后段长期失配的
主要原因。

## 队列验收

最终代码复验的应用内守恒：

`received 1163 = processed 1163 + dropped 0 + pending 0`

首轮回放同样满足：

`enqueued 1168 = processed 1168 + dropped 0 + pending 0`

| 项目 | 标准 | 复验结果 | 判定 |
|---|---:|---:|---|
| 固定两帧缓存 | 完全删除 | 已删除 | 通过 |
| 扫描结束 | 使用 `max(valid time)` | 1163 帧均使用最大有效时间 | 通过 |
| IMU 覆盖门 | 覆盖整帧才处理 | 1163 帧均通过覆盖门 | 通过 |
| 应用内静默丢帧 | 0 | 0 | 通过 |
| 处理时扫描年龄 | 最大不超过 250 ms | 最大 142.84 ms | 通过 |
| 队列等待 | 最大不超过 250 ms | 最大 131.06 ms | 通过 |
| 旧帧分类丢弃 | 可区分原因 | 单测覆盖；本录包未触发 | 通过 |
| 播放器 | 正常读完整包 | 退出码 0 | 通过 |

本录包在点云进入回调后没有出现大于 250 ms 的旧帧，因此运行时丢弃数为 0。
超时分支由专项单测覆盖，不能把“本次未触发”误写成“分支未实现”。

## 时延对照

以下批次 B 使用最终代码复验，批次 A 为同一输入和回放倍率：

| 指标 | 批次 A | 批次 B | 变化 |
|---|---:|---:|---:|
| image 头时延中位数 | 422.92 ms | 118.03 ms | -72.1% |
| image 头时延 P95 | 1027.59 ms | 168.11 ms | -83.6% |
| image 头时延最大值 | 1920.20 ms | 252.66 ms | -86.8% |
| feature 头时延中位数 | 433.93 ms | 128.73 ms | -70.3% |
| map 头时延中位数 | 475.79 ms | 163.32 ms | -65.7% |
| correction 年龄中位数 | 476.24 ms | 163.34 ms | -65.7% |
| correction 年龄 P95 | 1099.53 ms | 228.33 ms | -79.2% |
| correction 超过 0.5 s | 251 | 0 | 清零 |

固定两帧缓存不是必要的“安全缓冲”。IMU-ready 条件本身已提供正确的等待门，
移除固定缓存后既没有破坏应用内守恒，也显著降低了时延。

## 端到端阻断项

### 1. 跨进程大消息丢帧

最终复验计数：

| 阶段 | 帧数 | 相对上一阶段保留率 |
|---|---:|---:|
| 输入 bag 点云 | 1399 | 100% |
| imageProjection 收到并处理 | 1163 | 83.1% |
| featureExtraction 收到 | 502 | 43.2% |
| mapOptimization 处理 | 351 | 69.9% |

imageProjection 到 featureExtraction 没有业务节流，却丢失 661/1163 帧。
`CloudInfo` 同时携带 deskew 点云和索引数组，当前仍用 depth=1、Best-Effort 的
DDS 跨进程传输。首轮 feature 收到 594 帧，复验仅 502 帧，说明结果还明显受
调度和序列化抖动影响。mapOptimization 的计数还包含 0.05 s 业务节流，不能
把该段差值全部归因于 DDS。

### 2. 后段 scan-to-map 长期失效

最终复验 scan 状态：

- `BOOTSTRAP`: 1；
- `CONVERGED`: 236，其中接受 231、修正门限拒绝 5；
- `NO_IMPROVEMENT`: 30；
- `TIMEOUT`: 6；
- `MAX_ITERATIONS`: 5；
- `INSUFFICIENT`: 73；
- 非 `CONVERGED` 非法接受：0。

最长连续拒绝段 91.50 秒；首轮为 115.80 秒。队列修复使修正更快到达，但
没有恢复后段有效匹配。

### 3. 导航连续性和进程稳定失败

- 首轮：1 次 scan-to-map 不可靠故障，1 次里程计连续性故障；四节点存活。
- 复验：同样产生 2 个定位故障。
- 复验在 correction epoch 332 后，IMU 预积分速度状态达到 30.1205 m/s，触发
  `validate_optimized_state` 致命保护并退出。其余三个 LIO 节点存活到结束。

因此不能仅凭时延下降把批次 B 判为完整通过。对生产导航而言，定位故障、
90 秒以上 prediction-only 和预积分进程退出任一项都属于阻断条件。

## 验收结论与下一步

1. **保留批次 B 代码。** 固定两帧缓存确实不必要，IMU-ready 队列逻辑、
   250 ms 上限、最大点时间和分类诊断均达到本批目标。
2. **不放宽 scan-to-map 接受门限。** 当前状态机正确拒绝了 `INSUFFICIENT` 等
   无效匹配；放宽只会把输入缺帧造成的坏匹配写入因子图。
3. **整段导航暂不验收。** 批次 B 只解决了 imageProjection 内部时序，没有
   解决大 `CloudInfo` 跨进程传输和后段预积分发散。
4. **下一批优先执行同进程组件化。** 先消除 imageProjection 到
   featureExtraction 的跨 DDS 大消息丢失，再用相同录包复验帧守恒、长期拒绝
   和预积分致命退出。组件化完成前继续调 scan 门限或缓存长度缺乏有效依据。
