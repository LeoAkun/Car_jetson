# 2026-11-26 上游延迟定位测试（测试 1/2/3）

## 范围与安全边界

本次只使用 2026-11-26 上午第二轮原始录包的 `/imu`、`/rslidar_Pointcloud2`、`/vehicle_status` 和 `/tf_static`，在独立 `ROS_DOMAIN_ID`、`ROS_LOCALHOST_ONLY=1` 下运行 LIO-SAM 四个节点、离线静态 TF 和诊断录包器。没有启动 Nav2、驱动、ProcessManager、ECU、控制转换器，也没有发布 `/cmd_vel`、制动、驻车或 fault 命令。因此结果是上游定位链诊断，不是实车验收。

原始输入区间约 256 s，包含 IMU 25,346 条、雷达 1,399 条。原始包缺少可用的 `metadata.yaml`，且存在损坏尾 shard；提取脚本只读可用 shard，未修改源包。

## 测试 1：可重复离线回放

建立了可重复脚本和输入集：

- [extract_second_run_inputs.py](/home/akun/workspace/Car_jetson/navigation_monitoring/offline_runs/2026-11-26_pipeline_profile/extract_second_run_inputs.py)
- [run_profile_replay.sh](/home/akun/workspace/Car_jetson/navigation_monitoring/offline_runs/2026-11-26_pipeline_profile/run_profile_replay.sh)
- [analyze_profile.py](/home/akun/workspace/Car_jetson/navigation_monitoring/offline_runs/2026-11-26_pipeline_profile/analyze_profile.py)

0.5x 与 1.0x 回放均能启动并完成；1.0x 的默认两帧缓存基线在预积分、scan-to-map、TFusion 诊断链上完整走通 570–588 个修正事件。输入包本身的录制时间已经含有录包器排队：雷达 header 到录制时间中位数约 0.103 s，P95 约 0.114 s；雷达 header 间隔中位数约 0.100 s，但 P95 约 0.500 s、最大约 1.30 s。故不能把离线修正年龄直接等同于实车实时年龄。

## 测试 2：阶段与线程级采样

增加了默认关闭的 `/lio_sam/pipeline_timing` 分段事件，以及每秒一次的进程和逐线程 `/proc` 采样。采样包括 CPU tick、线程数、RSS、上下文切换、`schedstat` runtime/wait/timeslice。系统 `perf_event_paranoid=4`，无免密 sudo；`perf`、`ros2 trace/lttng`、`pidstat`、`bpftrace` 均无法使用，所以报告明确标记为 `/proc` 线程级证据，而非内核 perf trace。

1.0x 默认两帧缓存的完整计时结果（`instrumented_cache2_rate10`）：

| 环节 | 中位数 | P95 | 结论 |
|---|---:|---:|---|
| 修正年龄 | 0.531 s | 1.229 s | 年龄护栏会大量触发 |
| mapOptimization 回调 | 34.17 ms | 198.41 ms | 主要瓶颈 |
| 其中 surrounding map | 10.83 ms | 25.07 ms | 次要 |
| 其中 scan-to-map 优化 | 20.65 ms | 182.03 ms | 主要耗时来源 |
| map 发布→IMU 入队 | 0.130 ms | 0.257 ms | DDS/订阅交付不是瓶颈 |
| IMU worker 队列等待 | 0.056 ms | 0.132 ms | 没有 worker 饥饿 |
| 入队→最终事件 | 0.666 ms | 3.077 ms | 不是积压来源 |

线程调度等待比例：`lio_sam_mapOptimization` 约 0.065%，`imageProjection` 约 0.46%，`imuPreintegration` 约 2.1%。mapOptimization 的主线程和 3 个计算线程长期有 CPU 时间，但没有显著 run-queue 等待；这在隔离回放中排除了“单纯 executor 被 IMU 回调饿死”这一解释。隔离回放中的证据是：**上游雷达缓存/录包时序先造成输入变旧，mapOptimization 的 scan-to-map 计算再把长尾放大；DDS 入队和 IMU worker 只贡献毫秒级延迟。**

原生产运行也存在清楚的负载拐点。前 120 s 的 30 s 分箱中，原始 correction `arrival_delay` P95 一直约 0.43–0.48 s；120 s 后连续五个分箱的 P95 升到约 2.34–2.74 s。11:58:17 的监控快照同时显示系统 CPU 约 53.2%、1 分钟 load 约 8.69，correction 与 map-correction 新鲜度分别恶化到约 2.14 s 和 1.64 s，控制器也开始报告 20 Hz 控制循环超期；到 12:00:28 load 已升到约 14.56。这说明原生产链确有整体负载/回调拥塞，而不只是离线回放伪影。

同时，原生产事件在延迟跳升时仍多为 2–5 次优化、小残差且 `accepted=true`，与离线缺帧回放中出现的 30 次迭代和米级残差不同。因此“scan-to-map 是原生产最初触发点”仍不能定案；当前只能确认它是本次隔离重放的主要计算长尾。原生产更像是系统负载升高后，消息/回调/录包链先发生批量延迟。

## 测试 3：单变量 A/B

### A. IMU 公平性：每 10 条 IMU 强制让 correction 处理一次

运行 `fair_imu10_rate10`，只改变 `maxConsecutiveImuBeforeCorrection=10`。基线与 A/B：

| 指标 | 默认 | IMU 每 10 条让行 |
|---|---:|---:|
| 修正事件 | 588 | 561 |
| 年龄中位数 | 0.484 s | 0.489 s |
| 年龄 P95 | 1.169 s | 1.184 s |
| >0.5 s | 287 | 271 |
| IMU 队列等待 P95 | 0.138 ms | 0.137 ms |

结论：公平性参数没有改善年龄；IMU correction 队列本来就不堵，不能把它作为本问题的修复。参数默认值仍为 0，实车行为不改变。

### B. 点云缓存由 2 帧改为 1 帧（反例）

运行 `cache1_rate10`。年龄中位数降到 0.289 s，>0.5 s 降到 60/513，但约 3 分钟后预积分状态速度达到 30.24 m/s，触发既有 fatal 防御退出；退出前 scan-to-map 残差由 0.3 m 门限外逐步累积到十几米。结论：两帧缓存确实是延迟组成部分，但减为一帧会改变 IMU 覆盖裕量和进入优化器的帧序列；本包中没有通过稳定性验证，不能直接采用。该参数没有进入生产默认值。

### C. map 更新间隔 0.10 s（负载对照）

运行 `map_interval10_cache2_rate10`，只改变 `mappingProcessInterval=0.10`。在回放后段同样因预积分速度约 30.80 m/s 触发 fatal 退出；退出前年龄中位数约 0.452 s、P95 0.896 s、>0.5 s 约 34%。mapOptimization CPU 下降（约 40% 单核观测），但没有保证定位正确性，不能单独作为实车修复。

## 当前可确定与不可确定的部分

可以确定：

1. 修正目标在 mapOptimization 发布后到 IMU worker 的链路没有十几米级积压；该段通常小于 5 ms。
2. 上游输入年龄和 scan-to-map 计算长尾足以解释大量 0.5 s 隔离。
3. scan-to-map 误差逐步增大后，预积分会检测到异常速度并退出；连续性护栏是在保护，而不是最初根因。
4. 录包器/原始包存在非均匀写入，离线回放不是逐帧实车复现。

仍不能仅凭本包最终证明：实车最先发生的是 mapOptimization 算法耗时、DDS 录包排队、传感器发布抖动，还是它们共同作用。需要下一轮在实车上同时记录可靠的传感器发布时间、节点 callback 分段时间、线程调度 trace，并把录包器写入时间与 header 时间分开保存。

## 已做代码与验证

- LIO 预积分离线回放时钟构造修复，避免 target-age 回放崩溃。
- correction/IMU/epoch/final event 阶段计时，默认 `enablePipelineTiming=false`。
- 可选 `maxConsecutiveImuBeforeCorrection`，默认 0（保持旧行为）。
- 可选 `pointCloudCacheFrames`，默认 2（保持旧行为）。
- imageProjection、featureExtraction、mapOptimization 分段计时；默认关闭。
- 目标代码已 `colcon build --packages-select lio_sam --symlink-install` 成功；既有两个针对性 GTest 均通过：`test_vehicle_stationary_history`、`test_continuity_offset_release`。

本次没有修改实车默认缓存、map 更新频率、年龄护栏或控制逻辑。
