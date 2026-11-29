# Scan-to-map 第 1–3 项诊断与 A/B 验收

日期：2026-11-27  
输入：`input_second_run_256s`，约 256 s，1399 帧 LiDAR、25346 条 IMU、17566 条 vehicle status。  
总体结论：**诊断和单参数 A/B 已完成；结果支持关闭“连续无改善立即退出”继续调查，但还不足以把该行为改成生产默认，更没有通过完整导航验收。**

## 本轮做了什么

先将本次开始前的 LIO-SAM 源码、已安装二进制、输入包和 Git 差异存入
`baseline_before_step123_2026-11-27/`，并保存 SHA256。基线 Git HEAD 为
`0dba9db0fe0a598392b780695692048484662bcb`。原始 bag 只读分析，没有被重写。

增加的诊断只在 `enablePipelineTiming=true` 时记录：

1. `mapOptimization` 每次迭代记录对应点数、加权残差均值和均方、位姿步长、连续无改善次数、退化标记；增加覆盖 `publishFrames()` 的完整 callback 计时。现有 `callback_total_ms` 保留并明确标为止于 `publishFrames()` 之前（其中已包含 odometry 发布），避免误读。
2. `imageProjection` 在点云订阅回调一进入时记 `image_input`，将 bag 点云输入与实际到达节点的帧按时间戳对照。
3. IMU 预积分记录 vehicle status 到达时间及每次零速约束决策（是否生效、所用样本、样本年龄、拒绝原因）。没有改变零速约束策略。
4. 回放 manifest 保存源码、共享库、IMU 可执行文件、输入 bag 和脚本哈希；启动后转储实际 ROS 参数，以便核对 A/B 只改变预定开关。

增加 `scanToMapEnableNoImprovementExit` 参数，默认仍是 `true`。它只允许实验回放显式关闭早停；75 ms 时间预算、12 次迭代上限、0.30 m / 5° 接受门限、50 个对应点门限和残差有效性要求都未放宽。无效帧仍不能进入普通低噪声 scan 因子。

## A/B 设置与结果

两组从完整输入开头回放，都是 1 倍速、`mappingProcessInterval=0.05 s`、IMU 上限 5000、IMU-ready 老化阈值 250 ms、回环关闭。隔离使用不同 ROS domain；源码、二进制、输入 bag 和脚本 SHA256 完全相同。运行时转储参数确认只有 `scanToMapEnableNoImprovementExit` 不同：A 为 `true`，B 为 `false`。两组都没有启动 Nav2、车辆驱动、ECU 或控制发布器。

| 指标 | 早停开启 A | 早停关闭 B |
|---|---:|---:|
| imageProjection 收到点云 | 1199 | 1232 |
| 与输入 bag 相比入口未收到 | 200 | 167 |
| feature/map 内部时间戳集合 | 完全一致 | 完全一致 |
| scan 状态 | CONVERGED 1179，NO_IMPROVEMENT 19 | CONVERGED 1230，MAX_ITERATIONS 1 |
| 接受的非 bootstrap 帧 | 1179 | 1230 |
| 最长连续拒绝 | 1.10 s（4 帧） | 1 帧（时长 0） |
| 定位不可靠告警 | 1 次 | 0 次 |
| scan 优化时间 P99 / 最大 | 36.28 / 51.82 ms | 37.87 / 57.42 ms |
| 完整 map callback P99 / 最大 | 69.64 / 90.23 ms | 69.78 / 87.48 ms |

关闭早停的 B 组有 11 帧的逐迭代轨迹满足：若在轨迹中第一次达到旧的“两次无改善”条件且当步尚未收敛，旧实现会立即退出；继续迭代后，这 11 帧都收敛并通过既有接受检查。11 帧分布在回放 68.78–217.28 s。另有一帧走满 12 次仍未收敛，被 `MAX_ITERATIONS` 正确拒绝；没有 `TIMEOUT`。因此该对照具体证明了早停条件会在部分帧上误拒，而不是证明所有拒绝都应接受。

两组有 1083 个共同到达 imageProjection 的 LiDAR 时间戳；其中 A 接受 1064 帧、B 接受 1082 帧。若干相同时间戳在 A 中为 `NO_IMPROVEMENT`、在 B 中继续后为 `CONVERGED`，包括 114.083、118.683、186.684、203.484 s。但两轮此前已经经历不同的入口丢帧，地图、关键帧和先验状态不再相同，所以这些同时间戳结果不能视为相同优化状态下的严格反事实。

## 点云和 vehicle 输入审计

输入 bag 有 1399 帧，A/B 的 imageProjection 分别收到 1199/1232 帧，仍有 200/167 帧没有进入节点。两组从 `imageProjection` 到 `featureExtraction`、`mapOptimization` 的时间戳集合完全守恒，没有证据显示同进程 CloudInfo 链路继续丢帧；缺口在 LiDAR bag/player 到 imageProjection 的外部入口或 bag 本身，需进一步区分。

原始生产 bag 的 shard 47/48 只读审计发现：在输入 bag 的 146.983–148.183 s 点云缺口中，原始生产 bag 仍保存了 5 个相应时间戳的 mapping odometry。mapping 只有处理了对应扫描才能产生这些带扫描时间戳的输出，因此这段至少有点云被生产定位链处理、但未被点云录包保存；不能把这段直接认定为雷达停发。证据时间戳和明细保存在 `STEP123_INPUT_TIMELINE.json` 的 `original_gap_evidence`。

vehicle status 的 header 时间到 bag record 时间中位数约 960 ms；本轮 LIO 收到时的 ROS-now 到 header 年龄中位数约 966 ms。全回放零速约束因 vehicle 状态过旧而拒绝 1006/1199 次（A）和 1033/1232 次（B）。在约 145–150 s，录包中的速度为 0，但用于修正的最近状态仍旧约 0.75–1.01 s，超过已有新鲜度上限，所以零速因子没有加入。这解释了“记录显示车停着，但 ZUPT 没有生效”；目前只能确认消息到达 LIO 时已过旧，不能只凭 bag 分清源时间戳/时钟关系、原录包排队和回放效应各占多少。

输入 LiDAR header 间隔中位数约 100.35 ms、P95 约 499.65 ms、最大约 1.30 s；IMU header 间隔中位数约 10.00 ms、最大约 89.97 ms。原始包录制不均匀会影响地图上下文，离线回放不能等同于原车逐帧输入。

## 计算时间判断

新的完整 map callback 计时包含 `publishFrames()`：A 组中位数 39.28 ms、P95 62.97 ms、P99 69.64 ms、最大 90.23 ms；`publishFrames()` 最大 1.06 ms，map summary 诊断序列化/发布区间最大 0.19 ms。此回放没有录制大点云，因此当前这次长尾主要不在 `publishFrames()`。完整时间统计包含组装和发布 map summary，但最后一条 `map_callback_complete` 诊断消息自身的发布不在计时内。

本机是 x86_64 Linux，不是 Jetson。这里的 75 ms 预算和回调延迟不能代替 Jetson 上的同输入验收；B 组 scan 优化最大 57.42 ms 只说明本机本数据下没有触发预算，不代表目标板也有余量。

## 验收与判断

- 基线、哈希与参数转储：完成。两组 39 个被哈希文件的 SHA256 完全相同，唯一运行参数差异是早停开关（ROS domain 另作隔离）。
- A/B：完成，早停关闭明显减少了本回放中的拒绝和定位告警，并有 11 个继续迭代后收敛的同帧轨迹证据；但入口帧不相同，证据强度为“支持早停误拒”，不是受控到每个输入和地图状态完全一致的因果定论。
- 构建：`colcon build --packages-select lio_sam --symlink-install` 成功。
- 四个功能 GTest（scan state、IMU-ready queue、vehicle stationary history、continuity offset release）通过；`cppcheck`、`xmllint` 通过；Python 编译、shell 语法和 `git diff --check` 通过。
- 无过滤的全量 CTest 为 6/12：上述四个 GTest、cppcheck、xmllint 通过；copyright、cpplint、flake8、lint_cmake、pep257、uncrustify 六个仓库 lint 项失败。该结果不表示功能测试失败，但也不应报告成全量 CTest 通过。
- 没有把早停关闭设为生产默认，也没有修改平移去畸变、GPS 策略、回放数据、scan 接受门限或控制链。

## 接下来建议

1. 保持生产默认不变；先让 A/B 入口输入一致。优先在隔离回放记录 bag player 发布数、imageProjection 实际回调数和逐帧时间戳，并检查点云订阅的 Best-Effort、KeepLast(5) 在当前 DDS 下的交付。需要时从两轮共同收到的点云 stamp 构造相同输入集，两个参数各从序列开头重跑，继续保留 75 ms / 12 次 / 0.30 m / 5°。
2. 对同输入复验的 scan correction 和轨迹做对比，确认关闭早停不会增加错误收敛、漂移或超时；再在 Jetson 同硬件、同 QoS、同线程设置上检查 callback 和 scan 时间 P95/P99/最大值。
3. 单独追查 vehicle status 的约 1 s 时间年龄：同步记录驱动打 header、发布前、LIO 收到三个时间点，并核对时钟域。确定可实现的端到端新鲜度后，再评估车速/零速因子策略。当前日志不支持把“关闭 GPS/其他辅助纠偏”列为本次故障原因。
4. 完成上述输入和目标硬件验收后，再决定是否移除早停默认，之后才进入平移去畸变实验。现在不能据此宣称能够稳定完成整段导航或漂移已经解决。

## 产物

- 本报告：`STEP123_BASELINE_GAP_AB_REVIEW_2026-11-27.md`
- 输入与原始 bag 缺口审计：`STEP123_INPUT_TIMELINE.json`
- A/B 汇总：`STEP123_COMPARISON.json`
- A 逐帧结果：`runs/step123_stall_on_r1/step123_analysis.json`、`scan_timeline.csv`
- B 逐帧结果：`runs/step123_stall_off_r1/step123_analysis.json`、`scan_timeline.csv`
- 基线快照：`baseline_before_step123_2026-11-27/`
