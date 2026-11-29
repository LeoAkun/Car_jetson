# 批次 C：LIO-SAM 同进程组件化验收

日期：2026-11-27  
结论：**同进程组件化及内部 CloudInfo 传输子项通过；端到端完整导航验收不通过。**

`imageProjection`、`featureExtraction` 和 `mapOptimization` 已作为 ROS 2
components 装入同一个多线程容器，三个组件都启用 intra-process 通信。实时速率
完整回放中，三个阶段均处理 1254 帧，内部链路没有丢帧或未解释帧；批次 B 中
最严重的两段跨进程大消息损失已经消除。

这不等于完整导航已恢复：输入 bag 有 1399 帧点云，仍有 145 帧没有进入
`imageProjection`；后段 scan-to-map 最长连续拒绝 108.70 秒，并报告定位和里程计
连续性故障。因此本批代码可以保留，但不能继续推进到平移去畸变并把当前版本
判成整段导航通过。

## 实施范围

1. 将三个前端节点改为 `rclcpp_components` 共享库并注册组件；保留原来的三个
   独立可执行文件名，便于已有工具和单节点调试兼容。
2. 实车和仿真 launch 改为一个 `component_container_mt`，三个组件在同一地址
   空间内运行，并显式设置 `use_intra_process_comms=true`。
3. 增加独立的 `frontend_components.launch.py`，让离线回放和参数探针也走与生产
   相同的组件装载路径；参数文件和命令行覆盖分别传入每个组件。
4. `mapOptimization` 的回环和全局地图线程由组件对象自己创建、唤醒和回收，
   不再依赖原 `main()` 管理，保证卸载或容器退出时可干净结束。
5. 给 `CloudInfo` 使用专用、有界、Best-Effort、深度 10 的 QoS。深度 1 会在一次
   40--100 ms map 回调期间覆盖下一帧；深度 10 吸收短时抖动，但不会在持续过载
   时积压数秒旧点云。
6. 增加 image/feature/map 的 intra-process 标志和累计收发计数；map 显式统计
   收到、处理、业务节流及未解释帧。
7. ProcessManager 的生产必需进程改为 IMU 预积分进程和前端容器；外部进程识别
   和停止脚本同时兼容新容器及旧独立节点。
8. 回放脚本采样实际容器 PID，而不是 `ros2 launch` 包装进程；分析脚本增加内部
   链路守恒、intra-process 标志和传递时延。

本批**没有修改平移去畸变、GPS 辅助纠偏策略或 scan-to-map 接受门限**。

## 参数装载探针

使用独立 ROS domain 启动生产同型容器后，实测结果如下：

| 项目 | 探针结果 | 判定 |
|---|---:|---|
| 同一容器内组件 | image/feature/map，组件 1/2/3 | 通过 |
| 三组件 intra-process | 均为 `true` | 通过 |
| 点云 / IMU 话题 | `/rslidar_Pointcloud2` / `/imu` | 通过 |
| `use_sim_time` | 三组件均为 `true` | 通过 |
| pipeline timing | 三组件均为 `true` | 通过 |
| IMU-ready 老化阈值 | 探针覆盖值 237.0 ms | 通过 |
| map 处理间隔 | 探针覆盖值 0.057 s | 通过 |
| 容器退出 | SIGINT 后退出码 0 | 通过 |

这一步排除了“组件已装载，但动态 load 没继承参数文件”的假通过。早期的一次
`batch_c_components_rate10` 回放因此被标记为无效且不纳入任何验收统计。

## 实时速率验收

- 输入：`input_second_run_256s`，时长 255.996 秒；
- 输入消息：1399 帧点云、25346 条 IMU；
- 回放：1.0 倍速，`mappingProcessInterval=0.05 s`；
- 运行目录：`runs/batch_c_components_rate1_r1/`；
- 播放器退出码 0；IMU 进程和组件容器均存活到测试结束；
- 未启动 Nav2、车辆驱动、ECU、ProcessManager 或控制发布器。

### 内部传输守恒

| 阶段 | 累计帧数 | 相对上一阶段保留率 |
|---|---:|---:|
| 输入 bag 点云 | 1399 | 100% |
| imageProjection 收到/处理 | 1254 / 1254 | 89.6%（相对 bag） |
| featureExtraction 收到/发布 | 1254 / 1254 | 100% |
| mapOptimization 收到/处理 | 1254 / 1254 | 100% |

应用内部守恒成立：

`image processed 1254 = feature received 1254 = feature published 1254 = map received 1254 = map processed 1254`

image 的 IMU-ready 队列同样满足：

`received 1254 = processed 1254 + dropped 0 + pending 0`

三个阶段的 timing 消息中 `intra_process` 全部为 `true`，map 的 throttled 和
unaccounted 均为 0。由此可判定批次 B 的内部 `CloudInfo` 跨 DDS 丢帧已消除。

### 内部传递时延

| 链路 | 中位数 | P95 | P99 | 最大值 |
|---|---:|---:|---:|---:|
| image 发布 -> feature 回调 | 0.130 ms | 0.200 ms | 0.234 ms | 1.013 ms |
| feature 发布 -> map 回调 | 0.134 ms | 0.227 ms | 37.410 ms | 69.615 ms |

第二段 P99/最大值是 map 回调忙时的有界排队，不是 DDS 序列化。实时速率下没有
因该排队丢帧。

### 时延和资源

| 指标 | 结果 |
|---|---:|
| correction 年龄中位数 / P95 / 最大值 | 163.44 / 238.08 / 345.96 ms |
| correction 超过 0.5 s | 0 |
| map 回调中位数 / P95 / P99 / 最大值 | 35.67 / 81.23 / 93.78 / 105.86 ms |
| scan-to-map 中位数 / P95 / P99 / 最大值 | 19.88 / 61.62 / 69.79 / 78.64 ms |
| 前端容器平均 CPU（单核百分比口径） | 59.97% |
| 前端容器最大 RSS | 397864 KiB |

scan-to-map 主体基本受 75 ms 预算约束，但一次迭代结束后检查预算会允许少量
越界，实测最大 78.64 ms；完整 map 回调还包含周边地图提取等计算，所以最大
105.86 ms。计算长尾仍存在，不能与“序列化长尾已消除”混为一件事。

## 10 倍速压力验收

运行目录：`runs/batch_c_components_rate10_r3/`。

| 项目 | 结果 |
|---|---:|
| image 收到/发布 | 902 / 902 |
| feature 收到/发布 | 902 / 902 |
| map 收到/处理 | 674 / 674 |
| feature -> map 保留率 | 74.7% |
| feature -> map 排队中位数 / 最大值 | 152.65 / 656.68 ms |
| IMU 与容器进程 | 均存活到结束 |

该结果证明深度 10 没有用无限积压掩盖过载。10 倍速下 map 的持续计算吞吐低于
输入速率，QoS 按有界策略丢弃旧消息；这属于算力过载，不是组件间序列化失败。
若生产输入频率提高到当前十倍，必须降低 map 计算量或显式降采样，而不是继续
放大 `CloudInfo` 队列。

## 与批次 B 对照

| 指标 | 批次 B 最终复验 | 批次 C 实时验收 |
|---|---:|---:|
| image 处理 | 1163 | 1254 |
| feature 收到 | 502（43.2%） | 1254（100%） |
| map 处理 | 351 | 1254（100% 内部守恒） |
| correction > 0.5 s | 0 | 0 |
| IMU 预积分致命退出 | 是，速度 30.12 m/s | 否 |
| 最长连续拒绝 | 91.50 s | 108.70 s |

组件化解决了批次 B 的主要传输缺帧，但没有解决后段几何匹配失效。更多点云进入
map 后，状态机仍正确拒绝不可靠优化，因此最长拒绝段没有自动消失。

## 端到端未通过项

1. **外部点云入口仍丢帧。** bag 有 1399 帧，imageProjection 只收到 1254 帧，
   缺少 145 帧（10.4%）。bag player/雷达到容器仍是跨进程 DDS，本批只消除了
   三个前端节点之间的跨 DDS；不能把这 145 帧算成组件化内部丢失。
2. **后段 scan-to-map 长期拒绝。** 1254 帧中仅 857 帧被接受；最长连续拒绝
   108.70 秒，共 377 帧。状态分布为：CONVERGED 883（接受 857）、
   NO_IMPROVEMENT 171、MAX_ITERATIONS 49、TIMEOUT 1、INSUFFICIENT 149。
3. **定位连续性仍失败。** 运行中产生一次 `LIO_SCAN_TO_MAP_UNRELIABLE` 和一次
   `LIO_ODOM_CONTINUITY_FAULT_CONFIRMED`。虽然本轮 IMU 进程没有退出，但任一
   定位故障和百秒 prediction-only 都足以阻断完整导航验收。
4. **计算长尾仍接近扫描周期。** map 回调 P95 81.23 ms、最大 105.86 ms；这是
   下一轮计算优化的直接依据，不能靠放宽匹配接受门限或扩大队列解决。

## 静态与自动验证

| 项目 | 结果 | 判定 |
|---|---:|---|
| `lio_sam` 构建 | 成功 | 通过 |
| 核心 C++ 功能测试 | 4 套，全部通过 | 通过 |
| `package.xml` XML 校验 | 通过 | 通过 |
| ProcessManager 测试 | 35/35 | 通过 |
| Python launch/analyzer 编译 | 通过 | 通过 |
| 回放脚本 shell 语法 | 通过 | 通过 |
| 本批相关差异空白检查 | 无错误 | 通过 |
| 组件注册和独立容器 smoke | 三组件装载、干净退出 | 通过 |

全包 `ament_lint_auto` 仍有仓库既有的版权、格式、flake8 和 uncrustify 基线失败；
本批没有扩大范围格式化历史文件。由本批触发的 `package.xml` 元素顺序错误已修正，
XML 校验现已通过。

## 验收结论

1. **保留并通过同进程组件化。** 生产速率下内部 CloudInfo 1254/1254/1254
   全链路守恒，达成本批目标。
2. **保留深度 10 的有界 CloudInfo QoS。** 它能吸收实时短抖动，并在持续过载时
   拒绝无限旧帧积压；不要简单继续增加深度。
3. **完整导航仍不通过。** 外部点云入口缺失、108.70 秒连续拒绝和连续性故障仍是
   阻断项。
4. **到此停止。** 按要求不进入平移去畸变；后续应先审查本报告，再决定是优先
   处理外部点云 DDS 入口，还是拆分周边地图提取和 scan-to-map 的计算长尾。
