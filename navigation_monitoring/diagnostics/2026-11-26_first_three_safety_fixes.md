# 2026-11-26 前三项安全修复与离线验证

## 范围

本轮只执行既定方案的前三项：

1. 定位状态与车辆运动形成闭环，增加最终速度安全边界和独立碰撞监控。
2. `map->odom` 修正目标改为同一时间戳的全局优化位姿与连续里程计之差。
3. Authority 越限后不再边走边追远目标，只允许静止重定位后原子重基准。

本轮没有启动生产导航链或发布导航目标，也没有由我直接发布车辆控制消息。
不过，全量旧 Python 集成测试的夹具意外启动了 `cmdvel_2_ecu` 和 `chassis_driver`；
这两组测试进程已按各自进程组停止。由于转换器会在收到新鲜 AUTO 车况时执行安全零速，
现有测试输出不能证明 ECU 是否实际收到过零速/制动帧；需要将其视为一次未经计划的短时
转换器/底盘节点启动，不得把它当成车辆控制行为测试或验收记录。

## 实现结果

### 1. 定位降级闭环和最终安全边界

- `map_odom_authority` 以 10 Hz 发布带瞬态本地 QoS 的定位状态。
- `navigation_manager` 收到 `DEGRADED` 或 `RELOCALIZATION_REQUIRED` 后：
  - 锁定新任务；
  - 取消当前 Nav2 目标；
  - 清除旧航点；
  - 保留 LIO 和重定位进程供诊断及恢复，不把单次越限直接处理为整栈退出。
- `cmdvel_2_ecu` 在最终 `/cmd_vel -> /ecu` 边界默认锁止：
  - 状态非 `ACTIVE`、状态超过 0.5 s 未更新或时间异常时保持零速和制动；
  - 只有重新收到 `ACTIVE`，并连续收到 3 条新鲜静止车速后才释放；
  - 人工模式下不发送 AUTO ECU 帧，人工接管优先。
- Nav2 controller 与 behavior/recovery 命令统一进入 `cmd_vel_nav`，经速度平滑器输出
  `cmd_vel_raw`，最后由 collision monitor 发布唯一 `/cmd_vel`。
- collision monitor 纳入 lifecycle 和健康检查。配置的安全传感器全部缺失、过期、
  未来时间或 TF 不可用时强制零速；冗余传感器中任一有效即可工作。
- 碰撞零速持续发布，避免下游 watchdog 在障碍仍存在时释放制动；紧急区要求至少 3 个
  点（`max_points: 2`），降低单点噪声误停。

### 2. 同时间戳 `map->odom` 目标

- LIO TransformFusion 新增按时间戳保存的连续 `odom->base` 历史，保留 10 s，最多
  2000 条。
- 只允许同 LIO instance/generation 的精确样本，或前后各不超过 50 ms 的插值样本。
- 目标公式改为：

  ```text
  map->odom_target(t)
    = map->base_optimized(t) * inverse(odom->base_continuous(t))
  ```

- 连续性平滑偏移不再参与全局修正目标。
- 缺少同时间戳样本、输入非刚体或目标年龄超过 0.5 s 时隔离目标，不发布修正。
- 中断后仍要求 3 个不同优化 anchor 的稳定目标才解除内部隔离。

### 3. Authority 越限恢复语义

- 运行期目标相对当前值或上一合法目标超过 `0.30 m / 5 deg` 时：
  - 保持当前 `map->odom`；
  - 发布 `DEGRADED`；
  - 不再限速追赶积压目标。
- 后续 3 个稳定目标只把状态提升为 `RELOCALIZATION_REQUIRED`，不会自动恢复运动。
- 重新接受定位结果前必须同时满足：
  - 车速反馈不老于 0.5 s；
  - 实测速度不高于 0.01 m/s；
  - 新位姿下整车 footprint 不进入静态地图障碍。
- 验收后一次性设置新的 `map->odom` 基准，清除旧积压；旧导航目标不自动恢复，需发布
  新任务。
- `map->odom` 的 z 在运行修正中保持不变，垂直保护仍为 5 cm。

## 离线验证

- 目标 Python 回归：120 项通过。
- Nav2 collision monitor：10 个 CTest 目标全部通过，其中 4 个功能测试程序共 37 个
  GTest 用例通过；新增“启用扫描但无数据必须输出零速”用例。
- LIO 连续性：`test_vehicle_stationary_history` 和
  `test_continuity_offset_release` 两个测试套件通过。
- `lio_sam`、`nav2_collision_monitor`、`nav2_bringup`、`nav2`、
  `multi_map_navigation`、`cmdvel_2_ecu` 均构建成功，并更新到生产启动实际使用的 install
  空间。
- `run.real_launch.py --show-args` 和生产 YAML 解析通过；RViz 与体素云生产默认仍关闭。

全量旧 Python 测试未作为通过证据：仓库级 flake8 会扫描整个工作区、install/build 和
历史脚本，产生 24602 个既有风格问题；旧导航集成用例会启动 ECU 转换器及底盘驱动，
并因 mock 路径服务/ROS context 失效等待超时。本轮已停止这些测试夹具创建的进程，最终
确认没有 LIO、Nav2、底盘驱动或 ECU 转换器残留运行。

## 尚未验收

以上仅证明代码路径、构建和隔离测试成立，不能代替实车验收。下一轮必须先在地图上做
完整生产链静止验证，再做受控低速测试，至少确认：

- 初始 `ACTIVE` 后连续 3 条静止车速能正常释放最终安全锁；
- 静止 15 分钟内 `map->odom`、`odom->base_link` 和 z 不累计漂移；
- 人为制造陈旧扫描/断 TF 时 collision monitor 确实保持零速和制动；
- 制造超过 `0.30 m / 5 deg` 的目标时，旧目标取消、定位链保留且车辆不继续运动；
- 静止重定位和 footprint 验收成功后，只接受新导航任务，不恢复旧目标。
