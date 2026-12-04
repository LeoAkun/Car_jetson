# 坑洞代价地图隔离集成测试

本测试只启动正式 Nav2 参数中的局部/全局代价地图、地图服务和静态/动态 TF；
通过合成 `PointCloud2`、`LaserScan` 检查 `pothole_layer`。不启动 planner、controller、
BT Navigator、ECU、传感器驱动或车辆运动链。

## 构建

```bash
cd /home/akun/workspace/Car_jetson/nav2
source /opt/ros/humble/setup.bash
colcon build --packages-select nav2 --cmake-args -DBUILD_TESTING=ON
```

`pothole_costmap_test_host`只在 `BUILD_TESTING=ON` 时编译和安装。它在一个测试进程中
创建两个独立 lifecycle 节点：`/local_costmap/local_costmap`（`odom`）和
`/global_costmap/global_costmap`（`map`）。这避免了 Nav2 自带独立 costmap 可执行程序
固定节点命名空间导致无法同时代表两张正式 costmap 的问题。

## 静态行为测试

终端 A：

```bash
cd /home/akun/workspace/Car_jetson/nav2
source /opt/ros/humble/setup.bash
source install/setup.bash
export AMENT_PREFIX_PATH=/home/akun/workspace/Car_jetson/nav2/install/nav2:$AMENT_PREFIX_PATH
export ROS_DOMAIN_ID=229 ROS_LOCALHOST_ONLY=1
ros2 launch nav2 pothole_costmap_integration_test.launch.py
```

终端 B：

```bash
cd /home/akun/workspace/Car_jetson/nav2
source /opt/ros/humble/setup.bash
source install/setup.bash
export AMENT_PREFIX_PATH=/home/akun/workspace/Car_jetson/nav2/install/nav2:$AMENT_PREFIX_PATH
export ROS_DOMAIN_ID=229 ROS_LOCALHOST_ONLY=1
python3 src/nav2/test/pothole_costmap_probe.py --mode static
```

测试从 `nav2_real_params.yaml` 加载真实局部/全局层配置；因生产默认
`pothole_layer.enabled=False`，probe 会通过两张 costmap 的参数服务显式启用坑洞层。
合成场景先在同一条清理射线上标记两个坑洞点，再发送 clearing 点并让当前 marking 为空；
然后在静止状态动态关闭图层，检查未知格保持未知、坑洞和 inflation 清除；清理区域内外的
静态/雷达障碍均保持原代价。

## 历史 TF 测试

先正常启动同一 launch，但关闭固定 `odom→base_link` 和自动 lifecycle 启动：

```bash
ros2 launch nav2 pothole_costmap_integration_test.launch.py \
  static_base_tf:=false autostart:=false
```

随后在另一终端（使用上面的 ROS 环境）运行：

```bash
python3 src/nav2/test/pothole_costmap_probe.py --mode tf-history
```

probe 先发布动态 `odom→base_link`，再通过 lifecycle 服务启动地图和 costmap。它验证短暂移动后
旧时间戳仍可通过历史 TF 清理；再等待超过默认约 10 秒的 TF 缓存后，旧清理观测无法转换，
对应坑洞仍留在代价地图中。

probe 退出前会通过 lifecycle 服务 deactivate/cleanup 两张 costmap 和 map_server；确认
probe 已退出后，再在 launch 终端 Ctrl-C 关闭静态 TF 和宿主。

## 历史实测结果（2026-12-03，旧图层行为）

2026-12-03 隔离测试在启用“free 覆盖 unknown”、没有图层停用清理的旧实现上观察到：

- 同一清理射线上的两个旧坑洞单元均从 obstacle 清到 free。
- 全局图清理前的未知格为 `NO_INFORMATION (-1)`，清理射线经过后变为 `FREE_SPACE (0)`。
- 已知静态障碍保持 `100`；激光障碍的对应局部/全局单元保持 `100`。
- 最近 clearing 观测在没有新 clearing 消息时仍被 costmap 重复使用；后续落在该射线上的点，
  在 marking 被空云替换后也被清掉。
- 默认短历史 TF 清理通过；超过 TF 缓存时间后旧清理被丢弃，坑洞代价仍为 `100`。
- 局部图参数配置为 20 Hz，但本隔离宿主实测发布约 11.5–14 Hz；这是性能项未达标，不能据此
  宣称实车局部 costmap 已达到 20 Hz。应在正式 Nav2 controller/planner 进程拓扑和目标工控机上
  复测。

`raytrace_freespace`会清理传感器原点到 clearing 点之间的整条射线。因此它不仅可能清掉同一
坑洞层中当前帧没有重新标记的其他点，也可能让全局 master 中射线经过的未知格变为 free。
独立 `pothole_layer` 和 `combination_method: 1` 能保留已知静态/雷达高代价，但旧配置不能保证未知格
保持未知。该行为在上面的历史隔离测试中观察到。

`observation_persistence: 0.0`只保留最新一条观测，不会“消费后删除”或按时间自动过期。每个
costmap 周期都会重新处理该条观测：最新 marking 会持续保留坑洞，最新 clearing 射线也会持续
重放。bridge 停止后，最后的 marking/clearing 都继续生效；清理射线会反复作用于整条射线，
直到新观测替换它、图层被重置或导航堆栈重启。

## 2026-12-04 非阻断图层实现

当前 `nav2_real_params.yaml` 对两张 `pothole_layer` 启用了 `clear_on_toggle`、
`preserve_unknown_on_free`，并关闭 `footprint_clearing_enabled`。ObstacleLayer 会记录
marking、clearing 射线和 footprint 更新涉及的范围，并向该范围外扩对应的 inflation 半径。
图层关闭后，每个 costmap 周期最多清理一个约 `4 m × 4 m` 的局部块，逐步清空坑洞层内部
栅格并请求该块重合成；不调用全局 costmap 清除服务。坑洞图层以外的已知静态/激光代价
由其他图层重新写回；启用 `preserve_unknown_on_free` 后，坑洞层的 free 不会将 master 中
的 `NO_INFORMATION` 改为 free，但 lethal marking 仍可覆盖未知格。

当 ProcessManager 收到新鲜 ready 后请求启用两张坑洞层；收到 false、心跳超时或没有活动
导航任务时请求禁用。启用会等之前的局部清理结束，随后只接受新观测正常更新。该流程不
阻断 Navigation2 启动、不向 `/process_manager/fault` 报告坑洞故障，也不改变最终 ECU 输出。

已有插件测试覆盖坑洞及其 inflation 区域清除、保留无关已知障碍、禁用期间新数据不写入、
重新启用后新观测可标记，以及 clearing free 不把未知格改成 free。上述是单元/隔离层行为；
仍需在目标工控机和正式大地图上测量启停期间的更新周期、规划和控制影响，当前不能据此
宣称完整导航负载或切换尖峰已通过实机验收。

2026-12-04 在本隔离测试地图上重跑更新后的 `--mode static`，结果为：未知格清理前后均为
`-1`；同一 clearing 射线上的旧坑洞点被清除；不移动机器人、仅关闭图层后，坑洞标记及
膨胀代价均回到 free；清理块内部的静态障碍仍为 `100`、激光障碍局部/全局分别为 `99/100`，
块外静态与激光障碍仍为 `100`。本次小地图关闭清理
耗时约 `1.18 s`，不能外推到约 6300 万格的正式全局地图或长距离累计 dirty 区域。隔离宿主
局部发布约 `12.5 Hz`，低于配置的 `20 Hz`；目标工控机和正式 Nav2 进程拓扑仍需测量。
