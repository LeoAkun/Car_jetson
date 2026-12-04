# cmdvel_2_ecu 速度单位

`/cmd_vel`（或配置的输入话题）使用ROS SI单位：`linear.x` 为m/s，`angular.z` 为rad/s。转换器仅在写入 `Ecu.motor` 时把线速度乘3.6，`Ecu.motor` 继续使用km/h；JD01的CAN编码随后乘10，分辨率为0.1km/h。不要给已经是km/h的 `/ecu` 或底盘速度反馈再次乘3.6。

2026-11-06修复了普通导航将m/s数字直接按km/h下发的问题，当时实车Nav2配置同步迁移，最高目标保持约3km/h。2026-11-07按用户要求将普通导航最高目标降为2km/h，正反向采用相同上限；MPPI、velocity_smoother、转换器两份配置及无YAML默认值已同步。转换器最终限幅覆盖导航、恢复和网页遥控等输入。充电对接继续使用独立的0.10m/s上限及原有换算，不重复乘3.6。

| 参数 | 当前单位和值 | 迁移前对应的物理值 |
|---|---|---|
| `navigation_max_speed` | 0.5555555555555556 m/s（2km/h，11月7日下调） | 原约3.0km/h的实车最高范围 |
| `LOW_SPEED_THRESH`（生产配置） | 0.2222222222222222 m/s | 0.8km/h低速补偿 |
| `STOP_THRESH`（普通配置） | 0.005555555555555556 m/s | 0.02km/h停车死区 |
| `Vel_Offeset` | 0.008333333333333333 m/s | 0.03km/h前进偏置 |
| `docking_max_speed` | 0.10 m/s | 对接限速保持不变 |

两份配置文件和源码默认值均使用SI语义。未加载YAML时，源码的低速补偿默认值保留原0.3km/h，换算为0.08333333333333333m/s；生产配置继续使用0.8km/h。`docking_config.yaml` 的普通模式停车死区保留其原0.01km/h物理值，转换为0.002777777777777778m/s；实际对接模式仍使用独立的 `docking_stop_threshold=0.001m/s`。

普通模式先对原始请求判停车，再应用前进偏置和低速补偿，最后限幅。零速及正负停车边界不会被补偿变成行驶命令，档位由最终有效速度决定。转角计算使用最终下发电机的有符号SI速度，使最低动力补偿生效后的阿克曼角速度仍与控制器请求一致，避免小速度请求被抬到0.8km/h后仍按原始速度计算大转角。

例如普通请求±0.25m/s，对应ECU目标约+0.93km/h或倒车0.90km/h；正向多出的0.03km/h为保留的校准偏置。补偿后的目标也不超过2km/h。对接请求−0.03m/s仍对应倒车0.108km/h。

低速补偿仍会把停车死区之外、低于0.222222m/s的普通模式请求提升至原0.8km/h目标，因此不能承诺该区间逐点跟随请求。CAN量化、真实底盘响应、里程计坐标系和转向几何还需独立实车验证；此修复不等于完成全部导航验收。

实车Nav2的MPPI线速度上下限、线速度采样标准差及velocity_smoother平移速度/加减速同步除以3.6；角速度、距离、时间和仿真参数不变。配置中的MPPI `ax_max/ax_min` 也迁移为SI值，但当前本地Humble优化器不读取这两个参数，实际平移指令加减速由velocity_smoother约束。

## 控制权与制动

`cmdvel_to_ecu` 随Navigation2任务启动，不属于常驻基础传感器服务。节点启动时必须先取得 `/run/lock/car-ecu-publisher.lock`；锁冲突时会在创建 `/ecu` publisher前非零退出。锁文件本身不删除，进程关闭后由内核释放锁。

只有 `/vehicle_status` 反馈新鲜且实体自动驾驶按钮 `is_autodrive=true` 时，节点才下发底盘帧；按钮切回手动后，后续速度指令和看门狗输出都会被抑制。

转换节点还要求可靠、volatile的 `/sensors_ready` 周期心跳。收到 `false` 或心跳超过 `sensors_ready_timeout_sec` 后，本进程生命周期内锁住所有非零输出；自动驾驶反馈仍新鲜时持续发布零速制动，直到NavigationManager清理完整导航进程组。健康重新变成`true`不会解锁旧任务。

新鲜的正常零速和安全故障锁使用现有JD03制动停车语义。普通速度源超时或车辆反馈失效仍按既有逻辑发送一次中性释放并停止输出；车辆已经退出自动驾驶时不会发送会重新请求自动模式的ECU帧。

离线回归测试为 `test/test_docking_conversion.py`，使用假时钟和普通Python对象调用转换方法，不初始化rclpy、不创建节点、发布器或看门狗。安装更新只需重建该包；Nav2当前安装配置链接到源码。旧自定义参数文件需一并迁移，不能继续把0.8作为m/s填入低速补偿参数。

## Nav2 与远程驾驶配置

`require_localization` 默认为 `True`。Nav2 使用基础配置时，定位状态必须新鲜且为 `ACTIVE`，并在定位恢复后等待车辆连续静止样本再解除锁止。远程驾驶模式显式关闭该门控，但仍保留 `/vehicle_status` 新鲜度、`is_autodrive`、输入超时、非法值拒绝和最终限幅：

```bash
ros2 run cmdvel_2_ecu cmdvel_2_ecu --ros-args \
  --params-file /home/akun/workspace/Car_jetson/real_ws/install/cmdvel_2_ecu/share/cmdvel_2_ecu/config/config.yaml \
  -p cmd_vel_topic:=/cmd_vel_remote \
  -p require_localization:=false \
  -p sensors_ready_timeout_sec:=0.75
```

该命令只用于远程模式，并要求系统中只有一个 `cmdvel_2_ecu`、一个 `/ecu` 发布者和一个 `chassis_driver`。远程模式不得同时启动 Nav2 控制链。
