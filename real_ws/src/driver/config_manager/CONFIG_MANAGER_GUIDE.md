# 在线配置页面使用说明

## 1. 定位与边界

`config_web.py` 是正式工作空间中的驱动配置与状态查看工具。唯一源码根目录为：

```text
/home/akun/workspace/Car_jetson/real_ws
```

`/home/akun/workspace/sensor/real_ws` 仅是只读历史副本，不得从该目录启动页面、
编译驱动或运行ROS节点。

页面当前提供：

- 读取和修改部分驱动的源码区配置；
- 编译正式 `real_ws`；
- 查看 `car-sensors.service` 的运行状态；
- 查看配置、编译和操作日志；
- 在门锁节点已经由正式服务启动后调用门锁服务。

页面不再直接启动或停止底盘、IMU、RoboSense、Livox、二维雷达、GNSS、
门锁或报警灯。前端按钮已禁用，后端也会拒绝对应的 start/stop 请求。

## 2. 生产运行入口

基础传感器的唯一生命周期所有者是 systemd：

```bash
sudo systemctl start car-sensors.service
sudo systemctl stop car-sensors.service
systemctl status car-sensors.service
journalctl -u car-sensors.service -f
```

旧 `launch_real/run.launch.py` 和归档工作空间入口都会直接报错。D435i与坑洞检测
属于独立按需服务：

```bash
sudo systemctl start car-depth-perception.service
sudo systemctl stop car-depth-perception.service
```

## 3. 启动配置页面

小车本机运行：

```bash
cd /home/akun/workspace/Car_jetson/real_ws
python3 src/driver/config_manager/config_web.py
```

默认监听 `127.0.0.1:8765`，本机浏览器访问
`http://127.0.0.1:8765`。

需要从可信局域网访问时：

```bash
cd /home/akun/workspace/Car_jetson/real_ws
CONFIG_MANAGER_HOST=0.0.0.0 \
CONFIG_MANAGER_PORT=8765 \
python3 src/driver/config_manager/config_web.py
```

然后访问 `http://小车IP:8765`。页面没有用户认证，不得暴露到不可信网络。
按 `Ctrl+C` 停止页面；当前没有为配置页面设置开机自启服务。

## 4. 可编辑配置

页面编辑的是正式源码区，不直接修改 `install` 产物。当前主要涉及：

```text
src/driver/car_control/chassis_driver/chassis_driver/launch/chassis_driver.launch.py
src/driver/car_control/cmdvel_2_ecu/config/config.yaml
src/driver/imu/fdilink_ahrs_ROS2/launch/ahrs_driver.launch.py
src/driver/rslidar/rslidar_sdk/config/config.yaml
src/driver/scan_laser/Lakibeam_ROS2_Driver-main/launch/lakibeam1_scan_dual_lidar.launch.py
src/driver/scan_laser/ros2_laser_scan_merger/config/params.yaml
src/driver/gps/config/gnss_converter.yaml
src/driver/lock_controller/config/lock_controller.yaml
src/driver/alarm_controller/alarm_controller/config/alarm_controller.yaml
```

页面不提供相机参数或Livox全部JSON参数的完整编辑能力。

## 5. 配置生效流程

推荐流程：

1. 在页面修改并保存正式源码区配置；
2. 使用页面编译，或在终端编译受影响的包；
3. 确认当前车辆不在导航或运动任务中；
4. 人工重启 `car-sensors.service`；
5. 查看 `/sensors_ready` 与 `/diagnostics`，确认最终导航输入恢复。

手工编译示例：

```bash
cd /home/akun/workspace/Car_jetson/real_ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-select lock_controller
```

第一阶段不做单设备自动恢复。保存或编译不会让运行中的节点自动重载参数，也不要
通过页面或手工launch并行启动第二份驱动。

## 6. 状态与故障排查

页面把基础传感器状态显示为由 `car-sensors.service` 管理。进一步检查可执行：

```bash
systemctl status car-sensors.service
journalctl -u car-sensors.service -n 100 --no-pager
ros2 topic echo /sensors_ready --once
ros2 topic echo /diagnostics --once
ros2 node list
```

页面自身无法访问时：

```bash
pgrep -af config_web.py
ss -ltnp | grep 8765
ip -4 addr
```

常见原因包括页面进程未启动、仅监听 `127.0.0.1`、端口被防火墙阻止，或访问端
与小车不在可互通网络。页面只负责报告状态，不会在传感器故障时重启驱动。

## 7. 门锁操作

只有正式基础传感器服务已启动门锁节点时，页面门锁操作才有效。等价的ROS调用为：

```bash
ros2 service call /unlock lock_controller/srv/UnlockCommand \
  "{board_address: 1, lock_address: 1}"
```

门锁服务不可用时，应先检查 `car-sensors.service` 和 `/diagnostics`，不要从页面
另起一个门锁驱动进程。
