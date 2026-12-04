# 一、项目说明

本项目是基于 ROS 2 的自动驾驶小车驱动与控制系统工作空间。项目集成了多种硬件传感器驱动，实现了一个完整的自动驾驶小车底层驱动系统。

## 硬件设备

- **激光雷达**
  - Livox Mid360（内置 IMU）
  - 速腾 32 线激光雷达（RoboSense）
  - 两个单线激光雷达（雷科感知）

- **定位传感器**
  - IMU（WG-ACES ACCELEROMETER）
  - GPS/GNSS

- **执行机构**
  - 底盘驱动
  - 门锁控制器
  - 警报灯控制器

## 软件功能

- 传感器数据采集与处理
- 点云数据转换（Livox 自定义格式转标准 PointCloud2）
- 激光雷达数据融合
- 底盘运动控制（cmd_vel 转 ECU 信号）
- TF 坐标变换管理

# 二、构建驱动包

为了处理包与包之间的依赖关系，需要依次进行构建：

```shell
cd real_ws
colcon build --packages-select livox_ros2_driver serial
colcon build
```

**注意事项**：
- 首先构建 `livox_ros2_driver` 和 `serial` 包，因为其他包依赖它们
- 第二次 `colcon build` 会构建工作空间中的所有包
- 构建完成后需要 source 环境变量：`source install/setup.bash`

# 三、目录结构

```raw
real_ws/
├── src/                          # 源代码目录
│   ├── driver/                   # 硬件驱动包
│   │   ├── imu/                  # IMU 驱动（fdilink_ahrs）
│   │   ├── lidar/                # 激光雷达驱动
│   │   │   ├── livox_ros_driver2/    # Livox Mid360 驱动
│   │   │   ├── convert_laser/        # 点云格式转换节点
│   │   │   └── rslidar/              # 速腾雷达驱动
│   │   ├── scan_laser/           # 单线雷达驱动
│   │   │   ├── Lakibeam_ROS2_Driver-main/  # 雷科感知雷达驱动
│   │   │   └── ros2_laser_scan_merger/      # 激光雷达数据融合
│   │   ├── gps/                  # GPS/GNSS 驱动
│   │   ├── car_control/          # 底盘控制
│   │   │   ├── chassis_driver/        # 底盘通信驱动
│   │   │   └── cmdvel_2_ecu/          # 速度指令转换节点
│   │   ├── lock_controller/      # 门锁控制器
│   │   ├── alarm_controller/     # 警报灯控制器
│   │   └── camera/               # 相机驱动
│   └── launch_real/              # 启动文件包
│       └── launch/
│           ├── sensors.launch.py          # systemd使用的基础传感器入口
│           └── depth_perception.launch.py # D435i、坑洞检测与Nav2桥接组合入口
├── build/                        # 编译输出目录
├── install/                      # 安装目录
├── log/                          # 日志目录
└── README.md                     # 本文件
```

# 四、运行驱动

## 1. 识别环境

在运行之前，需要先 source 工作空间的环境变量：

```bash
source install/setup.bash
```

为了方便，可以将此命令添加到 `~/.bashrc` 文件中：

```bash
echo "source /home/akun/workspace/Car_jetson/real_ws/install/setup.bash" >> ~/.bashrc
source ~/.bashrc
```

## 2. 生产环境启动传感器

生产环境只允许 `car-sensors.service` 管理基础传感器。旧的
`run.launch.py` 会直接报错，配置网页也只显示状态，不再拉起单个驱动。

首次部署systemd单元：

```bash
systemctl status car-sensor-bridge-ensure.service
sudo install -m 0644 \
  src/launch_real/systemd/car-sensors.service \
  src/launch_real/systemd/car-depth-perception.service \
  /etc/systemd/system/
sudo systemctl daemon-reload
sudo systemctl enable car-sensors.service
sudo systemctl start car-sensors.service
```

`car-sensor-bridge-ensure.service` 是机器上已部署的网络前置服务，当前由
`/usr/local/sbin/ensure-car-sensor-bridge` 维护实测路由。本项目只依赖它，不覆盖或复制
同名systemd单元。如该前置服务不存在或失败，应先恢复车载网络配置，再启动
`car-sensors.service`。

基础服务按固定时序错峰启动：底盘、IMU、前后二维雷达、扫描融合、RoboSense、
GNSS、报警器、门锁和健康监视器。它不启动D435i、坑洞检测、LIO-SAM、Nav2、
`command_mux`或`cmdvel_to_ecu`。

常用命令：

```bash
systemctl status car-sensors
journalctl -u car-sensors -f
sudo systemctl restart car-sensors
```

第一阶段不自动恢复单个驱动；基础传感器故障后人工重启整个服务。健康监视器
以5 Hz发布可靠、volatile、keep-last(1)的 `/sensors_ready`，并在
`/diagnostics`给出具体原因。

基础服务启动：

- IMU 驱动
- 速腾 32 线激光雷达
- 底盘驱动
- GPS 驱动
- 两个单线激光雷达
- 激光雷达融合节点
- 报警器、门锁控制器和传感器健康监视器

## 3. 单独启动各驱动

如果需要单独测试某个传感器，可以使用对应的 launch 文件：
只允许在停止 `car-sensors.service`后的隔离调试环境中这样做，不得与生产服务并行启动同一驱动。

### Livox Mid360 激光雷达
```bash
ros2 launch livox_ros_driver2 msg_MID360_launch.py
```

### 前向 RealSense D435i 深度相机

当前实车使用序列号 `117322074703` 的 D435i。驱动默认只开启
`848x480@30` 的 Z16 深度流，关闭彩色、红外、IMU 和点云流。

系统级安装需要：

```bash
sudo apt install ros-humble-realsense2-camera ros-humble-realsense2-description
```

当前正式环境从 `/opt/ros/humble` 解析 `realsense2_camera`。可用
`ros2 pkg prefix realsense2_camera` 确认实际来源。独立测试命令为：

```bash
source /opt/ros/humble/setup.bash
source /home/akun/workspace/Car_jetson/real_ws/install/setup.bash
ros2 launch launch_real realsense.launch.py
```

深度检测使用以下话题：

```text
/camera/front_depth_camera/depth/image_rect_raw
/camera/front_depth_camera/depth/camera_info
```

### 导航坑洞检测

正式 Navigation2 任务会在同一受管进程组内启动 D435i、坑洞检测器和
`pothole_nav_bridge`；导航关闭时一起停止。Nav2 局部和全局代价地图已配置坑洞层，
bridge将检测结果送入 `/pothole_nav/marking` 和 `/pothole_nav/clearing`。
相机/检测链必须就绪后导航启动才会报告成功；运行中ready失效时，正式
`cmdvel_to_ecu` 输出门禁会禁止非零运动命令，并由现有导航故障流程清理任务。

不要在Navigation2运行时单独启动 `car-depth-perception.service` 或另一个
`depth_perception.launch.py` 实例，否则会与导航任务争用同一D435i。独立启动仅用于
车辆静止、Nav2已停止的感知调试。

唯一正式源码位于本仓库的 `real_ws/src/perception/ground`。不要加载
`/home/akun/workspace/sensor/real_ws/install` 中曾经存在的同名旧包。构建后应先
运行版本核对：

```bash
cd /home/akun/workspace/Car_jetson/real_ws
source /opt/ros/humble/setup.bash
colcon build --packages-select ground launch_real --symlink-install
source install/setup.bash
python3 scripts/verify_pothole_runtime.py
```

11月17日人工试件结果使用了临时 `ground_reference_z=-0.71 m`，只能证明该试件、
该位置和该参数下的静态识别能力，不能作为正式默认配置、严格5 cm或导航安全
验收结论。报告和参数快照保存在
`src/perception/ground/docs/VALIDATION_BASELINE_2026-11-17.md` 与
`src/perception/ground/test/evidence/2026-11-17/`。

需要独立调试时，先确保Navigation2已停止，再在基础传感器服务运行的情况下启动：

```bash
sudo systemctl start car-depth-perception
systemctl status car-depth-perception
```

关闭时只停止D435i与坑洞检测，不改变基础传感器PID：

```bash
sudo systemctl stop car-depth-perception
```

也可在终端运行 `ros2 launch launch_real depth_perception.launch.py`；该方式与
`car-depth-perception.service`互斥，并且不得与Navigation2任务同时运行。

默认的相机外参为：

```text
base_link -> front_depth_camera_link
xyz: (0.470, -0.010, 0.005) m
rpy: (0, 0.261799, 0) rad
```

主要输出：

```text
/potholes
/pothole_detections
/pothole_markers
```

### 速腾激光雷达
```bash
ros2 launch rslidar_sdk start.py
```

### IMU
```bash
ros2 launch fdilink_ahrs ahrs_driver.launch.py
```

### 单线雷达（双雷达）
```bash
ros2 launch lakibeam1 lakibeam1_scan_dual_lidar.launch.py
```

### 雷达融合
```bash
ros2 launch ros2_laser_scan_merger merge_2_scan.launch.py
```

### 底盘驱动
```bash
ros2 launch chassis_driver chassis_driver.launch.py
```

### GPS
```bash
ros2 launch gnss_converter gnss_converter.launch.py
```

### 门锁控制器
```bash
ros2 launch lock_controller lock_controller.launch.py
```

## 4. 查看传感器数据

### 查看 TF 变换树
```bash
ros2 run tf2_tools view_frames
```

### 查看话题列表
```bash
ros2 topic list
```

### 查看激光雷达数据（RViz）
```bash
rviz2
```

在 RViz2 中添加相应的显示项（PointCloud2、LaserScan 等）来可视化传感器数据。

# 五、坐标系说明

项目定义了以下坐标系及其变换关系：

| 坐标系 | 父坐标系 | 位置偏移 (x,y,z,米) | 说明 |
|--------|----------|---------------------|------|
| base_link | - | (0, 0, 0) | 小车中心坐标系 |
| livox_frame | base_link | (0.35, 0.0, 0.51) | Livox 雷达坐标系 |
| rslidar | base_link | (0.35, 0.0, 0.51) | 速腾雷达坐标系 |
| imu_link | livox_frame | (0.0, 0.0, -0.11) | IMU 坐标系 |
| gnss_link | livox_frame | (-0.7, 0.03, 0.0) | GPS 天线坐标系 |
| laser | - | - | 单线雷达坐标系（由驱动指定） |

**注意**：实际安装位置可能需要根据具体车辆调整 TF 变换参数。

# 六、注意事项

1. **设备连接**
   - 确保所有传感器已正确连接并上电
   - 检查串口权限（如 `/dev/ttyUSB*`、`/dev/ttyACM*`）
   - 如需永久权限，将用户添加到 `dialout` 组：`sudo usermod -aG dialout $USER`

2. **网络配置**
   - 某些传感器（如速腾雷达）可能需要配置网络接口
   - Livox Mid360 默认 IP 为 `192.168.1.1`，需配置主机在同一网段

3. **启动顺序**
   - `sensors.launch.py`使用固定错峰，不做健康等待或子节点自动重启
   - systemd只管理顶层服务；健康监视器只报告，不杀死或重启驱动

4. **导航控制链**
   - `cmdvel_to_ecu`属于Navigation2进程组，不属于基础传感器服务
   - Nav2与对接共享`command_mux`和唯一转换节点；`/ecu`发布边界有原子进程锁

5. **性能优化**
   - 在 Jetson 等嵌入式平台运行时，建议调整传感器发布频率以降低 CPU 负载
   - 可以通过各驱动的配置文件修改发布频率

6. **故障排查**
   - 使用 `ros2 topic echo <topic_name>` 检查话题数据
   - 使用 `ros2 node list` 检查节点是否正常运行
   - 检查日志文件：`log/latest/` 目录

# 七、维护者

- 维护者：akun
- 邮箱：

# 八、相关链接

- [ROS 2 官方文档](https://docs.ros.org/en/humble/)
- [Livox SDK2 文档](https://github.com/Livox-SDK/Livox-SDK2)
- [速腾雷达驱动](https://github.com/RoboSense-LiDAR/rslidar_sdk)

# 九、开机自启与服务管理

`car-sensors.service` 是基础传感器的唯一生命周期所有者。部署并验证单元后，
使用以下命令设置开机启动：

```bash
sudo systemctl enable car-sensors.service
sudo systemctl start car-sensors.service
systemctl status car-sensors.service
```

`car-depth-perception.service` 保持按需启动，不默认跟随基础传感器开机启动。
