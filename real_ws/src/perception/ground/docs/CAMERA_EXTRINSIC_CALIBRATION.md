# 前向 D435i 外参与真实地面高度标定

## 目标与坐标系

本项目需要标定的是：

```text
base_link -> front_depth_camera_link
```

共六个参数：`x/y/z/roll/pitch/yaw`。`base_link` 采用 ROS 车体坐标约定：
`x` 向前、`y` 向左、`z` 向上。RealSense 驱动负责发布
`front_depth_camera_link` 到深度光学坐标系的内部变换，标定时不能把光学坐标系
的欧拉角直接填入安装外参。

当前代码中的值仅作为求解初值：

```text
xyz = (0.470, -0.010, 0.005) m
rpy = (0, 0.2617993878, 0) rad
```

在完成本流程前，它们不能作为真实安装值或严格 5 cm 验收依据。

## 为什么不能只拍水平地面

一个水平地面只能约束相机的横滚、俯仰和竖直方向平移。沿地面的 `x/y` 平移和
绕竖直轴的偏航不能由同一平面唯一确定。完整六自由度至少需要三条独立约束：

| 已知平面 | 在 `base_link` 中的方程 | 主要约束 |
| --- | --- | --- |
| 水平地面 | `z = Z_ground` | roll、pitch、z |
| 车前竖直板 | `x = X_front` | yaw、x，并与地面共同约束姿态 |
| 车侧竖直板 | `y = Y_side` | y，并复核姿态 |

若现场无法布置侧板，`y` 必须用吊线、激光和尺从明确的 `base_link` 原点人工量测；
不能让优化器从水平地面和正前板中“估计”一个不可观测的 `y`。

## 现场准备

1. 小车切到手动或禁止驱动，拉驻车、垫轮，导航和坑洞检测均不运行。
2. 轮胎气压、载荷和悬挂状态固定；车辆停在经水平尺确认的平整硬地面。
3. 明确并在车体或地面投影出 `base_link` 原点、车体中心线和横向轴。若
   `base_link` 的物理原点尚未定义，先完成这一步，否则所有平移量都没有真值。
4. 准备激光水平仪、铅垂线、钢卷尺或激光测距仪、角尺，以及至少
   `0.8 m × 0.8 m` 的平整哑光板。测距精度建议达到 2～3 mm。
5. D435i 固定可靠后预热约 5 分钟；标定期间不得移动支架或改变俯仰角。

## 第一步：人工量测初值

以深度成像参考点而不是外壳任意边缘为相机参考。结合 D435i 机械尺寸和驱动
发布的内部 TF，使用铅垂线把参考点投影到车体基准面：

- 沿车体中心线量 `x`；
- 相对中心线量 `y`，左正右负；
- 相对 `base_link` 原点量 `z`，上正下负；
- 用数显倾角仪记录支架 roll/pitch，用车体中心线和激光线记录 yaw。

每个值独立量三次并记录原始读数。三次平移读数最大差超过 5 mm，或角度读数
最大差超过 0.3° 时，先解决基准点或支架重复性问题，不进入点云求解。

## 第二步：只启动相机并检查内部 TF

确保可选服务没有运行，避免第二个相机进程：

```bash
sudo systemctl stop car-depth-perception.service
source /opt/ros/humble/setup.bash
source /home/akun/workspace/Car_jetson/real_ws/install/setup.bash
ros2 launch launch_real realsense.launch.py
```

另开终端检查深度流和相机内参：

```bash
ros2 topic hz /camera/front_depth_camera/depth/image_rect_raw
ros2 topic echo /camera/front_depth_camera/depth/camera_info --once
ros2 run tf2_ros tf2_echo \
  front_depth_camera_link front_depth_camera_depth_optical_frame
```

最后一条必须能持续输出。这里看到的是 RealSense 内部变换，不是待求的车体安装
外参。

## 第三步：布置三个已知平面并录包

### 1. 水平地面

量出 `base_link` 原点到真实地面的竖直高度 `H_base`，因此：

```text
Z_ground = -H_base
```

清空相机前方约 0.6～2.0 m 范围，保留大面积平整哑光地面。

### 2. 正前竖直板

把标定板竖直放在车体正前方，板面与车体横向轴平行，即板面法向沿车体 `x`。
用角尺和激光线找正，并量出板面到 `base_link` 原点的法向距离 `X_front`。
建议分别在约 0.8 m、1.2 m、1.5 m 三个距离录制。

### 3. 车侧竖直板

把标定板放在视野左侧或右侧，板面与车体中心线平行，即板面法向沿车体 `y`。
量出其平面坐标 `Y_side`。板必须仍处于 D435i 深度视野中；若做不到，则保留
人工量测的 `y`，并明确标记“y 未经点云独立校验”。

每个布置稳定录制 20～30 秒，输出目录不能复用：

```bash
mkdir -p /home/akun/workspace/log/camera_extrinsic
ros2 bag record -o /home/akun/workspace/log/camera_extrinsic/ground_run01 \
  /camera/front_depth_camera/depth/image_rect_raw \
  /camera/front_depth_camera/depth/camera_info \
  /tf /tf_static
```

将目录名依次改为 `front_080_run01`、`front_120_run01`、
`front_150_run01`、`side_run01` 等。每个包旁边记录：

- `Z_ground`、`X_front` 或 `Y_side` 的实测值；
- 标定板的长宽、竖直度和找正方法；
- 相机序列号、车辆载荷、轮胎状态；
- 哪些画面区域属于目标平面；
- 三次人工量测的原始值，而不只保存平均数。

## 第四步：计算六自由度外参

从 `camera_info` 读取 `fx/fy/cx/cy`，把深度像素转换成光学坐标点：

```text
X = (u - cx) * depth / fx
Y = (v - cy) * depth / fy
Z = depth
```

只选取各标定平面的内部区域，避开板边、孔洞、反光和无效深度。对每个录包先用
RANSAC 拟合其深度平面，再联合优化 `base_link -> front_depth_camera_link`，使
变换后的点分别满足：

```text
ground: n=(0,0,1),  z=Z_ground
front:  n=(1,0,0),  x=X_front
side:   n=(0,1,0),  y=Y_side
```

优化应使用稳健损失，初值使用人工量测值，并把 RealSense 已发布的
`front_depth_camera_link -> front_depth_camera_depth_optical_frame` 变换包含在
链路中。最终输出必须是 `camera_link` 的 `x/y/z/roll/pitch/yaw`，不是 optical
frame 的结果。

本仓库当前没有把“自动外参求解器”冒充成已验证工具。现场完成上述录包和测量表
后，可基于这些原始证据增加离线求解脚本；没有平面真值和原始包时不能只凭当前
默认参数反推出真实外参。

## 第五步：用独立数据验收

不要用参与拟合的同一批点做最终验收。重新摆板并各录至少三次，检查：

1. 平地变换到 `base_link` 后，地面高度中位数与 `Z_ground` 的偏差不超过
   10 mm；0.8～1.5 m 之间的高度漂移不超过 10 mm。
2. 平地左右两侧高度差不超过 10 mm，且没有随距离持续增大的斜坡。
3. 正前板法向距离误差不超过 15 mm；不同距离算出的 yaw 差不超过 0.3°。
4. 侧板法向距离误差不超过 15 mm；点云求得的 `y` 与人工量测相符。
5. 三次冷启动后的外参复核结果稳定；明显超限时先检查支架、板面找正和
   `base_link` 物理定义，不通过调整坑洞阈值掩盖外参误差。

这些是为严格 5 cm 坑洞测试设置的工程初筛目标，不是 D435i 厂商精度声明。
当前低洼触发阈值为 35 mm，若外参和地面参考已有 15 mm 以上系统偏差，就会吃掉
5 cm 试件的大部分余量，因此不能放宽后直接进入坑洞验收。

## 第六步：回写与真实地面高度

将验收通过的六个参数回写到
`launch_real/launch/pothole_detection.launch.py` 的默认值。然后用最终外参计算真实
路面在 `base_link` 中的高度中位数，把它同时写入正式配置中的：

```text
ground_reference_z
roi_ground_z
```

不要沿用人工抬高试件使用的 `-0.71 m`。回写后重新构建并核对运行版本：

```bash
cd /home/akun/workspace/Car_jetson/real_ws
source /opt/ros/humble/setup.bash
colcon build --packages-select ground launch_real --symlink-install
source install/setup.bash
python3 scripts/verify_pothole_runtime.py
```

最后才使用正式默认配置做平地、开孔、盖孔以及 0.8/1.2/1.5 m、中央/左右位置的
静态回放和实测。外参通过不等于坑洞检测通过，两项证据必须分别保留。
