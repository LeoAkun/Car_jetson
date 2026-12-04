# 固定相机的小坑与下行边缘室内验证

正式测试前必须先完成
[`docs/CAMERA_EXTRINSIC_CALIBRATION.md`](docs/CAMERA_EXTRINSIC_CALIBRATION.md)
中的相机外参与真实地面高度标定。仅凭水平地面不能唯一求出完整六自由度外参。

本模块使用车上前向深度图建立局部高度图。当前验证目标是长、宽约
20～30 cm、深度不小于 5 cm 的小坑，并保留 15 cm 方坑作为边界试件。
检测目标尺寸不能直接当成车辆“不会受困”的保证；轮胎变形、载荷、坑沿、
驱动能力和底盘离地间隙仍需要整车试验确认。

以下方法不需要移动相机，也不需要让小车驶上平台。小车始终停在室内原地面，
只在车前放置不承载车辆的几何模型。它可以验证相机观测、地面选择、坑底与
危险上沿算法，但不能替代真实路面避坑和制动距离验收。检测结果尚未接入导航。

当前尺度配置为 2.5 cm 栅格、深度图每 2 像素采样、每格至少 2 个点，
低洼触发阈值为 3.5 cm，给 5 cm 试件保留测量误差余量。阈值不是测量精度，
也不表示精确区分 4.9/5.0 cm。上沿要求至少 12 cm 的横向连续证据、
近侧连续支撑和连续三帧确认；`confidence` 是规则评分，不是标定的概率。
三帧匹配使用车体坐标，没有里程计补偿，本轮按静止采集验证。

## 试件与摆放

建议制作一张约 120 × 100 cm 的水平哑光面板，板面距室内原地面约 15 cm。
用稳定支架支撑，在中央更换 30 × 30、20 × 20、15 × 15 cm 的方形开孔盖板，
孔下放置可调底板，分别低于上表面 5 cm、10 cm。孔口尺寸均指净开口，深度
从上表面量到坑底，不包含盖板厚度。板面不承载小车或人员。

- 先用完整平板或盖上同材质平盖，建立无坑对照，再打开孔口。
- 上表面与坑底均使用哑光、有适量纹理的材料；首轮避免透明、镜面和水面。
- 孔周围应留出至少 20～30 cm 的连续上表面供地面拟合。支架、板侧面和
  面板外侧地面不应进入试验用平面区域。
- 相机保持实车外参不变。移动轻型试件或改变整车静止位置来改变距离，
  不修改 TF 去“抬高”相机。
- 首轮让镜头到孔口近沿的水平距离约 0.8～1.0 m，检查深度图后再扩展到
  1.2 m、1.5 m。每个距离分别摆在车身正前和左右轮轨迹方向。

面板可按现场视野缩放，但不能缩得只剩坑口周围一圈窄边。模型成功与否取决于
原始深度是否能看到足够的上表面及孔内几何，而不是仅看 RGB 或 RViz 外观。
例如板高 15 cm、镜头距孔口近沿 1 m 时，若相机原先距原地面约 67.5 cm，
模型板近沿大约遮住 5 cm 深坑的 9.5 cm 坑底，或 10 cm 深坑的 19 cm 坑底。
20 cm 方孔深 10 cm 时可见坑底可能很少，应分别检查坑底检测与上沿检测，
不能把坑底不可见直接解释为所有检测分支失败。

### 下行边缘试件

将上述上面板的远端作为台阶上沿，低板置于其后，分别低 5 cm、10 cm；
然后移走低板，检查上沿后方的自然遮挡区。室内原地面通常仍会在更远处被看到，
因此“移走低板”不等于没有任何下层回波。必须查看原始深度，记录实际可见与
不可见范围，不能仅因高度图中没有格子就宣称通过了无底部回波测试。

不要将平地上的黑纸、遮盖相机或删除深度数据当作真实台阶成功案例。这些可以
用作传感器失效与误报对照。若场地有真实下行台阶，可以让车停在原有上层地面、
靠固定隔挡限制车轮移动，仅采集数据；无需建设承车平台，也无需实际驶下台阶。

## 模型参数与真实地面参数必须分开

升高的模型板不是车辆实际所在路面。测试时需要把模型板选择为算法参考平面，
并将 ROI 限制在试件上，避免算法把周围室内原地面当成大坑。不要修改正式相机
外参或正式地面高度来适应模型。抬板 15 cm 也会让相机离参考面近 15 cm，
因此模型中的最远检出距离与遮挡比例不能直接当成实际路面的指标。

默认配置中的实车地面参考为 `base_link.z = -0.670 m`。如果现场确认该值正确，
且模型板比室内原地面高 0.150 m，则板面参考值为：

```text
模型板 ground_reference_z = -0.670 + 0.150 = -0.520 m
5 cm 坑底                = -0.570 m
10 cm 坑底               = -0.620 m
室内原地面               = -0.670 m
```

这些数值须以实测为准。启用 `ground_reference_enabled` 后，
`ground_reference_z` 用于选择上层参考地面，
`ground_reference_tolerance` 限制允许偏离参考高度的范围；不能放宽到同时允许
坑底成为上层地面。模型试验应关闭 `auto_roi_from_camera`，手动设置 `x/y` 区域，
或同步正确设置模型板对应的自动 ROI 参考高度。手动 ROI 更便于重复比较。

`x/y` 坐标采用 `base_link`，不是从镜头量起的距离。当前相机安装配置的前向
平移约 0.470 m，因此镜头前 1 m 的近沿约在 `base_link.x = 1.470 m`；实际需要
结合 TF 和深度点云确认。ROI 应包含孔口、近侧上表面及远侧上表面，并避开模型
外边缘。不能让孔口位于检测 ROI 的边界，否则会混淆视野边界与真实路面终止。

例如测试上述 15 cm 高的板及 5/10 cm 深坑，可使用约 `z_min=-0.640`、
`z_max=-0.460 m`，保留板面和两种坑底、排除原地面。此高度裁剪仅适用于这个
模型，不能用于声称算法能识别真实无回波台阶；边缘后方观测必须同时检查原始
深度。上沿射线分支使用原始深度，室内原地面即便在高度图的 `z` ROI 之外，
仍可作为实际低侧回波，不能通过高度裁剪把它变成“未知”。测试结束后恢复实车
地面参数。

提供了完整示例配置 `config/pothole_detector_indoor.yaml`：板面参考高度
`-0.520 m`、容差 `0.030 m`、关闭自动 ROI、`x=0.90～2.00 m`、
`y=-0.50～0.50 m`、`z=-0.640～-0.460 m`。这些数值不保证适合现场板的位置；
上板须覆盖所选 ROI 所需的可见上表面，缩小 ROI 避开非目标板沿和支腿。

在相机与现有实车 TF 已运行、且没有其他检测节点时，从已构建并加载的新版本
工作空间启动：

```bash
source /opt/ros/humble/setup.bash
source /home/akun/workspace/Car_jetson/real_ws/install/setup.bash
ros2 launch ground pothole_detector.launch.py \
  params_file:=/home/akun/workspace/Car_jetson/real_ws/src/perception/ground/config/pothole_detector_indoor.yaml
```

此 launch 只启动检测器，不启动相机、不发布安装外参、不启动导航。
若环境还安装了 `sensor/real_ws` 下的同名 `ground` 包，需确认
`ros2 pkg prefix ground` 指向本次构建的 `Car_jetson/real_ws/install/ground`。
如果缺少相机到车体的 TF，应使用实车已有外参启动方式补齐，不能为模型板修改
外参。回放同一录包时，命令增加 `use_sim_time:=true`。

## 输出含义

| 话题 | 含义 |
| --- | --- |
| `/pothole_detections` | 通过高度图过滤的当前帧坑洞栅格点云 |
| `/potholes`、`/pothole_markers` | 坑洞中心/半径消息和可视化 |
| `/dropoff_detections` | 独立上沿点云，含 `x/y/z/confidence/width/depth_known/drop`；`z` 为上沿平面高度 |
| `/dropoff_markers` | 上沿可视化 |
| `/pothole_status` | JSON 字符串，含 `state`、`reason` 和计数 |

`depth_known=1` 表示有低侧回波支持落差估计；`depth_known=0` 时 `drop=-1`，
表示未知，不能把 `-1` 解释为负一米深。低侧不可见的上沿输出是疑似危险边缘，
不是已测量出台阶深度。`/dropoff_detections` 的原始射线观测与高度图坑底分支
分开，不要求坑内存在有效高度栅格。

状态可为 `unavailable`、`observing`、`suspected_dropoff`、`detected_pothole`。
`observing` 只表示本帧正在观测，不能解读为“路面安全”；数据不足与无法判断
应结合 `reason` 处理。有效检测帧会经 bridge 转成坑洞 costmap 障碍；检测状态本身不直接
控制车辆，且 `observing` 不能用作车辆行驶安全证明。
`pit_quality_reject` 保留坑底分支的数据质量拒绝原因；即使该分支数据不足，
近侧地面仍可被本帧验证时，上沿分支可以独立报警。若近侧支撑也不足则无法判断。
`source_stamp_seconds` 为最近输入深度时间，`stamp_seconds` 为状态生成时间，
录包可用两者检查延迟。反复收到旧帧时仍需检查源时间，不能只看状态在刷新。

## 导航桥接与正式启动集成

`pothole_nav_bridge` 将检测器输出配对后转换为Nav2近场虚拟障碍点，并发布健康状态。
正式 Navigation2 launch 与 D435i、检测器和该桥接节点一起启动。坑洞感知是非阻断功能：
Navigation2 的启动成功条件和 `cmdvel_to_ecu` 的运动输出不依赖
`/pothole_navigation_ready`。ProcessManager 只用该心跳控制局部、全局两张 costmap
中的可选 `pothole_layer`：收到新鲜 `true` 后启用图层，收到 `false` 或心跳超时后
关闭并清理坑洞层的历史影响范围；传感器、检测器或桥接故障不会因此停止导航任务。

独立测试时可在车辆静止、Navigation2停止后运行：

```bash
ros2 run ground pothole_nav_bridge --ros-args \
  -p health_timeout_sec:=0.5
```

桥接输入为 `/pothole_detections`、`/dropoff_detections` 和
`/pothole_status`，输出为：

| 话题 | 含义 |
| --- | --- |
| `/pothole_nav/marking` | 当前完整检测帧在近场 ROI 内的虚拟障碍点 |
| `/pothole_nav/clearing` | 上一条实际 marking 的原点和原始 header，用于清除坑洞层中的旧观测 |
| `/pothole_navigation_ready` | 5 Hz、reliable、volatile 的桥接健康心跳 |

状态 JSON 的浮点源时间与两个点云的整数纳秒时间允许最多 `1 us` 的序列化误差，
不允许跨检测帧匹配。同一源帧最多处理一次；重复消息和晚到的旧帧不会重复更新
障碍。三个话题组成完整有效帧后才允许清除：

- `observing` 必须对应两个空点云，表示当前近场没有检测结果；
- `detected_pothole` 必须有非空坑洞点云；
- `suspected_dropoff` 必须有非空落差点云，同帧坑洞点会一并发布；
- 原始危险点非空但经过 `x=0.6～1.8 m、y=-0.6～0.6 m` 过滤后为空，
  表示当前导航 ROI 无危险，可清除上一帧 ROI 障碍；
- `unavailable`、损坏点云、状态/数据矛盾或未配对空点云均不能清除旧障碍。

`unavailable` 一到达便将 ready 置为 false，不等待点云。默认
`health_timeout_sec=0.5`，按本机单调接收时间计算，旧录包的源时间不会造成即时
超时。恢复必须收到下一组完整有效数据；单独收到状态或点云不算恢复。

bridge 的有效数据超时为 `0.5` 秒；ProcessManager 使用
`navigation_config.yaml` 中的 `pothole_ready_timeout_sec`（当前 `0.75` 秒）判断 ready
心跳是否新鲜。该超时只影响坑洞图层，不会触发导航启动失败、任务故障上报或 ECU 停车。
关闭图层时，ObstacleLayer 以最多约 `4 m × 4 m` 的局部块逐次清理曾受坑洞观测影响的
范围，再由 costmap 正常重合成该区域；图层重新启用要等清理完成，并等待新观测参与更新。
因此启停切换仍需在目标工控机和正式地图上测量 costmap 更新耗时；不能仅凭隔离单元测试
断言没有性能尖峰。

旧版静态代价地图隔离测试曾发现 clearing 射线会把全局未知格改为 free；当前
`preserve_unknown_on_free` 已在插件单元测试中验证 free 不覆盖 unknown，lethal 坑洞仍可
覆盖 unknown。完整实车静态验收、正式大地图负载以及历史 TF 超出默认缓存后的清理行为，
仍须按 Nav2 集成测试记录复测。

## 采集步骤

1. 小车静止、禁用驱动，确认没有其他导航节点在控制车辆。只启动相机、有效 TF
   与一个检测节点，避免重复发布同一静态 TF 或重复运行检测节点。
2. 检查深度话题、内参、相机到 `base_link` 的 TF；使用正式配置先录平整原地面
   对照，再切换专用模型参数。确认地面拟合确实落在模型上板。
3. 对同一模型位置，依次录制完整盖板、30 cm 方孔、20 cm 方孔、15 cm 方孔，
   每种先 5 cm 深，再 10 cm 深。每次静置约 20 s，重复至少三次。
4. 重复不同距离及左右位置。每条录包记录孔口尺寸、深度、板高、孔口坐标、
   材料、照明和使用的完整参数文件。
5. 独立进行上沿试验：低侧可见、低侧被近沿自然遮挡、移走低板等情形分别录制。
   既检查能否标出上沿，也检查是否把平板外缘、视野边界和反光无回波误当成坑。

启用 `publish_debug_images`、关闭 `debug_view` 可在无桌面环境下发布调试图。
从原始深度、地面掩码、坑底掩码、边缘掩码、拒绝原因与最终结果逐级检查，
不要仅以最终点云为空判断“没有坑”。

录包至少保留以下话题：

```bash
ros2 bag record -o /tmp/pothole_20cm_depth5cm_run01 \
  /camera/front_depth_camera/depth/image_rect_raw \
  /camera/front_depth_camera/depth/camera_info \
  /tf /tf_static \
  /potholes /pothole_markers /pothole_detections \
  /dropoff_detections /dropoff_markers /pothole_status \
  /height_map/depth_diff_image \
  /height_map/pothole_mask \
  /height_map/pothole_candidate_mask \
  /height_map/pit_bottom_mask \
  /height_map/negative_edge_mask \
  /height_map/unknown_hole_mask \
  /height_map/ground_like_mask \
  /height_map/pothole_rejection_debug
```

每次使用不同输出目录，保留原始参数副本。回放时先停止硬件检测节点与相机，
检测节点开启 `use_sim_time`，仅回放输入话题，避免把录下的旧检测结果与本次
新结果混在一起：

```bash
ros2 bag play /tmp/pothole_20cm_depth5cm_run01 --clock --topics \
  /camera/front_depth_camera/depth/image_rect_raw \
  /camera/front_depth_camera/depth/camera_info /tf /tf_static
```

## 如何判断结果

| 检查项 | 本轮应记录的证据 |
| --- | --- |
| 可观测性 | 原始深度能否稳定分辨上表面、孔口和坑底；不可见区在哪里 |
| 5 cm 小坑 | 20/30 cm 试件是否持续检出，边缘位置是否与实物吻合 |
| 15 cm 边界 | 有效点数、通过过滤的比例、漏报最长持续时间及最远距离 |
| 上沿 | 下层局部不可见时是否仍报告危险/疑似边缘，而不是要求坑底点 |
| 误报 | 完整平板、普通室内地面、视野边界、反光或缺失深度是否被混淆 |
| 性能 | 输入与输出时间戳、处理帧率、连续无结果时间、检测延迟 |

本轮先收集这些指标，不因少数静态成功画面宣布可靠。尤其要区分：确认为低于
参考地面的坑底、存在上层支撑终止但低侧未知的疑似危险边缘、没有足够有效数据
而无法判断。仅凭深度缺失无法证明一定是台阶。
8 cm 方坑不属于当前能力保证范围，不能将 15 cm 试件成功外推为 8 cm 成功。

坑洞层已经接入 Navigation2，但当前定义为非阻断：检测不可用时导航仍会继续，不能把坑洞
检测当成车辆防陷或主动停车安全功能。模型试验完成后仍需在真实路面或已有下行台阶上做
静态验证，并记录图层保留/清理表现与发现距离；不要求也不建议通过把车辆驶入试件来判断算法是否成功。

可以把以下数值作为本轮室内初筛标准：20/30 cm 方孔、5 cm 深，每个位置静置
20 s、重复三次，摆放稳定后的有效输入帧检出比例至少 95%，最长连续漏报不超过
0.5 s；完整哑光板累计观察 60 s，不出现持续报警。上沿试件要求标记落在实物
近侧上沿附近（先以 5 cm 位置误差为目标），低侧未知时不能输出虚构深度。
同时报告无法判断的比例，不能把它们删掉后仅统计成功帧。以上是初筛目标，
不是整车防陷或导航安全标准；任一项未达到时保留录包，定位采样、遮挡或误判。

## 软件回归

```bash
source /opt/ros/humble/setup.bash
cd /home/akun/workspace/Car_jetson/real_ws
ROS_DOMAIN_ID=231 ROS_LOCALHOST_ONLY=1 PYTHONDONTWRITEBYTECODE=1 \
  python3 -m pytest -p no:cacheprovider -q src/perception/ground/test
colcon build --packages-select ground
```

回归使用针孔射线渲染，包括方坑底面和内壁遮挡，再运行完整采样、栅格与消息
回调；另覆盖不可见下层、实际低面超出高度 ROI、数据失效及超时。它们验证软件
行为，不包含 D435i 的真实噪声、材质响应或 Jetson 上的处理延迟。
