# 红绿灯识别与导航联动第一版实施方案

> 文档版本：MVP v1
>
> 更新日期：2026-12-03
>
> 适用项目：`/home/akun/workspace/Car_jetson`
>
> 导航主机：`192.168.1.140`
>
> 识别主机：`192.168.1.150`

本方案只用于完成第一版功能联调：导航主机把前向相机画面发送到识别主机，识别主机输出红灯或绿灯。导航车到达红绿灯航点后，即使当前已经是绿灯也不立即通行；必须先在该航点观察到一次红灯，再观察到红灯之后出现的绿灯，才继续驶向下一个航点。

第一版不包含生产部署、安全加固、故障保护、性能优化和长期稳定性设计，不作为正式道路或无人值守运行方案。

## 1. 简单架构

```text
前向相机 /dev/front_traffic_camera
                │
                ▼
导航主机 .140：camera_sender
                │ TCP 5000，发送 JPEG 图像
                ▼
识别主机 .150：detector_service
                │ 接收图像并调用识别器
                ▼
TensorRT 红绿灯识别器
                │ RED / GREEN / UNKNOWN
                ▼
识别主机 .150：detector_service
                │ TCP 12345，发送 JSON 结果
                ▼
导航主机 .140：traffic_light_bridge
                │ ROS 2 /traffic_light/state
                ▼
NavigationManager
                │
                ├─ 尚未观察到 RED：GREEN 或 UNKNOWN 继续等待
                ├─ 收到 RED：记录已观察到 RED，继续等待
                ├─ 已观察到 RED：RED 或 UNKNOWN 继续等待
                └─ 已观察到 RED 后又收到 GREEN：发送下一个导航目标
```

各模块职责：

| 模块 | 所在设备 | 第一版职责 |
|---|---|---|
| `camera_sender` | `.140` | 打开前向相机，将图像编码为 JPEG 并发送到 `.150` |
| `detector_service` | `.150` | 接收 JPEG、调用识别器并发送识别结果 |
| `traffic_light_detector` | `.150` | 使用现有 TensorRT engine 输出 `RED`、`GREEN` 或 `UNKNOWN` |
| `traffic_light_bridge` | `.140` | 接收结果并发布 ROS 2 灯态话题 |
| `NavigationManager` | `.140` | 在 `type=2` 航点等待完整的 `RED → GREEN` 变化，之后继续下一个航点 |

启动方式采用“`.150` 服务开机自启，`.140` 导航统一启动”的方案：

```text
识别主机 .150 开机
    └─ systemd 自动启动 traffic-light-detector.service
         └─ detector_service 监听 TCP 5000 和 TCP 12345

导航主机 .140 执行 multi_map_navigation.launch.py
    ├─ 启动 camera_sender
    ├─ 启动 traffic_light_bridge
    └─ 启动 NavigationManager 及其他导航节点
```

`.140` 不通过 SSH 启动或停止 `.150` 的服务。`.150` 的 detector 由本机
systemd 独立管理；`.140` 的导航 launch 只管理本机的相机发送端、bridge 和
导航进程。导航 launch 退出时停止 `.140` 本地进程，`.150` 的 detector 服务
继续运行。

## 2. 最小接口设计

### 2.1 图像接口

连接方向：`.140 camera_sender → .150:5000 detector_service`。

每帧格式：

```text
4 字节 JPEG 长度（网络字节序）
N 字节 JPEG 数据
```

第一版参数：

| 参数 | 值 |
|---|---|
| 相机设备 | `/dev/front_traffic_camera` |
| 图像尺寸 | 请求 `1920×1080`，设备不支持时使用实际输出尺寸 |
| 图像格式 | MJPEG/JPEG |
| 发送端口 | `.150:5000` |
| 识别频率 | 先按实际处理能力运行 |

### 2.2 识别器接口

识别器输入为一帧 BGR 图像，输出为：

```python
{
    "state": "RED",       # RED、GREEN 或 UNKNOWN
    "confidence": 0.91,   # 识别置信度
    "bbox": [x1, y1, x2, y2]
}
```

第一版使用现有模型与现有 ROI/图像预处理代码。识别不到目标或结果不明确时输出 `UNKNOWN`。

### 2.3 结果接口

连接方向：`.140 traffic_light_bridge → .150:12345 detector_service`。

结果使用一行一个 JSON 的 TCP 文本消息：

```json
{"state":"RED","confidence":0.91,"bbox":[812,120,858,205]}
{"state":"GREEN","confidence":0.88,"bbox":[814,121,860,207]}
{"state":"UNKNOWN","confidence":0.0,"bbox":[]}
```

第一版只使用 `state` 参与导航逻辑，`confidence` 和 `bbox` 用于观察识别结果。

### 2.4 ROS 2 接口

`traffic_light_bridge` 发布：

| 项目 | 定义 |
|---|---|
| 话题 | `/traffic_light/state` |
| 类型 | `std_msgs/msg/String` |
| 数据 | `RED`、`GREEN`、`UNKNOWN` |

NavigationManager 订阅该话题并保存当前灯态。

### 2.5 航点接口

沿用现有 `multi_map_navigation_msgs/msg/Waypoint`：

```text
type=1：普通导航点
type=2：红绿灯等待点
type=3：充电点
type=4：地图切换点
```

第一版约定每个 `type=2` 点后必须存在一个普通导航点，作为观察到 `RED → GREEN` 后的下一个目标。车辆进入每个新的 `type=2` 航点时，都重新开始本航点的灯态变化判断，之前航点或到点前的识别结果不参与本次放行。

## 3. 实现步骤

### 步骤 1：确认现有识别器可用

1. 在 `.150` 使用现有 TensorRT engine 启动 `traffic-light-detector.service`。
2. 输入一张红灯图片，确认输出 `RED`。
3. 输入一张绿灯图片，确认输出 `GREEN`。
4. 输入无红绿灯图片，确认输出 `UNKNOWN`。
5. 固定第一版使用的 engine 路径、类别映射和置信度阈值。

完成结果：识别器能够通过 Python 接口处理单帧图像并返回统一结果字典。

### 步骤 2：实现 `.140` 相机发送端

在 `traficclight/traffic-light-main` 中增加入口：

```text
traffic_light_stream/camera_sender.py
```

实现内容：

1. 使用 OpenCV 打开 `/dev/front_traffic_camera`。
2. 连续读取图像。
3. 将图像编码为 JPEG。
4. 连接 `.150:5000`。
5. 按“4 字节长度 + JPEG 数据”发送每一帧。
6. 提供相机设备、目标 IP、端口和 JPEG 质量配置。
7. 将相机发送端作为普通进程加入
   `multi_map_navigation.launch.py`，由导航 launch 统一启动和停止。

完成结果：`.150` 的 `detector_service` 能够持续收到并解码可正常打开的 JPEG。

### 步骤 3：实现 `.150` 图像接收与推理

状态：已完成，并已并入正式联调入口 `traffic_light_stream.detector_service`。

正式入口：

```text
traffic_light_stream/detector_service.py
```

实现内容：

1. 监听 TCP 5000。
2. 按图像接口读取完整 JPEG。
3. 使用 OpenCV 解码为 BGR 图像。
4. 调用 `traffic_light_detector`。
5. 将本帧的 `state/confidence/bbox` 直接发送给结果连接。
6. 在终端打印当前灯态，便于第一版联调。

完成结果：`.140` 相机画面能够在 `.150` 上连续完成推理并输出灯态。

### 步骤 4：实现 `.150` 结果服务

状态：已完成。`detector_service` 同时提供 TCP 5000 图像入口和 TCP 12345 NDJSON 结果服务。

`detector_service.py` 创建并管理独立的 `ResultServer` 线程，监听 TCP 12345；推理线程不被结果客户端阻塞。

实现内容：

1. 接受 `.140` bridge 的连接。
2. 每次产生新识别结果时生成一行 JSON。
3. 将 JSON 和换行符发送给 bridge。
4. 字段只包含 `state`、`confidence` 和 `bbox`。

完成结果：`.140` 使用简单 TCP 客户端能够持续看到 `.150` 输出的识别结果。

### 步骤 5：实现 `.140` ROS 2 bridge

状态：已完成。正式节点已接入 `multi_map_navigation` 包、导航配置和
`multi_map_navigation.launch.py`；本步骤不保留源码快照或临时测试程序。

正式入口：

```text
multi_map_navigation/traffic_light_bridge.py
```

实现内容：

1. 在独立网络线程中连接 `.150:12345`，不阻塞 ROS executor。
2. 按 NDJSON 协议处理 TCP 拆包、粘包和多行结果。
3. 严格校验 `state`、`confidence` 和 `bbox` 三个字段。
4. 发布 `/traffic_light/state`，QoS 为 `KEEP_LAST(1)`、`RELIABLE`、
   `VOLATILE`。
5. 启动、断线、非法消息或结果超时均发布 `UNKNOWN`。
6. 断线后使用有上限的指数退避自动重连。
7. 将节点加入 `setup.py`、`navigation_config.yaml` 和导航 launch 文件。
8. bridge 进程异常退出时关闭导航 launch，避免继续使用最后一次灯态。

验证结果：正式包构建和安装入口通过；临时集成测试验证了拆包、协议
校验、`RED → GREEN → UNKNOWN` 超时降级及断线重连后恢复 `RED`，通过后
临时测试程序已删除。

完成结果：运行以下命令可以看到灯态：

```bash
ros2 topic echo /traffic_light/state
```

### 步骤 6：接入 NavigationManager

状态：已完成。正式状态机已直接接入 `navigation_manager.py`，未创建步骤六
源码快照、临时节点或副本；配置和永久回归测试一并纳入正式包。

修改：

```text
multi_map_navigation/multi_map_navigation/navigation_manager.py
```

实现内容：

1. 订阅 `/traffic_light/state`。
2. 增加 `current_traffic_light_state` 成员。
3. 到达 `type=2` 航点时不再直接增加航点索引。
4. 设置 `waiting_for_green=True`、`red_seen_since_arrival=False`，并停留在当前航点。
5. 等待期间收到 `RED` 时，将 `red_seen_since_arrival` 设置为 `True`，但仍停留在当前航点。
6. 收到 `GREEN` 时：
   - 如果 `red_seen_since_arrival=False`，说明这是车辆到点时已经存在的绿灯，继续等待；
   - 如果 `red_seen_since_arrival=True`，说明已经观察到本航点的 `RED → GREEN` 变化，此时：
     - 清除等待标志；
     - 将 `red_seen_since_arrival` 恢复为 `False`；
     - 当前航点索引加一；
     - 调用现有逻辑发送下一个导航目标。
7. 收到 `UNKNOWN` 时保持等待，并且不修改 `red_seen_since_arrival`。
8. 每次进入新的 `type=2` 航点时都将 `red_seen_since_arrival` 重新设置为 `False`，不能沿用到点前或上一个航点记录的红灯。
9. 使用导航任务代次、航点索引和航点对象组成等待上下文；旧任务、故障后或
   重规划前的迟到灯态不能推进当前任务。
10. 最终航点为 `type=2`，或 `type=2` 后不是普通 `type=1` 出口点时，按
    路线错误进入现有故障处理，不把非法路线当作导航完成。
11. 等待状态在任务替换、定位降级、导航完成、栈故障和清理失败路径中统一
    失效；重复或并发 `GREEN` 最多推进一次航点索引。

第一版状态逻辑：

```text
普通航点到达
    └─ 按现有逻辑继续

红绿灯航点到达
    │
    ├─ 初始化：red_seen_since_arrival = False
    │
    ├─ GREEN / UNKNOWN → 保持等待
    │
    └─ RED → red_seen_since_arrival = True，保持等待
                         │
                         ├─ RED / UNKNOWN → 保持等待
                         └─ GREEN → 前往下一个航点
```

验证结果：新增正式永久测试
`test/test_traffic_light_navigation.py`，覆盖初始绿灯、到点前红灯、
`RED → UNKNOWN → GREEN`、非法状态、重复/并发绿灯、任务代次失效、每个
新红绿灯点重新等待以及非法出口路线，共 11 项全部通过；与相关导航故障、
清理、重规划和地图一致性回归合跑为 156/156 通过，正式 ROS 2 包构建通过。

完成结果：NavigationManager 不再跳过 `type=2` 点；车辆到点时已有绿灯不会立即放行，只有在到点后完整观察到一次 `RED → GREEN` 变化才继续导航。

### 步骤 7：让路线包含红绿灯点

检查并修改 `route_planner.py`、MQTT 路线转换和任务入口：

1. 保留路线中的 `type=2` 航点。
2. 不把 `type=2` 当成普通点删除或过滤。
3. 准备一条只包含“起点 → 红绿灯点 → 出口点 → 终点”的联调路线。

完成结果：NavigationManager 收到的 `/waypoint_list` 中能够看到 `type=2`。

### 步骤 8：统一启动方式

状态：实现与启动链路验证已完成。`.150` 的 systemd 服务已安装、启用并保持运行；`.140` 的
`multi_map_navigation.launch.py` 已统一托管 `camera_sender` 和
`traffic_light_bridge`，退出 launch 时两个本地进程随之结束。启动链路在
2026-12-03 使用真实 `/dev/front_traffic_camera` 和 `.150` detector 完成验证。
由于 `.150` 服务部署前已经正常运行，本次没有重启 Jetson；开机冷启动验证仍留在步骤 9。

#### 8.1 `.150` 配置 detector 开机自启

在 `.150` 上安装并启用现有 systemd 服务：

```bash
cd /opt/traffic-light/current/source
sudo bash scripts/install_detector_service.sh
sudo systemctl enable --now traffic-light-detector.service
```

服务定义使用：

```text
deploy/traffic-light-detector.service
```

服务启动 `traffic_light_stream.detector_service`，监听：

| 端口 | 用途 |
|---|---|
| TCP 5000 | 接收 `.140` 发送的 JPEG 图像 |
| TCP 12345 | 向 `.140` 输出识别结果 |

`.150` 每次开机后由 systemd 自动启动该服务，不需要 `.140` 通过 SSH 或
远程命令触发。首次部署以及修改服务文件后，可在 `.150` 本机检查：

```bash
systemctl is-enabled traffic-light-detector.service
systemctl is-active traffic-light-detector.service
```

完成结果：`.150` 重启后无需人工登录，`traffic-light-detector.service` 自动
进入运行状态。

本次实际检查：服务为 `enabled`、`active`，主进程 PID `1001`，TCP 5000 和
12345 均处于监听。服务在部署操作前已经运行，因此没有为此专门重启 `.150`；
自动开机行为需在步骤 9 的重启检查中最终确认。

#### 8.2 `.140` 将红绿灯本地进程加入导航 launch

修改：

```text
multi_map_navigation/launch/multi_map_navigation.launch.py
```

统一加入以下两个进程：

1. `camera_sender`：普通 Python 进程，使用 launch 的 `ExecuteProcess` 或已安装
   的可执行入口启动，读取 `/dev/front_traffic_camera` 并连接 `.150:5000`。
2. `traffic_light_bridge`：ROS 2 节点，继续使用 launch 的 `Node` 启动，连接
   `.150:12345` 并发布 `/traffic_light/state`。

相机发送端运行时需要的配置为：

```yaml
traffic_light:
  camera_device: /dev/front_traffic_camera
  detector_host: 192.168.1.150
  video_port: 5000
  result_port: 12345
  jpeg_quality: 85
  width: 1920
  height: 1080
  fps: 30
```

正式配置文件为：

```text
multi_map_navigation/config/traffic_light.yaml
```

`traffic_light_config` 和 `traffic_light_source_dir` 可作为 launch 参数覆盖；默认
分别使用已安装的上述配置，以及
`/home/akun/workspace/Car_jetson/traficclight/traffic-light-main`。相机发送端通过
`--config` 读取配置，命令行中的单项参数仍可用于诊断时覆盖。

模型路径、置信度和 ROI 属于 `.150` 的 detector 服务配置，不由 `.140` 的
导航 launch 传递。

完成结果：操作人员在 `.140` 只执行一次导航 launch 命令，即可启动本机的
`camera_sender`、`traffic_light_bridge` 和全部导航节点；launch 退出时一并
结束这两个本地进程。

#### 8.3 整体启动顺序

1. `.150` 开机，systemd 自动启动 `traffic-light-detector.service`。
2. 确认 `.150` 已进入运行状态后，在 `.140` 执行：

   ```bash
   ros2 launch multi_map_navigation multi_map_navigation.launch.py
   ```

3. 该 launch 在 `.140` 启动 `camera_sender`、`traffic_light_bridge` 和导航系统。
4. 下发包含 `type=2` 的测试路线。

本方案不在 `multi_map_navigation.launch.py` 中执行 SSH，也不在导航退出时停止
`.150` 服务。

### 步骤 9：完成第一版功能联调

按以下顺序检查：

1. 重启 `.150`，不人工执行启动命令，确认
   `traffic-light-detector.service` 自动运行。
2. 在 `.140` 只执行 `multi_map_navigation.launch.py`，确认
   `camera_sender`、`traffic_light_bridge` 和导航节点全部启动。
3. `.150` 能看到持续输入的相机画面。
4. 红灯画面下 `.150` 输出 `RED`。
5. 绿灯画面下 `.150` 输出 `GREEN`。
6. `.140` 的 `/traffic_light/state` 与 `.150` 输出一致。
7. 让车辆或仿真在画面为 `GREEN` 时到达 `type=2` 点，确认 NavigationManager 不发送下一个目标。
8. 保持 `GREEN` 一段时间，确认仍不发送下一个目标。
9. 将画面切换为 `RED`，确认 NavigationManager 记录已经观察到红灯，但仍不发送下一个目标。
10. 将画面从 `RED` 再切换为 `GREEN`，确认 NavigationManager 此时发送下一个目标。
11. 车辆或仿真到达后续普通航点，任务按现有逻辑完成。
12. 退出 `.140` 的导航 launch，确认 `.140` 的相机发送端和 bridge 已结束，
    `.150` 的 detector 服务仍保持运行。

以上十二项全部跑通，即认为第一版基本功能实现完成。
