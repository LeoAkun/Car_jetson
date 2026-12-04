# 红绿灯 detector 正式联调服务

`traffic_light_stream.detector_service` 是 `.150` 上后续联调使用的统一服务入口，不是有限帧测试程序。

同一个进程提供两条 TCP 链路：

- `0.0.0.0:5000`：接收 `.140` 发来的“4 字节网络序长度 + JPEG”图像帧；
- `0.0.0.0:12345`：接受一个 navigation bridge 客户端，并以 NDJSON 持续发送识别结果。

每条结果只包含以下三个字段：

```json
{"state":"RED","confidence":0.91,"bbox":[812,120,858,205]}
```

`state` 只能是 `RED`、`GREEN` 或 `UNKNOWN`。坏 JPEG、没有有效检测以及视频连接断开均输出规范化的：

```json
{"state":"UNKNOWN","confidence":0.0,"bbox":[]}
```

结果客户端不会阻塞推理线程：客户端较慢时只保留尚未发送的最新结果；没有客户端时结果会被丢弃，客户端连接后从下一帧开始接收。

## 直接启动

在 `.150` 的发布目录执行：

```bash
python3 -m traffic_light_stream.detector_service \
  --config deploy/traffic_light.json \
  --host 0.0.0.0 \
  --video-port 5000 \
  --result-port 12345
```

程序启动时先校验 engine 路径及 SHA-256，校验失败不会开放业务端口。`SIGINT` 和 `SIGTERM` 会关闭两个监听端口并结束结果线程。

## systemd 联调运行

正式联调单元为 `deploy/traffic-light-detector.service`，使用单版本目录：

```text
/opt/traffic-light/current/source
/opt/traffic-light/model/traffic_light-s2tld-nms-fp16-20261203.engine
```

当前正式模型为 S²TLD 五类 YOLO11n 的 TensorRT FP16/NMS 导出版本，张量契约为
`images FP32 [1,3,640,640] -> output0 FP32 [1,300,6]`。服务只将类别
`0=red` 映射为 `RED`、`2=green` 映射为 `GREEN`；`yellow`、`off` 和
`wait_on` 均安全降级为 `UNKNOWN`。

确认上述目录内容正确后安装并启动：

```bash
sudo scripts/install_detector_service.sh
sudo systemctl enable --now traffic-light-detector.service
systemctl status traffic-light-detector.service
journalctl -u traffic-light-detector.service -f
```

安装脚本只安装单元并刷新 systemd，不会更新程序或模型，也不会自动启动服务。

## 导航主机相机发送端

`.140` 的 `multi_map_navigation.launch.py` 以普通子进程方式启动发送端，并在
launch 退出时一并停止。发送端从导航包安装的 `config/traffic_light.yaml`
读取相机设备、`.150` 地址、端口、JPEG 质量、分辨率和帧率：

```bash
python3 -m traffic_light_stream.camera_sender \
  --config /path/to/traffic_light.yaml
```

`--device`、`--host`、`--port` 等命令行参数优先于配置文件，供单次诊断使用。
正常运行不需要也不会通过 SSH 启停 `.150` 服务。

## 验证

本地协议与双端口联动测试：

```bash
python3 -m unittest discover -s tests -v
```

板端还需分别确认 5000/12345 监听、真实相机持续推理、bridge 断线重连，以及真实 `RED`/`GREEN` 样本输出。
