# YOLO 后处理与 50 Hz 采图

2026-12-06 晚（UTC+8），在独立的 `main` 工作区修改并在香橙派验证。正式任务、串口和车辆动作均未启动。

- YOLO 按原有置信度阈值先筛候选位置，只对通过阈值的位置做 DFL 框解码，再沿用原有的 NMS 排序和坐标还原。
- 默认 USB 采图改为 1280×720 MJPG、50 FPS，固定曝光 8 ms。这个曝光用于避免此前实测自动曝光时降到约 20 FPS。`robot.yaml` 中的 `exposure_100us` 可改为 0 使用自动曝光。启动脚本直接使用 YAML 里的采图参数，HTTP 预览上限约 10 FPS。
- 在 WSL 对同一输入比较新旧后处理 200 组，覆盖 6/9 个输出、FP16/FP32、全部保留和无候选。类别与分数一致，框坐标误差在 0.001 像素内。

## 香橙派验证

用板上现有的 `robot_interfaces` 和 `train6.rknn`，在临时工作区单独编译 `vision_pkg` 与 `robot_launch`。不传相机帧率或曝光覆盖参数，在隔离 ROS 域启动新配置，驱动回读为 MJPG、1280×720、50 FPS 和 8 ms。保持一个 HTTP 预览连接，用同机订阅端统计 40 秒。

| 项目 | 旧后处理 50 FPS 对照 | 新后处理 50 FPS |
| --- | ---: | ---: |
| 相机原图 | 50.00 Hz | 50.00 Hz |
| YOLO 输出 | 30.20 Hz | 40.23 Hz |
| 安全区处理 | 30.20 Hz | 40.23 Hz |
| 任务感知 | 30.20 Hz | 40.25 Hz |

测试画面没有有效安全区。此次验证覆盖采图和视觉处理频率。结束后释放相机并恢复原曝光，香橙派既有工作区保留原分支及本地修改。

## 关键命令

```bash
colcon build --base-paths src --packages-select vision_pkg robot_launch
bash tools/run.sh mode:=preview source:=usb model:=assets/models/train6.rknn
v4l2-ctl -d /dev/video20 --get-fmt-video --get-parm
v4l2-ctl -d /dev/video20 --get-ctrl=exposure_auto,exposure_absolute
ros2 topic hz /vision/detections
```
