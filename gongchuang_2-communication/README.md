---
date created: 2026-11-14  11：56
date modified: 2026-12-06
---
# 项目说明
这是 2027 工创赛的上位机代码仓库 [Kristinblue/gongchuang_2](https://github.com/Kristinblue/gongchuang_2)
下位机代码在https://github.com/Kristinblue/gongc

这里主要用到单目RGB和陀螺仪的角度信息，定距定角度控制运动

## 一、环境说明
- 香橙派系统：Ubuntu Jammy ARM64 / ROS 2 Humble
- 电脑：Windows + WSL2 Ubuntu 22.04 / ROS 2 Humble
- 主要语言：C++ 和 Python

## 二、代码结构

```text
.
├─ src/                    ROS 2 功能包
│  ├─ action_pkg/          任务流程、搜寻追踪、抓取和转运
│  ├─ communication_pkg/   STM32 串口通信、动作指令和反馈
│  ├─ desktop_server_pkg/  HTTP 预览、任务状态和串口信息
│  ├─ robot_interfaces/    ROS 2 自定义消息
│  ├─ robot_launch/        节点启动与参数配置
│  ├─ tests_pkg/           追踪、搜寻抓取、相机、串口测试和采集
│  └─ vision_pkg/          相机采图、YOLO 推理、感知和安全区识别
├─ tools/
│  ├─ laptop_server/       Windows Qt 客户端源码
│  ├─ sim/                 仿真推流、场景裁剪与 ROS 接入
│  ├─ experiments/         安全区识别、搜寻策略等离线实验
│  ├─ car_model/           车体 CAD 和装配资料
│  ├─ discovery/           香橙派的地址上报与查询
│  ├─ legacy/              迁移前的 Python 源码
│  └─ logs/                按日期整理的开发和测试记录
└─ assets/models/          本地 RKNN / ONNX 权重
```

`build/`、`install/` 和 `log/` 是本地构建产物。模型权重和本地配置按机器管理。依赖安装和真机启动见[源码说明](src/README.md)。

香橙派根据物块和安全区识别结果规划动作，经串口交给 STM32 执行。Windows 客户端用于查看预览、阶段和串口信息。连接与调试见[客户端说明](tools/laptop_server/README.md)，电脑端联调见[仿真说明](tools/sim/README.md)。

`main` 的正式任务包含安全区转运。独立投放测试和初版转运调参目前在 [`exp/safety`](https://github.com/Kristinblue/gongchuang_2/tree/exp/safety)。

客户端仍用于调试验证。正式功能和分发等我审批后再继续。

## 三、文档说明
- 开头标注`hyf-docs`表明这是完全由hyf即主要作者写的，说明文档、思考、记录。
- 没标的一般是我和agent共同写的。
- 整个文件夹其实也是一个obsidian仓库（一个笔记本），md里面如果有**图片**，会被放到同目录下的assets

## 四、使用说明

在香橙派的仓库根目录执行 `bash tools/build.sh` 和 `bash tools/run.sh`，在 Windows 通过 SSH 转发打开 [预览](http://localhost:18080)。依赖安装、USB 摄像头设置和香橙派启动见[源码说明](src/README.md)。
