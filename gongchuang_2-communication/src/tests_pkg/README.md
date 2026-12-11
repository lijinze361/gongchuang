# 单项测试

单项测试节点放在 `tests_pkg/nodes/`，目前有摄像头测试和追踪测试，追踪测试对应原工程 `tests/single_tests/approach_test.py`。参数同样在 [robot.yaml](../robot_launch/config/robot.yaml)，按节点分组。

## 追踪（track_test_node）

`track_test_node` 对应原工程的单项追踪测试，每帧选指定颜色中底边中心离参考点最近的物块，输出左右和前后像素误差以及是否在死区内。

在香橙派仓库根目录编译后运行。默认只输出误差，不接串口：

```bash
bash tools/build.sh
bash tools/run.sh track color:=orange dx_thres:=20 dy_thres:=20
```

`color` 可用 `orange`、`blue`、`green`、`black`。长期默认值可以改 `robot.yaml` 里的 `track_test_node.ros__parameters.color`。测试已启动时，在加载 ROS 环境和工作区的终端运行 `ros2 param set /track_test_node color green`，下一帧就会按新颜色选目标。

另开一个派上的终端查看输出：

```bash
source /opt/ros/humble/setup.bash
source install/local_setup.bash
ros2 topic echo /track_test/error
```

追踪预览默认在画面内画出原图像素误差 `(Δx, Δy)`，向零截断为整数显示。Δx 是物块框底边中点相对参考点的水平偏差，向右为正。Δy 是相对参考点的竖直偏差，向下为正。无目标时界面显示「未看到目标」，终端消息的 `target_visible` 为 `false`。候选框可查看 `/track_test/target`。

`dx_thres` 和 `dy_thres` 默认各为 20 px。只有 `abs(Δx) < dx_thres` 且 `abs(Δy) < dy_thres` 时，画面才显示在死区内。画面和 `/track_test/error` 继续显示原始误差。 正式任务使用同一个死区判定，在标准相机角度下连续确认到位后进入抓取。

运行中可用 `ros2 param set /track_test_node dx_thres 25` 和 `ros2 param set /track_test_node dy_thres 15` 分别调整。实车模式用 `ROS_DOMAIN_ID=0`，模拟串口用 `ROS_DOMAIN_ID=27`。`ros2 param set` 只改当前运行的节点。调好后把值写到 `robot.yaml` 的 `task_node.ros__parameters.trans`。追踪测试和正式任务下次启动都会读取这两个值。参考点同样共用 `task_node.ros__parameters.point`，标准相机角度共用 `trans.search_camera_1`。可为单次追踪测试传 `dx_thres:=25 dy_thres:=15`。

给启动命令加 `uart:=/dev/ttyS6` 可自动设置标准搜寻俯角（默认 30°，相对于水平向下）。追踪测试收到舵机稳定后拍摄的新检测帧即开始测量。需要改启动角度时，编辑 `robot.yaml` 中的 `task_node.ros__parameters.trans.search_camera_1`。

仓库使用 `--symlink-install`。如果只改已有 Python 文件，且安装入口仍链接到源码，保存后重启节点即可。改 Python 里的参数默认值时，检查 `robot.yaml` 是否给同一参数设置了值。若改了消息定义、C++、包依赖或节点入口，在香橙派仓库根目录运行 `bash tools/build.sh` 再重启。只改 YAML 时，可直接传 `config:="$PWD/src/robot_launch/config/robot.yaml"` 并重启。

## 客户端追踪测试的串口模式

点「测试节点 → 运行追踪测试」，打开 `/dev/ttyS6` 并发送启动俯角。舵机稳定后，预览自动显示测量结果。

也可以在终端启动实车测量。

```bash
bash ~/.local/bin/gongchuang-preview start track
```

命令行启动模拟串口时，在 `tools/run.sh track` 的参数末尾加 `simulate_uart:=true`。脚本会启动 STM32 模拟器，把生成的 `/dev/pts/N` 交给 `serial_node`。在香橙派加载工作区后，可以查看舵机指令和打包出的帧。

```bash
ROS_DOMAIN_ID=27 ros2 topic echo /robot/command
ROS_DOMAIN_ID=27 ros2 topic echo /robot/serial_frames
```

开启模拟串口的追踪测试使用独立 ROS 域 27，避免测试消息进入正式任务的串口。

## 摄像头

`camera_test_node` 订阅 `/camera/image`，每秒在日志记录分辨率和实际收到的帧率。有图时客户端也会显示画面。使用客户端「测试节点」菜单启动，或在香橙派的仓库根目录运行：

```bash
bash tools/preview.sh start camera_test
journalctl _SYSTEMD_USER_UNIT=gongchuang-preview.service -f
```

## 图像采集

`DataCollector` 订阅 `/camera/image` 并保存原始画面。仓库根目录编译后，如果相机预览已运行，直接启动采集。需要单独启动相机时，在另一个终端加载 ROS 2 工作区并运行 `ros2 run vision_pkg camera_node`。

```bash
bash tools/build.sh
bash tools/run.sh data_collector
```

1. 保存路径预填 `assets/data`。直接按回车使用默认目录，也可在末尾追加 `/11_29_7` 或 `\11_29_7`，保存到 `assets/data/11_29_7`。
2. 输入文件名前缀。按回车使用 `frame`，输入 `rescue` 则生成 `rescue_0000.jpg`、`rescue_0001.jpg`。重用同一目录和前缀时从已有最大编号往后保存。
3. 输入 `start` 开始采集，`pause` 暂停，再输入 `start` 继续。`stop` 显示本次保存数量并返回路径输入。用 `quit` 或 Ctrl+C 退出。

默认每收到 10 张图保存 1 张。需要修改间隔时，在启动命令末尾加 `--ros-args -p interval:=5`。

## 串口动作测试

在客户端点「测试节点 → 运行串口测试」。客户端先停止预览服务，释放 `/dev/ttyS6`。右侧终端出现 `cmd>` 后直接输入命令。

也可以从香橙派的仓库根目录启动：

```bash
bash tools/run.sh serial
```

脚本会同时启动串口桥接和交互测试。出现 `cmd>` 后直接输入命令，可以连续测试：

```text
cmd> move_straight 0
cmd> move_straight 30
cmd> move_straight_dis 20
cmd> move_turn 10
cmd> move_turn_angle 30
cmd> grab 0
cmd> camera 20
cmd> stop
cmd> help
cmd> quit
```

测试命令和 `MyCMD` 方法同名。每条输入发布一次对应命令。`move_turn_angle` 直接发送相对转角，正值向右，负值向左。模拟串口也能查看它的发送帧。

`06` 预留给绝对角度校准，参数待定，串口节点暂不发送该指令。

默认由 `stm32_sim.py` 提供伪串口，`serial_node` 按普通串口读写。接好 STM32 并腾出 UART 后，用 `bash tools/run.sh serial /dev/ttyS6` 启动实车测试。

## 搜索追踪抓取测试（getobj_test_node）

`getobj_test_node` 是独立的单元测试节点，**不继承** `TaskNode`：搜寻、追踪、抓取的先后顺序在这里自己写，动作部分仍直接复用 `action_pkg` 的 `GoTo`（含 `dx_thres` / `dy_thres` 双轴死区判定）和 `Grabber`，参数读 `robot.yaml` 的同名分组。没有开局打散、红蓝方、安全区投放和 3 分钟比赛计时，单独跑 `search → track → grab` 闭环，合爪复查成功（`grab_closed`）即停车；默认 `trans.first=false`（绿/黑/橙物块均可抓取，需限制只抓绿块时传 `first:=true`）。这套顺序调好之后再同步回正式任务的 `Task`。

在香橙派仓库根目录编译并接串口运行：

```bash
bash tools/build.sh
bash tools/run.sh getobj uart:=/dev/ttyS6
```

无实车底盘时也可接伪串口测试：

```bash
GONGCHUANG_SIM=1 bash tools/run.sh getobj simulate_uart:=true
```

启动与复位服务（也可由客户端「测试节点」菜单或 STM32 按键发 `00, 1` / `00, 2` 触发）：

```bash
ros2 service call /getobj_test/start std_srvs/srv/Trigger '{}'
ros2 service call /getobj_test/stop std_srvs/srv/Trigger '{}'
ros2 service call /getobj_test/reset std_srvs/srv/Trigger '{}'
```

## 安全区识别和单次投放（deliver_test_node）

先把一块物块放在已闭合的夹爪内，并在 Windows 客户端选择红方或蓝方。点「测试节点 → deliver_test_node」，画面显示等待启动后点「开始投放测试」。节点低头确认爪口内只有一个有效物块。绿、黑送左侧物资区，橙色送右侧伤员区。

相机保持 0° 搜寻、调整和对准。看到安全区后进入 `adjust`。本方轮廓 `ok=True` 时先看面积，首次大于 `min_safety` 就通过。面积不足则每次直行 5 厘米，到位停稳后用新图复测，直至面积大于 `min_safety + 100`。单次测试通过面积门槛后跳过后续面积检查。

左侧贴边就左转，右侧贴边就右转。第一步转 15°，后两步各转 10°。每次动作结束后等 0.5 秒，再按新画面判断。三次转向后仍有一侧贴边才后退 10 cm。两侧都入画并通过本方安全区解算后进入 `align_zone`。客户端保持四画面，左上会定格约 1.5 秒显示规划。黄线圈出安全区，绿箭头标出对准后的车头方向和目标半区。停车点在画面内时用绿圈标出，画面底部的 F/R 和 yaw 显示停车点相对当前车体的前向、右向位移和车头转角。

单项测试和主任务每次对准动作完成后，都停车用新画面复核朝向、横向位置和前沿距离。未对准时重新解算和移动，总计最多三次。三次后仍未通过则闭爪停车。启用 `clear_enabled` 时，对准通过后进入 `clear_check`，低头检查爪前。检查通过后原地开爪，压低相机到 `push_deg`（默认 72°）。等 `open_hold_ms` 和相机稳定后，用 `move_straight(push_value)` 持续前推。安全区识别节点将底部三分之一画面缩为一半长宽，只统计本方颜色，超过 `push_ratio` 后停车、退车、转向。前推超时则停车，阶段显示 `delivery_timeout`。

右上的俯视图和投放解算用对应帧稳定后的舵机俯角投影地面。实车第三排安装时，`camera_node.ros__parameters.calibration` 中的 `forward_m` 和 `height_m` 是镜头水平时的位置。低头时按 `tilt_radius_m` 绕轴更新光心，再计算距离。`pitch_correction_limit_deg` 默认为 0。填正数可启用长边校正，按 `zone_long_edge` 给定的真实长边估角。轮廓不足时，俯视图省略尺寸不可信的安全区轮廓。

完成后停在 `delivery_done`，表示动作结束。试验时观察物块最后是否落在预期的半区。再次测试前点「复位投放测试」，放好下一块后再启动。进行中可点「停止投放测试」停车。

实车终端入口与客户端相同。第一次加入投放测试时，先在香橙派工作区用 `bash tools/build.sh` 重新构建。

```bash
bash tools/preview.sh start deliver red
bash tools/preview.sh start-deliver
bash tools/preview.sh stop-deliver
bash tools/preview.sh reset-deliver
```

投放参数共用 `robot.yaml` 下的 `task_node.ros__parameters.delivery`，低头复查用同一节的 `grab` 和 `point`，图像尺寸与相机标定用相机节点的配置。测试模式启用单次投放，正式任务是否启用由 `delivery.enabled` 控制。

### 怎么调

实车改香橙派 `~/my_ws/gongchuang_ros2/src/robot_launch/config/robot.yaml`。客户端启动投放测试、抓取测试和正式任务时，都读取香橙派 `exp/safety` 工程下的这一份配置。Windows 的同路径用于本地开发和模拟。距离按厘米填写，距离区间的两个数统一使用整数或小数。每次只改一个量，记录同一摆位下的箭头、车停的位置和最终落点。改完停止预览服务，再重新选择 `deliver_test_node`。节点启动时读取参数。

| 实车现象 | 先调哪一项 |
| --- | --- |
| 安全区太小就开始对准，或已经够近还在前进 | 看左上识别结果的凸包面积，调整 `min_safety`，默认 30000 像素²。左上鼠标框选显示原图矩形的宽、高和面积。 |
| 单次转过头，安全区从一边贴到另一边 | 调 `adjust_turns_deg`。例如将 `[15, 10, 10]` 改成 `[15, 8, 8]`，长度仍是最多转向次数。车体还在抖就先增大 `adjust_settle_ms`。 |
| 经常过早判成贴边 | 先看原图实际边缘。改 `adjust_edge_ratio` 会改变左右预留宽度，0.035 对 1280 像素约为 45 像素。 |
| 箭头朝向或停车位置本身不准 | 先核对相机标定。开启长边校正时再核对 `zone_long_edge`。想让对准停车点更远就增大 `align_standoff`。 |
| 落点总是偏左或偏右 | 先确认实车跟得上箭头；几何目标偏了再调 `slot_offset`。增大后两个半区的目标分别向左、向右外移。 |
| 爪前检查和开爪位置距入口太近或太远 | 调 `check_remain` 或 `open_standoff`，两项均为厘米。 |
| 物块仍太浅或推得太深 | 在「HSV 调色」选本方地面颜色，先看右下掩膜的占比。`push_ratio` 越大，停车需要看到的本方颜色越多。直行指令用 `push_value` 调，夹爪尚未打开就开始推则调 `open_hold_ms`。 |
| 退车后掉头擦到边缘 | 增大 `retreat`，它是向后退的厘米数，填写正数。 |
| 低头检查得太晚 | 增大 `check_remain`，检查点会离开爪点更远。若把旁边的块误当作挡路，先看俯视图再微调 `clear_half_width`。 |
| 箭头还没看清就开始动车 | 增大 `preview_hold_ms`。如改成 2500，定格约 2.5 秒才放行动作。 |

香橙派上可以用下面的命令编辑、重启和核对。单改 YAML 后重新启动测试即可读取新值。

```bash
cd ~/my_ws/gongchuang_ros2
nano src/robot_launch/config/robot.yaml
bash ~/.local/bin/gongchuang-preview stop
bash ~/.local/bin/gongchuang-preview start deliver red
source /opt/ros/humble/setup.bash
source ~/.local/share/gongchuang_ros2_deliver/install/local_setup.bash
ros2 param get /deliver_test_node delivery.open_standoff
```
