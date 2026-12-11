# HSV 调色与准星

2026-12-06 16:37（UTC+8），`exp/safety`。

- HSV 页只保留紫色阈值。切换四画面时保留原图选区，读取香橙派阈值期间可以继续在本地调色。新版客户端兼容仍要求三组参数的旧版接口，回传旧红蓝值时保留其原值。
- 直方图横轴增加刻度，H 为 0–179，S、V 为 0–255。左上原图和右下识别图统一画带黑色描边的亮绿色准星。
- ROS 安全区节点、HTTP 服务和 `robot.yaml` 只保留紫色阈值。相机测试启动安全区参数服务，便于调色。
- `cmake --build tools/laptop_server/build --target GongchuangClient --parallel 2` 编译通过。Qt 离屏测试检查了页签点击、拖框取样、右键清除、两张图的准星，以及对旧版 HTTP 接口的提交。已替换 `dist/GongchuangClient.exe`，旧进程需关闭再打开才能加载新版本。
- WSL 用 `colcon build --packages-up-to vision_pkg desktop_server_pkg` 编译通过。在隔离的 ROS 域验证 `/safety/hsv` 读取、修改和非法阈值拒绝。
