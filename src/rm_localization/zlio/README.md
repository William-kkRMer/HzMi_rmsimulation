# zlio（ZLIO 前端 / 定位后端）— 仓内部署

本目录把原先放在仓外（`.tmp_cache/zlio_ws` + 被忽略的 `third_party/z-localization`）
的 z-localization 源码纳入仓库，当前由 `bringup_zlio.launch.py` 直接启动：

```
src/rm_localization/zlio/
├── frontend/                包名 frontend；可执行 zlio_node / zlio_visualizer
├── backend/                 包名 backend；backend_node + 离线地图工具
├── localization_interfaces/ 包名 localization_interfaces（前后端共享消息/服务）
├── bringup/                 上游统一启动包（可选；主链由 rm_nav_bringup/bringup_zlio 集成）
├── cmake/Warnings.cmake     上游共享编译告警设置
├── config/lio.yaml          前端默认配置
├── config/backend.yaml      后端默认配置
└── README.upstream.md       上游说明原文
```

部署时做了三处适配：

1. 去掉了上游自带的 `livox_ros_driver2` 包，复用仓库已有的
   `src/rm_driver/rm_driver/livox_ros_driver2`（同名 `livox_ros_driver2` 包，避免重复包名，
   CustomMsg 定义一致）。
2. 上游 `bringup.launch.py` 里 `livox_ros_driver2/launch_ROS2/` 改为本仓驱动实际的
   `livox_ros_driver2/launch/`。
3. 因目录从上游的 `z-localization/src/<pkg>` 扁平化为 `src/rm_localization/zlio/<pkg>`，
   CMake 中 `../../cmake` / `../../config` / `../../LICENSE` 的相对路径相应改为 `../`。

运行主链仍使用：

```bash
colcon build --symlink-install --packages-select \
  localization_interfaces frontend backend
source install/setup.bash
ros2 launch rm_nav_bringup bringup_zlio.launch.py
```

## 许可证

上游 z-localization 为 **GPL-2.0**；本目录保留上游 `LICENSE` 原文。本仓库根目录的
MIT `LICENSE` 不覆盖本目录，分发时请按 GPL-2.0 处理本目录及其衍生作品。
