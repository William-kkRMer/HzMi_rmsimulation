# 任务交接 README

> 更新时间：2026-12-27  
> 适用分支：`main`（已推送远端 `rmer/master`）  
> 本文件所在提交之前最近一次已推送基线：`88e3cd8b`

这份文件给后续维护者/下一个 Agent 看：哪些已经做完、当前工作区停在什么状态、下一步做什么，以及哪些坑不要再踩。

---

## 1. 当前状态（先看这一节）

**重要：源码目录刚做完 `src/` 顶层 `rm_*` 重命名，但全量构建没有完成，当前 `install/` 不可用，先不要直接 launch。**

- `src/` 顶层 7 个域目录已全部带 `rm_`：
  ```
  src/rm_bringup/
  src/rm_driver/
  src/rm_localization/
  src/rm_nav/
  src/rm_perception/
  src/rm_simulation/
  src/rm_vendor/
  ```
- 所有包名不变，仍然按 `package.xml` 发现；改名的是物理目录和路径引用。
- 顶层目录重命名后，当前机器上已经跑过几轮 `colcon build --symlink-install --cmake-clean-cache`，但每次跑全量构建都导致机器卡死/被打断；最后一轮停在 `teb_local_planner` 前后，**install 目录不完整**：
  - 某些包的 `install/<pkg>/share/<pkg>/package.xml` 已经缺失或仍是旧路径 symlink；
  - 所以 `ros2 launch` 现在可能报找不到文件/找不到包，这是预期的未完成状态，不是新的源码 bug。
- 顶层改名的批量替换曾把 CMake 里的文件名误改（例如 `src/driver_node.cpp` 变成 `src/rm_driver_node.cpp`）；这类误改已经修回，当前已知的构建错误都已处理，剩下的问题主要是“构建没跑完”。
- 未跟踪的构建日志：`.tmp_build_rmprefix.log`（较大，仅用于排查；完成构建后可删）。不要提交它。

### 当前工作区里不要误动的文件

- `src/rm_driver/rm_driver/livox_ros_driver2`、`src/rm_localization/rm_localization/FAST_LIO`、`src/rm_localization/rm_localization/point_lio` 是子模块，工作区里本来就有本地修改；不要把它们当成普通目录提交。
- 顶层目录移动后，`.gitmodules` 的 `path` 已更新；子模块内部的 `.git` / `.git/modules/src/...` 旧 gitdir 指针还保留着旧路径（目前 `git submodule status` 可用，但以后如果做彻底清理，需要同时整理 `.git/modules` 和子模块 `.git` 文件）。
- `src/rm_bringup/rm_nav_bringup/map/attic/`、`src/rm_bringup/rm_nav_bringup/PCD/attic/` 是历史资产，**只搬不删**。

---

## 2. 已完成的改动

按提交顺序：

1. **`42e97895`：修复 `bringup_mode` / `bringup_zlio` 的 `mode` 同名冲突**  
   `bringup_mode` 的 `mode` 原本表示 `tdt/bit/std` 预设，zlio 链的 `mode` 表示场景；直接透传导致 `MODE=tdt` 时 `guards` 把 `tdt` 当成场景 mode 并报错。现在 zlio 子 launch 固定收 `mode:=nav`。
2. **`b41730af`：把预设参数改名为 `preset`**  
   - `bringup_mode.launch.py preset:=tdt|bit|std`
   - `bringup_sim.launch.py mode:=mapping|slam_nav|nav`（场景 mode 保留）
   - `run_sim.sh` 优先读 `PRESET`，旧 `MODE` 环境变量作为兼容别名；旧直接传 `mode:=std` 给 `bringup_mode` 会明确报错，要求改用 `preset`。
3. **`cbe8bd30` / `88e3cd8b`：仿真目录拆分并恢复外层目录**  
   现在结构：
   ```
   src/rm_simulation/
   ├── README.md
   └── rm_sim/
       ├── robot_models/
       ├── sensor_models/
       ├── sim_env/
       └── sim_plugins/
   ```
   `robot11_description` 的包名仍是 `robot11`，`livox_laser_simulation_RO2` 的包名仍是 `ros2_livox_simulation`。
4. **`6299e5f5`：zlio 部署进仓库**  
   - 路径：`src/rm_localization/zlio/{frontend,backend,localization_interfaces,bringup}`；
   - 原来的 `.tmp_cache/zlio_ws` 和 `third_party/z-localization` 已删除；
   - 去掉 zlio 自带的 `livox_ros_driver2` 副本，复用本仓 `src/rm_driver/rm_driver/livox_ros_driver2`；
   - zlio 为 **GPL-2.0**，见 `src/rm_localization/zlio/LICENSE`、`THIRD_PARTY_NOTICES.md`。
5. **本次交接提交（含本文件）：`src/` 顶层域目录全部加 `rm_` 前缀**  
   `bringup → rm_bringup`、`driver → rm_driver`、`localization → rm_localization`、`nav → rm_nav`、`perception → rm_perception`、`simulation → rm_simulation`、`vendor → rm_vendor`；相关文档、工具、`.gitmodules` 路径已同步。

---

## 3. 下一步任务

### P0：先把构建和安装状态恢复

由于全量 `colcon build` 会让这台机器卡死，**不要直接无限制并行跑全量构建**。建议：

```bash
# 1. 确认没有遗留构建进程
ps -ef | grep -E 'colcon build|gmake|cc1plus|ninja' | grep -v grep

# 2. 低并发补全构建；优先单包串行，必要时分批
cd /home/weicheng/HzMi_rmsimulation
colcon build --symlink-install --cmake-clean-cache \
  --executor sequential \
  --event-handlers console_cohesion+ \
  --cmake-args -DCMAKE_BUILD_PARALLEL_LEVEL=2
```

如果一次全量还是卡，按包分批跑（例如先 `rm_nav_bringup rm_nav_interfaces rm_plan_msgs`，再逐个编译）；CMake 缓存因源路径变更，必要时继续带 `--cmake-clean-cache`。

构建完成后至少验证：

```bash
source install/setup.bash
ros2 pkg prefix rm_nav_bringup
ros2 pkg prefix ros2_livox_simulation
ros2 pkg prefix frontend
ros2 pkg prefix backend

# 无界面启动（注意用有效的 ROS_DOMAIN_ID，不要用 >=233）
ros2 launch rm_nav_bringup bringup_mode.launch.py \
  preset:=tdt gravity:=base gui:=False nav_rviz:=False

# zlio 链（前 60 秒是 TimerAction，需等 zlio 节点起来）
ros2 launch rm_nav_bringup bringup_zlio.launch.py gui:=False nav_rviz:=False
```

验收点：

- `SpawnEntity: Successfully spawned entity [robot]`
- `imu_prep`、`zlio_node`、`backend_node` 能启动，`backend_node` 能加载 prior map；
- 不出现 `package.xml`/URDF 文件找不到、包找不到、`mode` 校验错误。

### P1：补每个域目录的 README + 子目录细化

用户要求：`src/rm_*` 每个域目录都像仿真一样有 README，并再加一个子文件夹做进一步细化。当前只有：

- `src/rm_simulation/README.md`（已有）；
- `src/rm_localization/zlio/README.md`、`README.upstream.md`（zlio 自带说明）；

还缺：

- `src/rm_bringup/`、`src/rm_driver/`、`src/rm_nav/`、`src/rm_perception/`、`src/rm_vendor/` 的域级 README；
- `src/rm_localization/` 的域级 README（现有的是包内 README，不是域 README）；
- 每个域内再建一个细化子目录（**还没有和用户最终确认是 `docs/` 还是包分组子目录；默认建议先做 `docs/README.md`，先别大改包路径**）。

建议根 README 写：包清单、目录图、入口/命令、域内边界；`docs/README.md` 写：包级细节、数据流、调试入口、已知坑。

### P1：zlio 场景 mode（等用户决定）

当前 `bringup_zlio` 的场景固定 `nav`，没有映射/slam_nav 后端。用户明确说“zlio 别的 mode 等下思考”，**不要擅自把 mapping/slam_nav 接进 zlio**；如果要接，需要：

- 先定参数命名（建议场景 `mode` / 预设 `preset`，不要再复用）；
- 把 mapping 后端（slam_toolbox/cartographer/cloud_accumulator 等）接进 zlio 的编排，而不仅是传参。

### P2：文档/清理

- `docs/01-architecture.md` 还写“19 个包”，实际已 49 个；`src/README.md` 的文件计数和布局说明也需要再核对。
- 顶层目录重命名后，子模块 `.git/modules/src/...` 内部路径仍使用旧名；要让以后 `git submodule update` 更稳，可专门做一次子模块路径整理。
- 清理 `.tmp_build_rmprefix.log`、`__pycache__` 等临时产物；不要把 `build/`、`install/`、`log/` 提交。

---

## 4. 已知的坑（不要重复踩）

1. **批量替换路径时一定要带斜杠边界**  
   例如把 `src/nav` 全量替换成 `src/rm_nav` 会误伤 `src/nav_l0_perception.cpp`、`src/nav2_smoother.cpp`。应替换 `src/nav/` 或使用条件/脚本白名单，改完检查 CMake 源文件列表。
2. **全量高并发构建会卡死这台机器**  
   优先单包/低并发构建，并在构建前 `ps` 确认没有遗留构建进程。
3. **`ROS_DOMAIN_ID` 不要用 233 以上**  
   本机 CycloneDDS 在无效 domain 下会报 `rmw_create_node: failed to create domain`，容易被误判成 launch 问题。调试用 0–232。
4. **不要覆盖/清理 attic**  
   `map/attic`、`PCD/attic` 是历史资产；README 规定只搬不删。
5. **GPL**  
   `src/rm_localization/zlio` 是 GPL-2.0 组件；顶层 MIT LICENSE 不能覆盖它，保留各自 LICENSE，分发前确认义务。
6. **zlio 外置目录已删除**  
   不要再让 `run_sim.sh` 依赖 `.tmp_cache/zlio_ws`；zlio 基础包已进入主工作空间。

---

## 5. 常用入口（路径已是 `rm_*` 之后）

```bash
# 默认：zlio 链
./tools/scripts/run_sim.sh

# 三套预设（tdt / bit / std）
PRESET=tdt ./tools/scripts/run_sim.sh
MODE=std ./tools/scripts/run_sim.sh          # 兼容旧写法

# 直接启动
ros2 launch rm_nav_bringup bringup_mode.launch.py preset:=tdt
ros2 launch rm_nav_bringup bringup_zlio.launch.py
ros2 launch rm_nav_bringup bringup_sim.launch.py world:=RMUL2026 mode:=nav
```

仿真入口文件：`src/rm_simulation/README.md`；  
zlio 说明：`src/rm_localization/zlio/README.md`；  
仓库结构说明：`src/README.md`。
