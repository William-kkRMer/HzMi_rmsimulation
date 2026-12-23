import os
import sys
import uuid
import yaml

from ament_index_python.packages import get_package_share_directory
from ament_index_python.packages import PackageNotFoundError

from launch import LaunchDescription
from launch.actions import (IncludeLaunchDescription, DeclareLaunchArgument, GroupAction, LogInfo,
                            TimerAction, OpaqueFunction, RegisterEventHandler, Shutdown,
                            AppendEnvironmentVariable)
from launch.event_handlers import OnProcessExit
from launch_ros.actions import Node
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, Command, PythonExpression, TextSubstitution
from launch.conditions import LaunchConfigurationEquals, LaunchConfigurationNotEquals, IfCondition
from launch.substitution import Substitution

import os
import sys

# ★ 2026-12-23：helper/校验已挪到同目录的 launch_support.py（纯 Python，可单测）。
#   用 __file__ 定位而不是 package 查找 ⇒ source 与 install/symlink 两种布局都成立。
_support_dir = os.path.dirname(os.path.abspath(__file__))
if _support_dir not in sys.path:
    sys.path.insert(0, _support_dir)
from launch_support import (  # noqa: E402
_EffectiveLocalObstacle,
_GRAVITY_ALIGN_MODES,
_GRAVITY_DEFAULT,
_GRAVITY_MODES,
_Gravity,
_GravityAlignEffectiveMode,
_GravityAlignH,
_GravityAlignRpy,
_LevelFrame,
_LevelTfParam,
_LioAdapterExtrinsic,
_LioAdapterRobot11,
_LocalFrame,
_MAPPER_PARAMS_BY_WORLD,
_MountExtrinsic,
_MountReadout,
_Nav2ParamsForSlot,
_P2lFrame,
_PackageShareFile,
_RobotSlotFile,
_RobotXacroCommand,
_SCAN_BAND_MIN_DEFAULT,
_SelfMaskReadout,
_SlotSpinSpeedDefault,
_SpawnZForRobot,
_WorldScDbFile,
_YamlKeysReadout,
_as_bool,
_as_float,
_as_pose3,
_check_gravity_contract,
_check_mode_contract,
_check_removed_launch_args,
_gazebo_model_path_setup,
_level_frame,
_lio_extrinsic_check_params,
_lio_extrinsic_params,
_load_map_asset_guard,
_mapper_resolution,
_scan_band_layer_active,
_write_session_state,
)

def generate_launch_description():
    # Get the launch directory
    rm_nav_bringup_dir = get_package_share_directory('rm_nav_bringup')
    navigation2_launch_dir = os.path.join(get_package_share_directory('rm_navigation'), 'launch')

    # Create the launch configuration variables
    world = LaunchConfiguration('world')
    use_sim_time = LaunchConfiguration('use_sim_time')
    use_lio_rviz = LaunchConfiguration('lio_rviz')
    use_nav_rviz = LaunchConfiguration('nav_rviz')
    # ★ 2026-10-07：Gazebo GUI / 在线模型库（默认值 = 改造前行为，见各自 DeclareLaunchArgument）
    gui = LaunchConfiguration('gui')
    gazebo_offline = LaunchConfiguration('gazebo_offline')
    spin_speed = LaunchConfiguration('spin_speed')
    # ★★★ 2026-11-11：MINCO（BIT）控制器档位。开时：
    #   - **不启动** fake_vel_transform（它叫"小陀螺解耦"，直通模式下等于空转，
    #     而且它会抢 /cmd_vel_chassis 的发布权）
    #   - 启动 world_vel_to_body：把 MPC 的世界系速度转机体系后直接发 /cmd_vel_chassis
    use_minco_controller = LaunchConfiguration('use_minco_controller')


    ########################## linefit_ground_segementation parameters start ##########################
    # 参数已回归 linefit_ground_segmentation_ros 包自身 config/（R1）。
    # ★ 2026-10-07：按 robot 槽位选文件（默认模型那份**一个字都没改**）：
    #   · 默认模型 → segmentation_sim.yaml（sensor_height 0.226 = 默认模型实测）
    #   · hzmirm   → segmentation_sim_hzmirm.yaml（sensor_height = 该模型雷达离地**实测值**，
    #                且 gravity_aligned_frame="base_link"）。该模型雷达比默认模型高 ~0.57 m，
    #                照抄 0.226 会让地面线整体偏 0.57 m ⇒ 地面分割近乎全错；
    #                判据/实测见 docs/robot_models.md §3/§5。
    #   · robot11  → segmentation_sim_robot11.yaml（Phase 3 新增）：sensor_height = 雷达离地
    #                 **实测 0.2595**（默认模型 0.226 / hzmirm 0.80）、
    #                 gravity_aligned_frame=""（点云在源头已重力对齐 ⇒ 该键不需要、也不能开）。
    #                 ⚠️ `livox_raise_m` 已从 launch 删除（冻结 0）；若用 scratch 生成器复现 B 方案，
    #                    那份 YAML 的 sensor_height 必须手工同步（0.2595 + raise），本 launch 不替改。
    segmentation_params = _RobotSlotFile(
        'linefit_ground_segmentation_ros',
        ('config', 'segmentation_sim.yaml'),
        error_hint='该文件属于本次新增的 robot 槽位：'
                   'colcon build --symlink-install --packages-select '
                   'linefit_ground_segmentation_ros 后重试；'
                   '或去掉 robot:=<模型> 回到默认模型',
        slot_map={'hzmirm': ('config', 'segmentation_sim_hzmirm.yaml'),
                  'robot11': ('config', 'segmentation_sim_robot11.yaml'),
                  'chassis': ('config', 'segmentation_sim_chassis.yaml')})
    ########################## linefit_ground_segementation parameters end ############################

    ########################## 可通行性判据（坡度/台阶）parameters start #############################
    # ★ 2026-10-07：**单一真源**的阈值文件。它同时被：
    #   ① 两个地面分割槽位（ground:=linefit / patchwork）当 ROS 参数文件读；
    #   ② 离线出先验图的 tools/scripts/mapping/pcd_to_nav2_map.py 读（--criteria-file）。
    #   ⇒ 实时代价图与先验图用同一套"局部地面高差 + 可行驶坡度"判据（缺陷 ③ 的修法）。
    #   放在 rm_nav_bringup 自己的 share 下（不依赖任何新包的构建），所以任何槽位组合都能启动。
    traversability_params = os.path.join(rm_nav_bringup_dir, 'config', 'traversability_criteria.yaml')
    # 容错：若 install/ 里还没有这份文件（只改了源码没重建 rm_nav_bringup），**不要**让整条 launch 挂掉
    # —— 节点的 C++ 兜底默认值与文件逐键相同（由 tools/scripts/regress/check_traversability_criteria.py
    # 断言），但会少一层"单一真源"。所以这里打印一条可操作的告警并继续。
    if os.path.isfile(traversability_params):
        traversability_params_list = [traversability_params]
    else:
        print('[bringup_sim] ⚠ 找不到 %s ⇒ 地面分割节点用内置默认判据（同值）。'
              '请 `colcon build --symlink-install --packages-select rm_nav_bringup` 后重试。'
              % traversability_params)
        traversability_params_list = []
    ########################## 可通行性判据（坡度/台阶）parameters end #################################

    ########################## 自击掩膜（self_mask）parameters start ##################################
    # ★ 2026-10-07 Phase 4：**按 robot 槽位**选"自击掩膜"参数文件（同一套 _RobotSlotFile 机制）。
    #   为什么需要：`robot:=robot11` 的雷达装在底盘凹槽里、360° 视场里最近的部件是云台
    #   l10/l11（表面离雷达 0.116~0.139 m）⇒ Gazebo 实测 **28.6% 的点 r<0.12 m**（§11.2）。
    #   这些近场自击点落在前瞻走廊的粗格 d=0 里 ⇒ 台阶残差被抬到 **0.164 m** ⇒ 限速器判成台阶
    #   ⇒ **车停着也被压到速度表地板 0.60 m/s**（Phase 4 基线实测，§12）。
    #   修法：判据层在建格**之前**把"落在机器人自己 collision 几何里、且离地 ≥3 cm"的点剔掉
    #   （几何定义/证据/离线验证见 tools/scripts/regress/robot11_self_mask.py 与 §12）。
    #   ⚠️ 只影响判据/限速：点云与 /segmentation/* 的**标签一个都不变**（自击是物理真实回波）。
    #   默认文件 = `traversability_self_mask.yaml`（self_mask_enable: false）⇒ 默认模型/其它槽位
    #   逐字节行为不变；只有 robot11 读 `traversability_self_mask_robot11.yaml`（开 + 113 个盒）。
    self_mask_params = _RobotSlotFile(
        'rm_nav_bringup',
        ('config', 'traversability_self_mask.yaml'),
        error_hint='该文件属于 Phase 4 的自击掩膜：'
                   '`colcon build --symlink-install --packages-select rm_nav_bringup` 后重试；'
                   '或删掉 launch 里这一路参数（回到"没有掩膜"的行为）',
        slot_map={'robot11': ('config', 'traversability_self_mask_robot11.yaml'),
                  'chassis': ('config', 'traversability_self_mask_chassis.yaml')})
    ########################## 自击掩膜（self_mask）parameters end ####################################

    ########################## 近地剔除（near_ground）parameters start ################################
    # ★★ 2026-10-09：**按 robot 槽位**选"近地剔除"参数文件（同一套 _RobotSlotFile 机制）。
    #   与自击掩膜（self_mask）是**两件不同的事**：
    #     · self_mask   = "机器人自己的 collision 几何 / 近场死区"里的点（几何固定、与地面无关）；
    #     · near_ground = `dz = z − 局部地面 ≤ 阈值` 的点（判据用**局部地面**判，与车体几何无关）。
    #   为什么必须有这一级（robot11 实测，docs/tilted_lidar_fidelity.md §K）：
    #     `/scan` 是**二维平盘**（LaserScan 没有高度）。nav2 的 `obstacle_layer` 先 `projectLaser`
    #     （z 强行置 0）再 `transformLaserScanToPointCloud` 搬到代价图帧 ⇒ 每条波束在那个帧里的 z
    #     **恒等于"那一帧传感器原点的 z"**（实测：948 条波束的 odom z 全在 [0.020, 0.089]，
    #     `min_obstacle_height 0.0` 一条都不丢）⇒ **`min_obstacle_height` 在 2D 链路上没有逐点
    #     高度可判**。唯一能在"投影成 2D 之前"用上高度的地方就是地面分割节点里的这一级。
    #   不修的后果：近场地面点（水平 0.30–0.50 m）被投成 lethal 格 ⇒ 车心到最近 lethal 0.39 m
    #     （只比本槽位 inscribed 0.3565 大 3~4 cm）⇒ 车半径圆内 ≥99 440/1000、free 仅 26
    #     ⇒ RPP `detected collision ahead` ⇒ **目标被接受但车不走**。
    #   默认文件 = `traversability_near_ground.yaml`（obstacle_near_ground_m: 0.0 = **关**）
    #     ⇒ 默认模型 / 其它槽位**逐字节行为不变**；只有 robot11 读 robot11 那份（0.05）。
    #   参数文件顺序仍是"后者覆盖前者"：本文件放在自击掩膜**之后**（两者键不同，顺序不影响结果，
    #   放在后面只为让"最后一份是槽位专属"这条读法继续成立）。
    near_ground_params = _RobotSlotFile(
        'rm_nav_bringup',
        ('config', 'traversability_near_ground.yaml'),
        error_hint='该文件属于 2026-10-09 的近地剔除：'
                   '`colcon build --symlink-install --packages-select rm_nav_bringup` 后重试；'
                   '或删掉 launch 里这一路参数（回到"没有这一级"的行为）',
        slot_map={'robot11': ('config', 'traversability_near_ground_robot11.yaml')})
    ########################## 近地剔除（near_ground）parameters end ##################################

    #################################### FAST_LIO parameters start ####################################
    # 参数已回归 fast_lio 包自身 config/（R1）
    fastlio_mid360_params = os.path.join(get_package_share_directory('fast_lio'), 'config', 'fastlio_mid360_sim.yaml')
    fastlio_rviz_cfg_dir = os.path.join(rm_nav_bringup_dir, 'rviz', 'fastlio.rviz')
    ##################################### FAST_LIO parameters end #####################################

    ################################### POINT_LIO parameters start ####################################
    # 参数已回归 point_lio 包自身 config/（R1）
    pointlio_mid360_params = os.path.join(get_package_share_directory('point_lio'), 'config', 'pointlio_mid360_sim.yaml')
    pointlio_rviz_cfg_dir = os.path.join(rm_nav_bringup_dir, 'rviz', 'pointlio.rviz')
    #################################### POINT_LIO parameters end #####################################

    ################################# SMALL_POINT_LIO parameters start ###############################
    # 参数放在 vendored 包自身 config/（与 fastlio/pointlio 同一口径：算法参数随包走）
    # ★ 2026-10-05：本槽位改读 **mid360_sim_tuned.yaml**（不是 mid360_sim.yaml）。
    #   原因：mid360_sim.yaml = "仿真输入契约 + 上游默认滤波器参数"，离线重放实测**跟不住**
    #   （40 s 窗口轨迹 30.2 m，同窗口真值 5.51 m / FAST-LIO 参照 6.22 m）；tuned 版只改 4 个
    #   滤波器/点云键（space_downsample=false、imu_meas_omg_cov=0.2、velocity_cov=0.3、
    #   acceleration_cov=50），同一份 bag 上降到 **6.9 m、形状误差 ATE 0.42 m**（FAST-LIO 参照
    #   7.06 m / ATE 0.59 m）。逐键理由、完整 A/B 表与"能不能用"的诚实结论见 docs/lio_slots.md §5.5~§5.8。
    #   回退：把下面这行的文件名换回 'mid360_sim.yaml'（一行改动）。
    # ★ 2026-10-05 修复：路径改为 **惰性解析**（_PackageShareFile）—— 见文件顶部那段说明。
    #   以前这里是无条件 get_package_share_directory('small_point_lio')，机器上没装这个包时
    #   连 `lio:=fastlio localization:=amcl` 都起不来（用户实测 PackageNotFoundError）。
    #   现在只有真选 lio:=small_point_lio 时才会去查包。
    small_point_lio_params = _PackageShareFile(
        'small_point_lio', 'config', 'mid360_sim_tuned.yaml')
    # RViz 直接复用 pointlio 的配置（Fixed Frame = odom，含 TF/Odometry/Path/CloudRegistered 四类显示）
    # —— 本槽位的话题名与点云语义都相同，不值得为它多维护一份 .rviz。
    small_point_lio_rviz_cfg_dir = os.path.join(rm_nav_bringup_dir, 'rviz', 'pointlio.rviz')
    ################################## SMALL_POINT_LIO parameters end #################################

    ################################## slam_toolbox parameters start ##################################
    slam_toolbox_map_dir = PathJoinSubstitution([rm_nav_bringup_dir, 'map', world])
    # slam_toolbox 已源码化，参数回归其自身 config/（R1）
    slam_toolbox_localization_file_dir = os.path.join(get_package_share_directory('slam_toolbox'), 'config', 'mapper_params_localization_sim.yaml')
    slam_toolbox_mapping_file_dir = os.path.join(get_package_share_directory('slam_toolbox'), 'config', 'mapper_params_online_async_sim.yaml')
    ################################### slam_toolbox parameters end ###################################

    ################################### navigation2 parameters start ##################################
    # ★ 2026-10-07：nav2 的 2D 先验图**可显式指定**（`map_yaml:=/abs/path.yaml`）。
    #   动机：重跑建图之后要先在**新先验图**上验一遍（缺陷 ③ 的验收要求"旧图 vs 重跑图"对照），
    #   而 nav2 的默认路径是 map/<world>.yaml —— 没有这个参数就只能去覆盖那一份用户资产，
    #   既危险又不可对照。默认值与原来**逐字节相同**（map/<world>.yaml）⇒ 不传时行为不变。
    #   ⚠ 只有 2D 先验图（map_server 的 yaml）走这里；3D 点云/PCD 不经过 launch。
    declare_map_yaml_cmd = DeclareLaunchArgument(
        'map_yaml',
        default_value=PathJoinSubstitution([
            rm_nav_bringup_dir, 'map',
            PythonExpression(["('" , LaunchConfiguration('map_name'), "' or '",
                              LaunchConfiguration('world'), "') + '.yaml'"])]),
        description='nav2 用的 2D 先验图 yaml（绝对路径）。留空/不给 = <rm_nav_bringup share>/'
                    'map/<world>.yaml（= 现有行为）。用途：重跑建图后先用新图验一遍，'
                    '对照跑法 `map_yaml:=/abs/new.yaml`，不用覆盖 map/<world>.yaml')
    nav2_map_dir = LaunchConfiguration('map_yaml')
    empty_map_dir = os.path.join(rm_nav_bringup_dir, 'map', 'empty_map.yaml')
    # nav2 参数已回归自研 rm_navigation 包 params/（R1）。
    # ★ 2026-10-05 params 分层重构（动机/等价性证明见 docs/cod_nav_2026_migration_worksheet.md §J）：
    #   以前 = 「一个组合一份 full copy」（4 nav × 2 planner = 8 份，每份 ~400 行），
    #   代价是改一个公共参数要改 N 份、少一个组合文件就起不来。
    #   现在 = 公共段 + 两个正交槽位，**三份文件按顺序**（base → planner 槽 → controller 槽）传给同一个 nav2 节点：
    #     nav2_params_sim_base.yaml                公共段（除 planner_server / controller_server 外的全部段）
    #     nav2_params_sim_planner_<planner>.yaml   planner_server 段（planner:=navfn | smac2d，默认 navfn）
    #     nav2_params_sim_controller_<nav>.yaml    controller_server 段（nav:=rpp | dwb | teb | mppi，默认 rpp）
    #   ROS 2 的 parameters= 支持多份 YAML **按参数逐键**叠加（同名参数后写覆盖，同一段里没写的键仍来自前一份文件），
    #   每个节点只读自己名字那一段 ⇒ 三段互不冲突。加新规划器/控制器 = 只加一个槽位文件 + 这里一个 choices。
    nav2_params_dir = os.path.join(get_package_share_directory('rm_navigation'), 'params')
    # ⚠️ 这个 list 不能直接塞进 launch_arguments：launch 会把 list 里的 substitution 逐个 perform 后
    #   **拼接成一个字符串**（normalize_to_list_of_substitutions + perform_substitutions）
    #   ⇒ 传下去会变成 "…base.yaml…planner…yaml…controller…yaml" 三串相连的假路径。
    #   所以按槽位拆成三个入参（params_file / params_file_planner / params_file_controller）。
    nav2_params_file_dir = [
        PathJoinSubstitution([nav2_params_dir, 'nav2_params_sim_base.yaml']),
        PathJoinSubstitution([nav2_params_dir, PythonExpression([
            "'nav2_params_sim_planner_' + '", LaunchConfiguration('planner'), "' + '.yaml'"])]),
        PathJoinSubstitution([nav2_params_dir, PythonExpression([
            "'nav2_params_sim_controller_' + '", LaunchConfiguration('nav'), "' + '.yaml'"])]),
    ]
    # 逐槽位传参（老的入参名 params_file 保留 = 公共段 ⇒ 单文件用法仍然可用）
    # ★ 2026-10-07 Phase 3：公共段按槽位走一遍**深合并**（一个覆盖层都不命中时原样返回同一份
    #   base ⇒ 默认槽位逐字节不变）。
    #   · robot:=robot11            → 覆盖层只含代价图几何键（足印内切 0.300 / 外接 0.3565）——
    #     rm_nav_bringup/config/nav2_params_sim_robot11_costmap.yaml
    #     （文件头与 docs/robot_models.md §11.6/§11.9）。
    #   · global_obstacle:=scan     → 覆盖层只含**全局 2D scan 层的 min_obstacle_height**（−1.0）——
    #     rm_nav_bringup/config/nav2_params_sim_global_scan_obstacle.yaml。
    #     为什么必须有这一层：扫描面在 map 帧里的 z ≈ −0.18 m，被 nav2 的 z 闸**静默**全丢
    #     ⇒ 全局图恒等于 static+inflation（根因/实测见 docs/frame_contract_v3_measurements.md §15）。
    #     默认 `global_obstacle:=stvl` 不命中 ⇒ 参数文件逐字节不变。
    #   · scan_band_min != 0.0 + 局部 2D scan 源
    #                               → 覆盖层只含**局部 2D scan 层的两个 min_obstacle_height**（默认
    #     −0.05，值由 launch 参数绑定）—— rm_nav_bringup/config/nav2_params_sim_local_scan_band.yaml。
    #     为什么必须有这一层：§25 的 hybrid 最低波束端点只有 +0.007 m（LIO z 漂移 −0.065…−0.077），
    #     7 mm 余量太薄；−0.05 给 57 mm。回滚 `scan_band_min:=0.0` ⇒ 不命中、逐字节回到改动前。
    #     **只写 local_costmap**：STVL 的 3D 带与全局 −1.0 覆盖一个字节都不动（§26）。
    nav2_base_params_for_slot = _Nav2ParamsForSlot(
        os.path.join(nav2_params_dir, 'nav2_params_sim_base.yaml'),
        layers=(
            ('robot11',
             os.path.join(rm_nav_bringup_dir, 'config', 'nav2_params_sim_robot11_costmap.yaml'),
             lambda ctx: _Nav2ParamsForSlot._cfg(ctx, 'robot') == 'robot11'),
            ('global_scan',
             os.path.join(rm_nav_bringup_dir, 'config',
                          'nav2_params_sim_global_scan_obstacle.yaml'),
             lambda ctx: _Nav2ParamsForSlot._cfg(ctx, 'global_obstacle') == 'scan'),
            ('local_scan_band',
             os.path.join(rm_nav_bringup_dir, 'config',
                          'nav2_params_sim_local_scan_band.yaml'),
             _scan_band_layer_active,
             # 覆盖文件里的 −0.05 只是默认值/文档；真值来自 launch 参数（`0.0` 时整层不命中）。
             (('local_costmap.local_costmap.ros__parameters.obstacle_layer.min_obstacle_height',
               LaunchConfiguration('scan_band_min')),
              ('local_costmap.local_costmap.ros__parameters.obstacle_layer.scan.min_obstacle_height',
               LaunchConfiguration('scan_band_min')))),
            # ★ 2026-10-21（契约 §4.11/§4.14）：局部帧由 `gravity` 派生（tf ⇒ odom_level；
            #   base|lio|raw ⇒ odom）。只改**两个叶子键**：local_costmap.global_frame 与
            #   behavior_server.global_frame（后者吃的就是这张局部代价图）。全局仍是 map、
            #   stvl 的全局 profile 与 global_obstacle:=scan 的 −1.0 覆盖层**一个字节都不动**。
            #   非 tf 档 ⇒ 本层 predicate 为假 ⇒ 合并文件与改动前逐字节相同。
            ('level_frame',
             os.path.join(rm_nav_bringup_dir, 'config', 'nav2_params_sim_level_frame.yaml'),
             lambda ctx: _level_frame(ctx) == 'odom_level',
             # ★ 2026-10-31 修正：局部代价图/behavior 的 global_frame 用 **odom**，不用 odom_level。
             #   原因（实测）：odom_level 只存在于 map→odom→odom_level 链上；nav2 的 costmap TF
             #   缓存里 map→odom_level 会卡在某个时刻不动（实测卡在 7.65 s），于是 controller
             #   每 30 ms 刷 "Transform data too old when converting from map to odom_level"、
             #   局部代价图不可用 ⇒ 车不动、全局路径在 RViz 里看着"固定不动"。
             #   odom→base_link 是 LIO 直发（50 Hz）⇒ 不经过 map，链短且稳。
             # ★ 2026-10-31 根治：局部代价图/behavior 的 global_frame 直接用 **map**。
             #   根因（读 nav2 源码确认，nav2_controller/src/controller_server.cpp::isGoalReached）：
             #     end_pose_（路径末点，frame=map）经 nav_2d_utils::transformPose 转到
             #     **costmap 的 global_frame**；该函数失败时**返回值被忽略**，
             #     transformed_end_pose 保持默认 (0,0)——于是 goal checker 拿车去跟 (0,0) 比，
             #     任何目标都"瞬间 Reached"（容差 0.25/0.05 都一样）。
             #     transformPose 的第一行：in_pose.frame_id == 目标 frame ⇒ 直接拷贝、不做 TF。
             #   ⇒ 把局部帧设成 map，这条转换就**短路成功**，end_pose 正确。
             #   代价图自身的 map→base_link_fake 由 map→odom(gicp) + odom→odom_level(静态)
             #   + LIO 的 odom_level→base_link 组成，都是健康的 50 Hz TF。
             # ★ 2026-11-02：这两个键绑到 `_LocalFrame()`（= `local_frame`，默认 map）
             #   ⇒ 仍然只改这两个叶子键、仍然复用 install 里已存在的覆盖层，不需要新增文件。
             (('local_costmap.local_costmap.ros__parameters.global_frame', _LocalFrame()),
              ('behavior_server.ros__parameters.global_frame', _LocalFrame()))),
        ))
    nav2_params_launch_args = {
        'params_file': nav2_base_params_for_slot,           # 公共段（base；robot11 时 = 合并后）
        'params_file_planner': nav2_params_file_dir[1],     # planner_server 槽
        'params_file_controller': nav2_params_file_dir[2],  # controller_server 槽
    }
    # ★ 2026-10-05：localization:=beluga 槽（beluga_amcl，AMCL 的现代实现，Apache-2.0）。
    #   位置选择：**兄弟参数文件**而不是复用 base 的 amcl 段 —— 两者参数集不是超集关系
    #   （nav2 有 do_beamskip/beam_skip_*/save_pose_rate/initial_pose.z；beluga 有
    #    initial_pose.covariance_*/spatial_resolution_*/model_unknown_space 等），
    #   ROS 2 对未声明的键是**静默忽略** ⇒ 复用会同时留下无效键与缺失键。
    #   逐键映射表见 docs/localization_slots.md §1.2。
    beluga_params_file_dir = os.path.join(nav2_params_dir, 'nav2_params_sim_beluga.yaml')
    # ⚠️ 旧的 nav2_params_sim_<nav>[_smac2d].yaml（8 份 full copy）**已废弃**：本 launch 不再引用它们，
    #   文件保留只为「参考 / 回滚」（等价性已逐键核实：8/8 组合 0 处差异，见 docs §J）。
    # AMCL 初值（map 系，米/弧度）：sim 出生点固定，按 world 自动注入，省掉手动发 /initialpose。
    # 依据（用场地 STL 世界包围盒 vs pgm 已知区域比对得出，见 docs/smoke_test_runbook.md §0.5）：
    #   RMUC / RMUL 的 pgm 是 sim 建图导出 → map 原点 = 机器人出生点 → (0, 0, 0)
    #   RMUL2026 的 pgm 是场地几何生成     → map 系 = world 系     → (4.3, 3.35, 0)
    # ★ 2026-09-23：RMUL2026 的 pgm 已换成 **cartographer 新建的图**（见 docs/mapping/README.md
    #   "本次落盘记录"）。cartographer 的 map 系 = **出生点相对系**（新 yaml origin ≈[-2.2,-3.15]，
    #   与旧世界系图差 ≈(4.3,3.35)）⇒ 新图下出生点在 map 里的坐标就是 (0,0,0)。
    #   ⚠️ 若把旧图放回（map/RMUL2026_world_backup.*），这两个值要改回 4.3 / 3.35。
    # ★ 2026-10-05 新增 world:=RMUC2026：它的 map/PCD 是**按出生点相对系**生成的
    #   （pgm origin = [场地左下角 - 出生点] = [-25.925, -9.425]，出生点在 map 里就是原点）
    #   ⇒ 与 RMUL2026 同一口径：0.0 / 0.0。依据见 docs/worlds.md §3~§4。
    amcl_init_x = PythonExpression([
        "{'RMUC': 0.0, 'RMUL': 0.0, 'RMUL2026': 0.0, 'RMUC2026': 0.0,"
        " 'RMUC2027': 0.0, 'RMUL2027': 0.0}['",
        LaunchConfiguration('world'), "']"])
    amcl_init_y = PythonExpression([
        "{'RMUC': 0.0, 'RMUL': 0.0, 'RMUL2026': 0.0, 'RMUC2026': 0.0,"
        " 'RMUC2027': 0.0, 'RMUL2027': 0.0}['",
        LaunchConfiguration('world'), "']"])
    ################################### navigation2 parameters end ####################################

    # cartographer 纯定位的资产：map/<world>.pbstream（由 cartsographer 建图 + write_state 生成）
    carto_pbstream_dir = PathJoinSubstitution([rm_nav_bringup_dir, 'map', world]), ".pbstream"

    ################################ icp_registration parameters start ################################
    icp_pcd_dir = PathJoinSubstitution([rm_nav_bringup_dir, 'PCD', world]), ".pcd"
    # FAST-LIO 的 pcd 落盘路径（/map_save 服务写入），与 ICP 的底图同一路径 → 建图产物直接可被复用
    fastlio_pcd_out = PathJoinSubstitution([
        rm_nav_bringup_dir, 'PCD',
        PythonExpression(["'", LaunchConfiguration('world'), "' + '.pcd'"])])
    # 参数已回归 icp_registration 包自身 config/（R1），经 ament_auto_package INSTALL_TO_SHARE 安装
    # ★ 2026-10-05：与 small_point_lio 同一类修复 —— 惰性解析，缺包不再挡住别的组合（见文件顶部）
    icp_registration_params_dir = _PackageShareFile(
        'icp_registration', 'config', 'icp_registration_sim.yaml')
    # ★ 2026-10-05：新增 localization:=gicp 槽（GICP 精配准）—— 与 icp 槽同一份资产（PCD/<world>.pcd），
    #   参数回归 gicp_registration 包自身 config/（见 docs/localization_slots.md §1）
    # ★ 2026-10-05 同日：新增 localization:=small_gicp 槽 —— **与 gicp 槽共用这一份参数文件**，
    #   唯一差别是 launch 注入 backend='small_gicp'（文件里的默认值仍是 "pcl"）。
    #   ⇒ 两个槽位各自一行、互不干扰；文件里那个 backend 默认值**不代表推荐哪一个**，
    #     而是"单独跑本节点 / 不经验收的用法"时的保守默认（依据见
    #     docs/gicp_backend_small_gicp.md：两个后端是**对等**取舍）。
    # ★ 2026-10-05：同一类修复 —— 惰性解析，缺包只挡住 localization:=gicp / small_gicp 这两个槽位
    gicp_registration_params_dir = _PackageShareFile(
        'gicp_registration', 'config', 'gicp_registration_sim.yaml')
    # ★ 2026-10-28（契约 §4.16）：global_relocalizer:=scan_context 的参数（同 `_PackageShareFile`
    #   的惰性原则 —— 不选该槽位就永不 perform；缺包只挡这一条）。
    sc_relocalizer_params = _PackageShareFile(
        'scan_context_relocalizer', 'config', 'scan_context_relocalizer_sim.yaml')
    ################################# icp_registration parameters end #################################

    # Declare launch options
    declare_use_sim_time_cmd = DeclareLaunchArgument(
        'use_sim_time',
        default_value='True',
        description='Use simulation (Gazebo) clock if true')

    declare_use_lio_rviz_cmd = DeclareLaunchArgument(
        'lio_rviz',
        default_value='False',
        description='Visualize FAST_LIO or Point_LIO cloud_map if true')

    declare_nav_rviz_cmd = DeclareLaunchArgument(
        'nav_rviz',
        default_value='True',
        description='Visualize navigation2 if true')

    # ★ 2026-10-07 新增：Gazebo GUI 开关（**纯增量**：默认 True = 改造前行为）。
    #   为什么需要：用户 2026-10-07 反馈"gazebo 加载不出来"，而 RViz 一切正常。实测到两条
    #   独立原因（证据与复现见 docs/gazebo_gui_troubleshooting.md）：
    #     ① **`robot:=robot11` 的 `<visual>` mesh 让 gzclient 卡住**（不是"网络慢"这么笼统）：
    #        URDF 的 `package://robot11/...` 被 sdformat 改写成 `model://robot11/...`，
    #        该 URI 在 `GAZEBO_MODEL_PATH` 上解析不到 ⇒ `SystemPaths::FindFileURI()`
    #        无条件回落到 `ModelDatabase::GetModelPath(uri, forceDownload=true)` ⇒
    #        `GetModels()` 抢不到后台抓取线程的锁，于是打印
    #        "Waiting for model database update to complete..." 并**同步阻塞**。
    #        实测 stall：用户 19:50 = **48.03 s**、同机 20:13 = **76.34 s**、
    #        黑洞代理复现 = **99.67 s**（三次都是被 Ctrl-C / 拆代理打断的，**不设上限**）；
    #        同时 12 个 mesh 全部 `No mesh specified`（车在 Gazebo 里没有视觉）。
    #        ⇒ 治本是给 `model://robot11/...` 一个本地解析根（见该文档 §5.1）。
    #        ★ 2026-10-08：**已自动化** —— 本文件里的 `_gazebo_model_path_setup`（OpaqueFunction，
    #        排在 include gzserver/gzclient 之前）会按 slot 自动追加解析根，`robot:=robot11`
    #        现在**不需要**在命令行前缀 `GAZEBO_MODEL_PATH=…`；`robot11` 包自己也 export 了
    #        `${prefix}/..`（裸 gzserver/gzclient 入口的兜底）。实测见该文档 §5.1。下面这个
    #        `gazebo_offline` 开关因此只作"万一还是解析不到时不再等"的兜底。
    #     ② 本仓多个 bench/ab 脚本收尾会 `pkill -9 -x gzclient`（**全机**范围，不看
    #        GAZEBO_MASTER_URI）⇒ 别人正在看的 GUI 被打成 `exit code -9`（用户 16:55/16:56 那两次）。
    #   ⇒ gui:=False 一条命令无头跑，既不用事后 kill GUI，也不会被别人误杀。
    declare_mask_input_topic = DeclareLaunchArgument(
        'mask_input_topic', default_value='/localization/lio_world_cloud',
        description='动态障碍 Mask 的点云输入（默认 zlio 的 map 系点云）')
    declare_mask_z_min = DeclareLaunchArgument(
        # ★ 2026-11-11：地面在 zlio map 系里随距离抬高（gravity:=base 时 odom 倾斜 1.49°，
        #   12 m 窗口上高度差 0.31 m）。原来的 −0.02 会把**远端地面**收进障碍带 ⇒ 整片"地面墙"。
        #   抬到 0.30（≈离地 0.44 m）：切掉倾斜地面带，保留墙/场地元素。
        'mask_z_min', default_value='0.30',
        description='Mask 高度带下界（zlio map 系；0.30 用于切掉倾斜地面带）')
    declare_mask_impl = DeclareLaunchArgument(
        'mask_impl', default_value='costmap',
        description='动态障碍层实现：'
                    'costmap=STVL 的 2D 结果二值化（**推荐**，与 RViz 里看到的 costmap 同源）| '
                    'mask=mask_builder（z 带一刀切）。'
                      '★ 2026-11-13：**terrain 档已弃用**，节点已从本 launch 移除')
    declare_robot_height = DeclareLaunchArgument(
        'robot_height', default_value='0.45',
        description='terrain_layer 用：车体总高(m)，决定 PASS_UNDER 净空阈值')
    declare_mask_z_max = DeclareLaunchArgument(
        'mask_z_max', default_value='0.65',
        description='Mask 高度带上界（≈离地 0.79 m；更高的横杆可钻过去，不算障碍）')

    declare_gui_cmd = DeclareLaunchArgument(
        'gui',
        default_value='True',
        description='True（默认）= 起 Gazebo GUI（gzclient），与改造前逐字相同；'
                    'False = 只起 gzserver（无头）。RViz 由 nav_rviz/lio_rviz 单独控制，不受本开关影响'
    )

    #   在线模型库：默认行为不变（用 gazebo 自带的 http://models.gazebosim.org/）。
    #   True = 把 GAZEBO_MODEL_DATABASE_URI 指到 http://127.0.0.1:1/（连接立刻被拒）⇒
    #   后台清单抓取立刻失败、`UpdateModelCacheImpl()` 直接返回 ⇒ GUI 不再可能卡在"等模型库"。
    #   ⚠️ 它**不会**让车在 Gazebo 里出现（那是 ① 的 mesh 解析问题）。
    #   ⚠️ 不要用空串：gazebo 的 ModelDatabase::GetURI() 里 `result[result.size()-1]`
    #   对空串是越界读（UB）；实测虽没崩，但 URI 会退化成 `//database.config`。
    declare_gazebo_offline_cmd = DeclareLaunchArgument(
        'gazebo_offline',
        default_value='False',
        description='False（默认，行为不变）= gazebo 自带的在线模型库地址；'
                    'True = 指向 http://127.0.0.1:1/ ⇒ 启动不再等在线模型库'
                    '（推荐给"窗口在但世界/模型不出来"；想彻底好还要给 model:// 一个本地解析根）'
    )

    declare_use_minco_controller_cmd = DeclareLaunchArgument(
        'use_minco_controller',
        default_value='true',
        description='用 BIT(minco_controller) 时置 true：跳过 fake_vel_transform，'
                    '改由 world_vel_to_body 把世界系速度转成机体系发 /cmd_vel_chassis')

    declare_spin_speed_cmd = DeclareLaunchArgument(
        'spin_speed',
        # ★ 2026-10-07 Phase 3：默认值**按槽位**给（`robot:=robot11` ⇒ 0.0）。
        #   为什么：robot11 的四个轮子是**真 cylinder 碰撞**、云台 j10/j11 我们没有加控制器
        #   ⇒ "小陀螺"在仿真里既没有对应的执行机构、也不是这台车的实测行为；开着它只会让
        #   nav 看到的 base_link_fake 凭空转、而雷达（挂在 body 上）并不跟着转。
        #   本仓默认模型/其它槽位仍然 5.0（逐字节不变：只有 robot=='robot11' 才是 0.0）。
        default_value=_SlotSpinSpeedDefault(),
        description='fake_vel_transform 的小陀螺固定角速度 (rad/s)。'
                    '5.0 = 复现上游哨兵小陀螺行为（默认模型/其它槽位）；'
                    'robot:=robot11 的默认值 = **0.0**（该模型轮子是真 cylinder、云台无控制器，'
                    '仿真里既无执行机构也无实测依据）；0.0 = 角速度直通（等价普通 nav2）')

    # ★ 2026-10-28（契约 §4.16）：`global_relocalizer:=scan_context` 的节点定义。
    #   条件 = nav + 选了 scan_context + lio!=cartographer（cartographer 全包形态自己发 map→odom，
    #   不消费 /initialpose；它继续由 localization 槽的语义管）。默认 `none` ⇒ condition 恒假
    #   ⇒ 节点集/话题集/时序与改造前**逐字节相同**。
    #   参数：DB 路径按 world 惰性解析（缺文件响亮失败），其余走包内 YAML；
    #   `auto_start_delay_sec` 默认 8 s，等 LIO/TF（与 localization 组 4 s 起、gicp 7 s 起的既有
    #   时序同量级）。
    sc_relocalizer_node = Node(
        condition=IfCondition(PythonExpression([
            "'", LaunchConfiguration('mode'), "' == 'nav' and '",
            LaunchConfiguration('global_relocalizer'), "' == 'scan_context' and '",
            LaunchConfiguration('lio'), "' != 'cartographer'"])),
        package='scan_context_relocalizer',
        executable='scan_context_relocalizer_node',
        name='scan_context_relocalizer',
        output='screen',
        parameters=[
            sc_relocalizer_params,
            # ★ 2026-11-03：**level_frame 的唯一真源** = `_level_frame()`
            #   （gravity:=tf ⇒ odom_level；gravity:=lio ⇒ odom）。yaml 里原来写死 odom_level
            #   ⇒ 在 gravity:=lio 下那个帧不存在（SC 会静默用一个假帧）。参数 last-wins。
            {'use_sim_time': use_sim_time,
             'db_path': _WorldScDbFile(),
             'level_frame': _LevelFrame()},
        ],
    )

    # ★ 2026-11-03：**水平帧回读断言**（scan_context 槽）—— 读回节点**生效的** `level_frame`，
    #   与 `_LevelFrame()`（launch 派生值）比对；不一致/未设置 ⇒ ERROR + exit 1。
    #   为什么需要：写死 odom_level 在 `gravity:=lio` 下是**静默失败**（节点照跑、用错帧）。
    sc_level_frame_receipt = Node(
        condition=IfCondition(PythonExpression([
            "'", LaunchConfiguration('mode'), "' == 'nav' and '",
            LaunchConfiguration('global_relocalizer'), "' == 'scan_context' and '",
            LaunchConfiguration('lio'), "' != 'cartographer'"])),
        package='rm_utils',
        executable='level_frame_receipt.py',
        name='level_frame_receipt_sc',
        output='screen',
        parameters=[{'target_node': '/scan_context_relocalizer',
                     'param': 'level_frame',
                     'expected': _LevelFrame(),
                     'timeout_s': 90.0,
                     'strict': True}],
    )

    declare_world_cmd = DeclareLaunchArgument(
        'world',
        default_value='RMUL2026',
        description='Select world (map file, pcd file, world file share the same name prefix as the this parameter)')

    # ★ 2026-10-18：**仿真后端**槽位（`classic` | `gz`）。**纯增量**：
    #   · 不传（默认 `classic`）⇒ 本文件里每一个 Action、每一条命令行、每一处时序
    #     **逐字节不变**（`start_rm_simulation` 的 condition 恒为真 = "加了门但门一直开"）；
    #   · `gz` ⇒ 只把「起仿真世界」这一件事换成 Gazebo Fortress（ignition-gazebo6）：
    #     `rm_livox_gz_sim/launch/gz_sim.launch.py` 起 ign gazebo + /clock 桥 + TF，
    #     感知 / LIO / nav2 全部**原样**复用本文件后面的节点（契约对照见
    #     docs/fortress_sim_backend.md）。
    #   ⚠️ `gz` 档的两个硬要求（缺了**明确报错**，不静默跑错）：
    #     ① `robot:=robot11` —— 只有这个槽位在 gz 侧有 Fortress 化的模型生成路径；
    #     ② 雷达安装方式 = 唯一的 `sensor` 语义（倾角必须在 URDF 里，TF 才与物理一致）。gz 侧
    #        生成的 `<link><pose>` 也真的带 roll −0.5236 ⇒ 点云数字在**斜的传感器系**里。
    #        ★ 2026-10-27（契约 §4.15）：`robot11_mount` 已删除，**不需要再传**；gz_sim.launch.py
    #        自己的同名参数默认 `sensor`（本文件不再转发它）。
    # ★ 2026-11-03（用户要求）：把 LIO-SAM（3D 建图/回环）**融进本 launch**，
    #   不用再另开终端跑 `ros2 launch lio_sam sim.launch.py`。
    #   默认 False ⇒ 默认路径的行为/节点集合完全不变（只在传 lio_sam:=True 时多起 5 个节点）。
    #   ⚠️ LIO-SAM 自带 map→odom；本 launch 把它**全部 TF 改发到 /lio_sam/tf***，
    #      主栈的 map→odom 仍由 AMCL/slam_toolbox 唯一持有 ⇒ 不破坏"单一发布者"契约。
    declare_lio_sam_cmd = DeclareLaunchArgument(
        'lio_sam',
        default_value='False',
        description='True = 额外起 LIO-SAM（3D 建图/回环）：适配节点 livox_to_lio_sam + '
                    'imuPreintegration/imageProjection/featureExtraction/mapOptimization 四节点；'
                    'TF 走 /lio_sam/tf*，不影响主栈 map→odom。存图：'
                    '`ros2 service call /lio_sam/save_map lio_sam/srv/SaveMap "{resolution: 0.05}"`')
    declare_lidar_tilt_cmd = DeclareLaunchArgument(
        'lidar_tilt_rpy',
        default_value='',
        description='雷达安装倾角（rad，空格分隔 rpy）。空 = 用各模型自己的默认'
                    '（chassis 平放、robot11 30°）。例：-0.523598775598293 0 0 = 30° 下俯。'
                    '会同时写进 URDF 的雷达 origin 与 gz 侧传感器 link，保证 TF/点云一致。')
    declare_lio_sam_rviz_cmd = DeclareLaunchArgument(
        'lio_sam_rviz',
        default_value='False',
        description='True = 额外起一个**3D 建图专用 RViz**（Fixed Frame=odom，显示 '
                    '/lio_sam/mapping/map_global + cloud_registered + trajectory）。'
                    '只有 lio_sam:=True 时才有意义。')
    declare_lio_sam_delay_cmd = DeclareLaunchArgument(
        'lio_sam_start_delay',
        default_value='6.0',
        description='LIO-SAM 的启动延迟（s）：等 spawn 落定，避免 map 原点被出生下落污染')

    declare_sim_backend_cmd = DeclareLaunchArgument(
        'sim_backend',
        default_value='classic',
        choices=['classic', 'gz'],
        description='仿真后端：classic（默认；Gazebo Classic 11，本文件现行行为逐字节不变）'
                    '| gz（opt-in；Gazebo Fortress = ignition-gazebo6。需先跑 '
                    'tools/scripts/gzsim/fetch_and_patch_mid360.sh，且必须 '
                    'robot:=robot11；雷达安装方式自 2026-10-27 起固定为 sensor，不再有 '
                    'robot11_mount 参数）')

    # ★ 2026-10-07：机器人模型槽位（**opt-in**，默认值 = 本仓现行模型 ⇒ 现有行为不变）。
    declare_robot_cmd = DeclareLaunchArgument(
        'robot',
        default_value='',
        description="机器人模型槽位（留空 = 本仓默认模型）："
                    "'' → urdf/sentry_robot_sim_rigid.xacro（**单刚体底盘**；几何与 "
                    "urdf/sentry_robot_sim.xacro 逐条相等（轮 r=0.06、base_link 离地 0.06、"
                    "雷达 base_link+0.12,0,0.175 离地 0.226），差别只有①轮关节 continuous→fixed "
                    "②轮子对地摩擦 0.02 ⇒ planar_move 的角速度通道 4.3%→95.4%；"
                    "生成器 tools/scripts/regress/default_make_sim_xacro.py，"
                    "回退 --chassis articulated 或把 _ROBOT_SLOTS[''] 指回源文件）；"
                    "hzmirm → urdf/sentry_robot_hzmirm_sim.xacro（用户给的哨兵 URDF："
                    "雷达在云台头上 base_link+0,0,0.8、底盘 0.6x0.6x0.3、轮距 0.50/轴距 0.44；"
                    "运动学逐字保留，我们补 inertial/IMU/MID360/Livox 插件/底盘里程计）。"
                    "选 hzmirm 时 launch 会同时切到该模型的 linefit 参数文件并调整 lio_tf_adapter 杆臂。"
                    "robot11 → urdf/sentry_robot_robot11_sim.xacro（用户的哨兵 robot11：真 mesh 视觉、"
                    "真 inertial、雷达在底盘上斜 30° 下俯、离地 0.2595、足印内切 0.30/外接 0.3565；"
                    "碰撞件按实测换过 —— body 用 4 个 box 而不是 208 万面的原网格）。"
                    "选 robot11 时 launch 会调整 lio_tf_adapter 杆臂（含 30° 旋转补偿），"
                    "并切到该槽位专用的 linefit 参数（sensor_height=0.2595 + gravity_aligned_frame"
                    "=base_link）与 p2l 参数（target_frame=base_link，高度带改在重力系量）。"
                    "默认模型的改动（实测数字/影响面）见 docs/frame_contract_v3_measurements.md §20，"
                    "范围/数值对照见 docs/robot_models.md",
        choices=['', 'hzmirm', 'robot11', 'chassis'])

    # ★ 2026-10-21：robot:=robot11 的安装倾角与抬高都不再有 launch 开关：
    #   `livox_tilt_axis` / `livox_raise_m` 已删除（§28），`livox_tilt_rpy` 也不再由本 launch 传
    #   （§31 收口）：倾角的**唯一来源 = 上游 URDF 的 `body_to_livox.rpy`** → 生成器烘进生成物
    #   xacro 的 arg 默认值。要换倾角只能改上游 URDF + 重跑生成器；scratch 实验用
    #   `robot11_make_sim_xacro.py --livox-tilt-rpy "r p y"`（弧度，见契约 §4.12）。
    #   抬高冻结 0（上游几何）；xacro 仍保留 `livox_raise_m` arg 且默认 0 ⇒ 生成物逐字节不变。
    #   ⚠️ 这两个值都是"生成模型的输入"，不是运行时真值：安装 rpy/xyz 由 URDF 解析
    #   （`_parsed_livox_mount()`）唯一定义，所以删除开关不会改变默认路径。

    # ★ 2026-10-27（契约 §4.15）：`robot11_mount` **已删除**（不再声明；`--show-args` 里没有它）。
    #   它的唯一取值 `sensor` 的语义已烘进生成物 xacro 的 `<xacro:arg ... default="sensor"/>`，
    #   所以默认路径的 `robot_description` 逐字节不变（measurements §38）。
    #   ⚠️ 传这个参数**不会**被 ROS 2 当成错误（Humble 对未知 `name:=value` 静默接受，§28.4）；
    #   本 launch 用 `_check_removed_launch_args()` 在 t=0 **硬报错**，消息指向本节。
    #   历史三档（plugin/urdf/sensor）与取证见 docs/tilted_lidar_fidelity.md §J / 契约 §4.15。

    # ★★ 2026-10-21（契约 v3 §4.14）：**重力/水平帧的唯一用户开关** `gravity`。
    #   旧参数组（level_frame / gravity_align_mode / gravity_align_z_origin / z_origin_source）
    #   与两个初始化参数（lio_init_settle_s / lio_init_map_extrinsic）**只作为硬报错别名保留**：
    #   传非默认值 ⇒ t=0 停（`_check_gravity_contract`），消息指向 gravity。
    #   声明顺序：gravity 必须最先（`_level_frame` / `_effective_gravity_align_mode` 都读它）。
    declare_gravity_cmd = DeclareLaunchArgument(
        'gravity',
        default_value=_GRAVITY_DEFAULT,
        choices=list(_GRAVITY_MODES),
        description='重力/水平帧的唯一开关（契约 v3 §4.14）。'
                    'tf（默认）= odom 保持**原始**（IMU）世界、E1 关；局部代价图/静态边帧 = '
                    'odom_level（唯一发布者 odom_level_tf，latched；值从 URDF 的安装 rpy + 离地'
                    '高度 h 算，z=0 = 地面）；障碍层按 local_obstacle（默认 2D scan / stvl）。'
                    'base = odom 保持原始、**没有 odom_level 帧**、局部代价图 = odom；高度语义放在 '
                    '**base_link**（p2l target_frame=base_link、linefit gravity_aligned_frame='
                    'base_link）；局部障碍层强制**逐点**（cloud|stvl；显式 local_obstacle:=scan ⇒ '
                    '硬报错，因为 2D scan 平盘在斜 odom 里没有逐点高度 = §25 的 43.7% 半盲）。'
                    'lio = E1 hybrid 把 odom 摆正（**只对 lio:=small_point_lio**，其它 LIO 硬报错）；'
                    '局部代价图 = odom；z 原点 = 地面；障碍层按 local_obstacle。'
                    'raw = E1 关、局部代价图 = odom、障碍层照旧（2D scan 允许 = 复现 §25 的 off 半盲臂）。'
                    '旧名字（gravity_align_mode / gravity_align_z_origin / level_frame / '
                    'z_origin_source / lio_init_settle_s / lio_init_map_extrinsic）传非默认值 ⇒ '
                    't=0 硬报错。')

    # ★ 2026-11-02：**局部帧**独立开关（默认 map = 与全局同帧，高度语义一致）。
    declare_local_frame_cmd = DeclareLaunchArgument(
        'local_frame',
        # ★★ 2026-11-03：默认回 **odom_level**。实测 local_frame:=map 时，
        #   `local_costmap` 激活阶段要 base_link_fake→map，而 map 帧要等 AMCL 发出
        #   map→odom 才存在 ⇒ 报 `Invalid frame ID "map" ... frame does not exist` 持续 8 s+，
        #   导航栈直接卡在激活（这次的 controller_server 最后还 segfault 了）。
        #   想再试 map 帧，请在**定位已稳定**后显式传 `local_frame:=map`。
        default_value='',
        choices=['', 'map', 'odom_level', 'odom'],
        description='局部代价图 / behavior_server 的 global_frame（默认 map）。'
                    'map = 与全局同帧 ⇒ STVL 的 min/max 在两张图里是同一个物理高度，'
                    '且 isGoalReached 的 transformPose 同帧短路（不再刷 Transform data too old）；'
                    '代价 = 局部图会随 AMCL 的 map→odom 修正整体平移（重定位瞬间可能抖/拖影）。'
                    'odom_level = 老行为（连续、不跳变，但高度带要比全局低 0.138 m）；'
                    '空 = 完全按 gravity 派生（逐字节回到改动前）。')

    # ---- 旧参数：硬报错别名（保留声明只为让 --show-args 还能看到"它被 gravity 取代"）----
    declare_level_frame_cmd = DeclareLaunchArgument(
        'level_frame',
        default_value='odom_level',
        choices=['odom_level', 'odom'],
        description='[已删除 / 硬报错别名] 由 gravity 一次性决定：'
                    'tf ⇒ odom_level；base|lio|raw ⇒ odom。传非默认值（odom）⇒ t=0 停。'
                    '见 gravity 的 description / 契约 §4.14')

    declare_gravity_align_mode_cmd = DeclareLaunchArgument(
        'gravity_align_mode',
        default_value='auto',
        choices=list(_GRAVITY_ALIGN_MODES),
        description='[已删除 / 硬报错别名] E1 由 gravity 一次性决定：'
                    'lio ⇒ hybrid（只对 lio:=small_point_lio）；tf|base|raw ⇒ off。'
                    '传非默认值（off|urdf|imu|hybrid）⇒ t=0 停。见 gravity / 契约 §4.14')

    declare_gravity_align_z_origin_cmd = DeclareLaunchArgument(
        'gravity_align_z_origin',
        default_value='ground',
        choices=['sensor', 'ground'],
        description='[已删除 / 硬报错别名] z 原点由 gravity 一次性决定：'
                    'tf ⇒ ground + URDF 的 h；lio ⇒ E1b ground；base/raw ⇒ n/a。'
                    '传非默认值（sensor）⇒ t=0 停。见 gravity / 契约 §4.14')

    declare_lio_init_settle_cmd = DeclareLaunchArgument(
        'lio_init_settle_s',
        default_value='1.0',
        description='[已删除 / 硬报错别名] 初始化**不再等落定**（17e468d 起出生即落定；'
                    '落定门行为已硬编码为"不等"）。传非默认值 ⇒ t=0 停。见 gravity / 契约 §4.14')

    declare_lio_init_map_extrinsic_cmd = DeclareLaunchArgument(
        'lio_init_map_extrinsic',
        default_value='True',
        choices=['True', 'False'],
        description='[已删除 / 硬报错别名] 初始化地图**一律**用 R_IL·p + t_IL'
                    '（与逐点更新同口径；R_IL=I 的快路径与一般式逐位相同）。'
                    '传非默认值（False）⇒ t=0 停。见 gravity / 契约 §4.14')

    declare_z_origin_source_cmd = DeclareLaunchArgument(
        'z_origin_source',
        default_value='urdf',
        choices=['urdf', 'measured'],
        description='[已删除 / 硬报错别名] 静态边的 z 原点来源固定 = URDF 的 h_imu'
                    '（确定性、可跨跑比较）。传非默认值（measured）⇒ t=0 停。'
                    '见 gravity / 契约 §4.14')

    # ★ 2026-10-07 Phase 4：robot:=robot11 的**视觉 mesh 档位**。
    #   为什么需要（用户的 GUI 实测，见 docs/robot_models.md §12）：这台车的视觉是上游原始 STL，
    #   其中 `base_link.STL` 一项就是 **99 MiB / 2,078,226 三角形**（+ 云台 l11 8.8 MB / 17.6 万面）
    #   ⇒ 带 GUI 跑时 `gzclient` 被 SIGKILL（exit code -9）、`rviz2` 黑屏。
    #   decimated = 本相位的**专用视觉 LOD** `robot11_description/meshes/decimated/<link>.stl`
    #   （QEM 二次误差边折叠；整车 2,821,320 → **163,995** 面、141.07 → 8.20 MB；逐 mesh 的
    #   包围盒差/单向表面误差/三视剪影 IoU 全部量化在 inventory/visual_decimation.json）；
    #   full = 上游原始 STL（与 Phase 1~3 逐字节相同）。
    #   ⚠️ 只换 `<visual>`：`<collision>` 本来就是 76 个 box + 云台细盒 + cylinder（Phase 1/3 实测），
    #   一个字节都不动 ⇒ **物理/感知/契约完全不变**（`check_robot11_visual_slot.py` 的 A1/G5 断言）。
    declare_robot11_visual_cmd = DeclareLaunchArgument(
        'robot11_visual',
        default_value='decimated',
        description='仅 robot:=robot11：视觉 mesh 用哪一档。'
                    'decimated（默认）= **专用视觉 LOD** meshes/decimated/*.stl'
                    '（整车 2,821,320 → 163,995 面、141.07 → 8.20 MB，每 link ≤50k 面）；'
                    'full = 上游原始 STL（base_link.STL 103.91 MB / 207.8 万面）—— '
                    '用户 2026-10-07 的 GUI 跑就是这一档被杀掉 gzclient 的（§12/§13 有实测对照）',
        choices=['decimated', 'full'])

    # ★ 2026-10-27（契约 §4.15）：`turret_yaw_deg` / `turret_pitch_deg` **已删除**（不再声明；
    #   `--show-args` 里没有它们）。为什么它们曾经存在：`robot:=hzmirm` 上游 URDF 里两个云台关节
    #   都是 **fixed**，本仓**没有 gimbal 控制器** ⇒ 它们从来不是"控制量"，只是 spawn 时的**静态
    #   姿态**（默认 0/0 = 与上游数值等价）；pitch≠0 还会破坏雷达重力对齐。现在云台**固定**
    #   在 yaw=0 / pitch=0（生成物逐字节不变、`h = 0.8 m` 不变，measurements §38）。
    #   ⚠️ 传这两个参数会在 t=0 被 `_check_removed_launch_args()` **硬报错**（不静默忽略）。

    declare_mode_cmd = DeclareLaunchArgument(
        'mode',
        default_value='',
        description='场景形态（必填，三选一）: '
                    'mapping = 纯建图（Gazebo + LIO + 在线 SLAM 后端；【不起导航栈】）| '
                    'slam_nav = 边建图边导航（在线 SLAM 直接把 /map 与 map→odom 喂给 costmap；'
                    '不加载磁盘地图、不起任何重定位模块）| '
                    'nav = 先建图后导航（加载磁盘地图 + 必须指定 localization 重定位模块）')

    # ★ 2026-10-05：新增槽位值 'small_gicp'。三个 ICP 族重定位器（icp / gicp / small_gicp）在
    #   **槽位层面是三个并列的值**：跑 bench 的人只选一个，不必知道也不必配置"它是怎么实现的"
    #   （gicp / small_gicp 共用 gicp_registration 这个节点、共用同一套 GICP 数学、只换库 ——
    #    其中的 backend 由下面各自的 launch 分支**注入**，无需改 YAML、无需 -p backend:=...）。
    declare_localization_cmd = DeclareLaunchArgument(
        'localization',
        default_value='',
        choices=['', 'amcl', 'beluga', 'slam_toolbox', 'icp', 'gicp', 'small_gicp', 'cartographer'],
        description='仅 mode:=nav 生效。重定位模块（选一个即可，实现细节无需关心）: '
                    'amcl（2D 栅格图）| beluga（beluga_amcl —— AMCL 的现代实现，'
                    '与 amcl 同资产（2D 栅格图）/同契约/同 lifecycle 形态，需 ros-humble-beluga-amcl）| '
                    'slam_toolbox（需 map/<world>.posegraph）| '
                    'icp（PCL ICP，需 PCD/<world>.pcd，初值敏感）| '
                    'gicp（PCL GICP，需 PCD/<world>.pcd，初值敏感）| '
                    'small_gicp（small_gicp 实现，需 PCD/<world>.pcd，初值敏感）| '
                    'cartographer（纯定位，需 map/<world>.pbstream）；'
                    'icp / gicp / small_gicp 三者都吃同一份 PCD/<world>.pcd，'
                    '初值都给 /initialpose（RViz 2D Pose Estimate）或 initial_pose 参数；'
                    '留空 = 回退用法，直接用 LIO 当绝对定位并由静态桥补帧')

    # ★ 2026-10-28（契约 §4.16）：`global_relocalizer` 槽 —— **全局重定位器**（可选）。
    #   默认 `none` = 当前行为（不新增节点/话题）；`scan_context` = 起 scan_context_relocalizer。
    #   它与 `localization` **正交**：后者持有 map→odom，前者只发 `/initialpose` 假设（I3/I4）。
    declare_global_relocalizer_cmd = DeclareLaunchArgument(
        'global_relocalizer',
        default_value='none',
        choices=['none', 'scan_context'],
        description='全局重定位器槽（与 localization 正交；只发 /initialpose + ~/health，绝不发 TF）: '
                    'none（默认，当前行为不变）| '
                    'scan_context（Scan Context keyframe DB 检索 —— 需预先建 '
                    'PCD/<world>_sc_db.npz；`mode:=nav` 时生效，缺 DB 会响亮失败）。'
                    '为 localization:=gicp|small_gicp|icp|amcl 等提供"没有先验"时的粗位姿。')

    declare_LIO_cmd = DeclareLaunchArgument(
        'lio',
        default_value='fastlio',
        # ★ 2026-10-05：新增 'small_point_lio'（RM26 东莞理工 ACE 的 Point-LIO 2~3× 加速变体，
        #   vendored MIT，pin 688d75c；与 fastlio/pointlio 同级、可 A/B。默认值不变。）
        choices=['fastlio', 'pointlio', 'small_point_lio', 'none', 'cartographer'],
        description='里程计源（谁发 odom→base_link）: fastlio | pointlio | '
                    'small_point_lio（vendored Yancey2023/small_point_lio，**自己直发 odom→base_link，'
                    '因此不经过 lio_tf_adapter**；无 /odom 之外的 path 话题）| '
                    'none（不启动 LIO，需外部提供 odom/TF，如轮式里程计）| '
                    'cartographer（**全包形态**：cartographer 兼任里程计源 → 同时跳过 mapper 槽与 '
                    'localization 槽；mode:=nav 时用 map/<world>.pbstream 做纯定位。'
                    '它不发 /odom 话题 → nav:=teb 不适用，用 rpp/dwb。见 docs/tf_interface_contract.md；'
                    'small_point_lio 的契约、验证与回退见 docs/lio_slots.md）')

    declare_nav_cmd = DeclareLaunchArgument(
        'nav',
        default_value='rpp',
        # ★ 2026-09-26：新增 'mppi'（A/B 对照用；默认仍是 rpp ⇒ 现有已验证路径零影响）。
        # ★ 2026-10-05：nav 现在只决定 **controller 槽位文件**（nav2_params_sim_controller_<nav>.yaml），
        #   由它与公共段 base 组合，不再是「一个组合一份 full copy」（见 docs §J）。
        # ★ 2026-11-13：新增 'bit'（BIT 的 MINCO MPC，实验档；参数 nav2_params_sim_controller_bit.yaml）
        choices=['rpp', 'dwb', 'teb', 'mppi', 'rm_mpc', 'rm_tdt_local', 'bit'],
        description='Choose local planner variant: rpp | dwb | teb | mppi '
                    '(对应 rm_navigation/params/nav2_params_sim_controller_<nav>.yaml，'
                    '与公共段 nav2_params_sim_base.yaml 按顺序叠加；'
                    'mppi = nav2_mppi_controller::MPPIController，A/B 用；回退 = 省略本参数或 nav:=rpp)')

    declare_planner_cmd = DeclareLaunchArgument(
        'planner',
        default_value='navfn',
        # ★ 2026-11-13：新增 'bit'（BIT 的 MINCO 全局规划，实验档；nav2_params_sim_planner_bit.yaml）
        choices=['navfn', 'smac2d', 'tdt', 'bit'],
        description='全局规划器槽位（A/B 对照用，只换 planner_server 的 GridBased，其它一律不动）: '
                    'navfn = 已验证默认（不要动；nav2_navfn_planner/NavfnPlanner）；'
                    'smac2d = COD 2026 风格的代价感知 A*（nav2_smac_planner/SmacPlanner2D，'
                    'cost_travel_multiplier 越大越贴通道中心），只用于 A/B。'
                    '对应 rm_navigation/params/nav2_params_sim_planner_navfn.yaml 与 '
                    'nav2_params_sim_planner_smac2d.yaml（planner_server 槽位，与公共段 base 叠加）；'
                    '回退 = 省略本参数或 planner:=navfn')

    declare_global_obstacle_cmd = DeclareLaunchArgument(
        'global_obstacle',
        default_value='stvl',
        description='全局代价地图实时障碍来源（bench 可切换槽位）: '
                    'stvl = 3D 体素层(STVL，吃 /segmentation/obstacle，默认保持原行为) | '
                    'scan = 2D 障碍层(吃 /scan，与 local_costmap 同源，把"什么算障碍"收敛到感知域 p2l 一处) | '
                    'none = 只用 static+inflation（全局看不到实时障碍）')

    declare_use_world_vel_to_body_cmd = DeclareLaunchArgument(
        'use_world_vel_to_body', default_value='false',
        description='是否启用 世界系→机体系 速度转换（BIT/MPC 专用）。'
                    'T-DT 控制器直接发机体系 ⇒ 默认 false；'
                    '开着会与控制器**抢 /cmd_vel_chassis**（汽车不动）。')

    declare_tf_stamp_ahead_cmd = DeclareLaunchArgument(
        'tf_stamp_ahead', default_value='0.04',
        description='我方适配器发 odom→base_link 的时间戳前瞻（秒）。'
                    '0.04 = 历史默认（解决 nav2 costmap 激活时"永远差一拍"）；'
                    '0.0 = 严格 now()，用于验证时间戳是否干净（可能让 costmap 报 Requested time 超限）')

    declare_use_zlio_tf_adapter_cmd = DeclareLaunchArgument(
        'use_zlio_tf_adapter', default_value='false',
        description='是否由我方的 zlio_tf_adapter 补发 odom→base_link TF。'
                    'false（默认）= 由 zlio 前端自己发（body_frame=imu_link）；'
                    'true = 回退到我方适配器。')

    declare_local_obstacle_cmd = DeclareLaunchArgument(
        'local_obstacle',
        default_value='scan',
        choices=['scan', 'cloud', 'both', 'stvl', 'stvl_both'],
        description='局部代价地图障碍来源（bench 可切换槽位）: '
                    'scan = 只吃 /scan（默认，原行为；链路单点） | '
                    'cloud = 只吃 /segmentation/obstacle 点云直投（不经 p2l，无近距盲区） | '
                    'both = 双源冗余（scan + cloud，任一路挂掉仍能避障） | '
                    'stvl = 3D 体素层（SpatioTemporalVoxelLayer，吃 /segmentation/obstacle，'
                    '带 0.5s 时间衰减，与 global_obstacle:=stvl 同款 = COD 2026 的双图做法） | '
                    'stvl_both = stvl + scan + cloud（冗余最多、CPU 最贵；未做 bench 实测）。'
                    '开关表 = rm_navigation/launch/navigation_launch.py 的 LOCAL_OBSTACLE_LAYER_TABLE；'
                    '实测见 docs/stvl_local_costmap.md')

    # ★ 2026-10-20：局部 2D scan 高度带下界的**小负余量**（缺陷 "b"；§26）。
    #   现状（§25）：hybrid 默认档 local `/scan` 771/771 在带内，但**最低端点只有 +0.007 m**，
    #   而 LIO z 漂移 −0.065…−0.077 ⇒ 只剩 7 mm，一次小扰动就会让波束整批掉出 `[0,2)`、nav2
    #   静默丢点、默认档退回 `off` 的 kept-y 单侧"半盲"状态。默认 −0.05 ⇒ 余量 57 mm。
    #   只作用于**局部 2D scan**（`obstacle_layer` 的两道 min 闸）；STVL 的带、全局 `−1.0`
    #   覆盖、`max 2.0` 都不动。回滚 = `scan_band_min:=0.0`（覆盖层不命中 ⇒ 参数文件逐字节回到
    #   改动前）。取值域 [−1.0, 0.0]：正数会把下界抬高 ⇒ 硬报错。
    declare_scan_band_min_cmd = DeclareLaunchArgument(
        'scan_band_min',
        default_value=_SCAN_BAND_MIN_DEFAULT,
        description='局部 2D scan 高度带**下界**（米；默认 -0.05，回滚 0.0）。只改 '
                    '`local_costmap.obstacle_layer[.scan].min_obstacle_height` 两处（nav2 两道 z 闸），'
                    '`max_obstacle_height` 仍是 2.0；STVL 的 3D 带与全局 `global_obstacle:=scan` 的 '
                    '−1.0 覆盖都不受影响。0.0 = 覆盖层不命中 ⇒ 与改动前逐字节相同。'
                    '背景：§25 hybrid 最低波束端点 +0.007 m vs LIO z 漂移 −0.065…−0.077 m（余量 7 mm）')

    # ★ 2026-10-21：`band_guard` —— nav2 高度带**静默丢波束**的只读诊断（opt-in）。
    #   默认 False = **节点集/参数/时序与改造前完全一致**（这个 Node 的 condition 恒假，
    #   launch 不会起它；只有多一条 launch 参数声明）。见
    #   docs/frame_contract_v3_measurements.md §17。
    declare_band_guard_cmd = DeclareLaunchArgument(
        'band_guard',
        default_value='False',
        choices=['True', 'False'],
        description='False（默认，行为不变）= 不起 band_guard；True = 起只读诊断节点 '
                    '`rm_utils/band_guard.py`：订阅 /scan + TF，回读两张 costmap 的**生效**'
                    '高度带参数，若 in-band==0（ERROR）/ <10%（WARN）/ kept-y 单侧（WARN）就'
                    '打日志 + 发 /band_guard/status(JSON)。**不改任何数据/控制路径**。'
                    '只在 mode:=nav|slam_nav 生效。')

    declare_mapper_cmd = DeclareLaunchArgument(
        'mapper',
        default_value='slam_toolbox',
        choices=['cartographer', 'slam_toolbox', 'none'],
        description='Choose 2D mapping backend (only mode:=mapping): slam_toolbox | cartographer | '
                    'none（关闭 2D 建图；T-DT/z-localization 自建 3D 先验时用它）')

    # ★ 2026-10-29（meas §46.3）：slam_toolbox 的**节点密度**覆盖（只影响 mode:=mapping 的
    #   slam_toolbox；<=0 = 用 `_MAPPER_PARAMS_BY_WORLD` 的 per-world 槽）。默认 -1 ⇒
    #   2027 = 槽值、2026 = 参数文件原值（0.2/0.2）⇒ 默认路径**逐字节不变**。
    #   ★ 2026-10-30（meas §48）：2027 槽值从 0.6/0.5 换成 A/B 赢家的 0.5/0.3（仍是 -1 默认）；
    #     下面两条 description 里的 "0.6/0.5" 是**故意冻结**的历史文本 —— 改了会让
    #     `ros2 launch ... --show-args` 不再逐字节相同；实际生效值以槽表 / §48 为准。
    #   给 0.2/0.2 = 复现 §45.2 的坏 map→odom（A/B 对照用）。
    declare_slam_min_travel_distance_cmd = DeclareLaunchArgument(
        'slam_min_travel_distance',
        default_value='-1.0',
        description='slam_toolbox minimum_travel_distance 覆盖（m；<=0 = 用 per-world 槽：'
                    '2027 = 0.6，2026 = 参数文件的 0.2）。只影响 mode:=mapping 的 slam_toolbox。')
    declare_slam_min_travel_heading_cmd = DeclareLaunchArgument(
        'slam_min_travel_heading',
        default_value='-1.0',
        description='slam_toolbox minimum_travel_heading 覆盖（rad；<=0 = 用 per-world 槽：'
                    '2027 = 0.5，2026 = 参数文件的 0.2）。只影响 mode:=mapping 的 slam_toolbox。')

    # ★ 2026-10-06：新增 **地面分割槽位** `ground`。
    #   为什么需要它：现有链路的"什么算障碍"由 linefit 一家决定（每扇区直线拟合 + 硬
    #   `max_dist_to_line`）。linefit 在**斜面**上会把坡道/路缘判错（坡面点超出垂直容差 ⇒ 判成障碍
    #   ⇒ p2l 投出一圈"假墙" ⇒ 2D 图歪）。Patchwork++ 用**自适应平面拟合**（RNR/RVPF/GLE/TGR），
    #   对坡面天然友好 ⇒ 需要能在**不改任何别的槽位/参数文件**的前提下 A/B 两者。
    #   契约（两者必须一致，否则下游要跟着改）：同一个输入话题、同一对输出话题
    #   （/segmentation/obstacle + /segmentation/ground）、同一消息类型、同一帧处理、同一 QoS，
    #   且**每个输入点必属 ground 或 obstacle 之一**。
    #   ⇒ 由**条件**保证互斥：同一时刻只有一个分割器在跑，绝不会有第二个 /segmentation/* 发布者。
    #   默认 `linefit` = 现有行为**逐字节不变**（linefit 节点照旧无条件逻辑，只是多了一层恒真的条件）。
    #   对照表 / 参数来源 / A/B 实测 / 回退见 docs/ground_segmentation_slots.md。
    declare_ground_cmd = DeclareLaunchArgument(
        'ground',
        default_value='linefit',
        choices=['linefit', 'patchwork'],
        description='地面分割器槽位（A/B 对照用，只换"谁发 /segmentation/*"，其它一律不动）: '
                    'linefit = 已验证默认（linefit_ground_segmentation_ros，每扇区直线拟合 + '
                    'max_dist_to_line 硬容差；参数在 linefit_ground_segmentation_ros/config/'
                    'segmentation_sim.yaml）| '
                    'patchwork = Patchwork++（url-kaist/patchwork-plusplus，BSD-2-Clause，vendored '
                    '在 patchwork_ground_segmentation 包内，pin 3e6903a1 = v1.4.1；自适应平面拟合，'
                    '坡面更稳；参数在 patchwork_ground_segmentation/config/'
                    'ground_segmentation_sim.yaml）。'
                    '两者同契约 ⇒ 下游（pointcloud_to_laserscan / STVL / costmap）零改动、互斥切换；'
                    '回退 = 省略本参数或 ground:=linefit')

    # ★ 2026-10-06：以下 5 个参数 = 「在上次基础上继续建图」+ 场地隔离（详见文件中部那段说明与
    #   docs/continue_mapping.md）。全部是**新增**的、有默认值 ⇒ 不传时现有行为逐字节不变
    #   （唯一例外见 map_autocontinue：它默认 True，会在**同名存档已存在**时改成"续建"；
    #    本仓库现有 map/*.posegraph 只有 RMUC / RMUL 两份旧图，且它们没有 sidecar
    #    ⇒ 默认 world:=RMUL2026 时 map/RMUL2026.posegraph 根本不存在 ⇒ 仍然是从零建图）。
    declare_map_name_cmd = DeclareLaunchArgument(
        'map_name',
        default_value='',
        description='存档基名（续建/保存都用它，同名覆盖）。留空 = 取 <world>。'
                    '存档落在 map/<map_name>.{posegraph,data} + map/<map_name>.meta.yaml；'
                    '3D 先验落在 PCD/<map_name>.pcd + PCD/<map_name>.meta.yaml。'
                    '换场地怕串味时给每个 world 一个独立名字（如 RMUC2026_home / RMUL2026_home）')

    declare_map_autocontinue_cmd = DeclareLaunchArgument(
        'map_autocontinue',
        default_value='True',
        description='True = 若 map/<map_name>.posegraph 存在则**反序列化并接着建**（slam_toolbox '
                    'map_file_name + map_start_pose），不存在则从零建（两种情况都会在日志里明确写出路径）；'
                    'False = 永远从零建（旧存档原封不动，保存时才会被同名覆盖）')

    declare_map_start_pose_cmd = DeclareLaunchArgument(
        'map_start_pose',
        default_value='[0.0, 0.0, 0.0]',
        description='续建时告诉 slam_toolbox「机器人现在在**那张旧图**的哪个位姿」（x, y, theta，map 系）。'
                    '本工程 map 系 = 出生点相对系 ⇒ 机器人在出生点重生时 [0,0,0] 对任何 world 都正确；'
                    '只有"这次不在出生点起"才需要改')

    declare_map_allow_world_mismatch_cmd = DeclareLaunchArgument(
        'map_allow_world_mismatch',
        default_value='False',
        description='False（默认）= 存档 sidecar 记录的 world/出生点与本次不一致、或存档没有 sidecar'
                    '（旧版存档）时**拒绝加载并终止 launch**（防止把两个场地的图叠在一起）；'
                    'True = 显式承担风险、跳过隔离检查（日志会一直提醒）。'
                    '只想从零建图请改用 map_autocontinue:=False，不要用这个参数')

    declare_cloud_accumulator_cmd = DeclareLaunchArgument(
        'cloud_accumulator',
        default_value='False',
        description='仅 mode:=mapping 生效。True = 额外起 3D 点云累加器（cloud_accumulator 包）：'
                    '把 LiDAR 点云按 TF 变换到 map 系、体素下采样后累积，服务 save/load 让 '
                    'PCD/<map_name>.pcd 这份 3D 先验也能**跨会话续建**（同样受 world/spawn 守卫保护）。'
                    '默认 False：它是只读消费者（不发 /map、不发 TF，不碰 map→odom 与 /segmentation 契约），'
                    '但属新增路径、还没做长跑验收 ⇒ 先关着，要用显式打开')

    # ★ 2026-10-21（§24）：累加器的**累积坐标系**（`map` | `odom`）。默认 `map` = 与改造前逐字节相同。
    #   为什么需要它（实测，见 docs/frame_contract_v3_measurements.md §23.9#1 / §24.5）：
    #   累加器按 `TF(target_frame ← livox_frame)` 的**当前值**把每帧点搬进 target_frame，
    #   而 `slam_toolbox` 会在整跑过程中不断修正/跳变 `map→odom` ⇒ **已经积进去的点不会跟着动**
    #   ⇒ 同一面墙被画成多条弧带（"鬼影"，实测墙面残差散布 0.2–0.4 m）。
    #   `odom` 档：LIO 的 `odom→livox_frame` 是**平滑**的（没有跳变）⇒ 云内部刚性、无鬼影；
    #   落盘后由调用方用**一次** `map←odom` 刚体变换把 PCD 搬进 `map`（sidecar 的 `frames`
    #   仍然写 `map`，因为最终资产确实在 map 系）。2D 栅格那一侧完全不受影响（它自己闭环）。
    declare_cloud_accumulator_target_frame_cmd = DeclareLaunchArgument(
        'cloud_accumulator_target_frame',
        default_value='map',
        description='cloud_accumulator 的累积坐标系：map（默认 = 历史行为）| odom。'
                    'map 档会被 slam_toolbox 的 map→odom 修正撕裂出鬼影（§23.9#1）；'
                    'odom 档把累积放进平滑的 LIO 世界系、落盘后再用一次 map←odom 搬进 map。'
                    '只影响 3D 先验，不影响 /map、map→odom、/segmentation 的单一发布者契约')

    # ★ 2026-10-06（事故当天追加）：续建后的**一次性**一致性检查（详见 docs/continue_mapping.md §8）
    #   动机：场地隔离守卫只管"world/spawn 对不对"，管不了"图本身歪了"——
    #   当天用户续建的 map/RMUC2026.posegraph 里已经含有一段 LIO 退化（ATE max 1.15 m），
    #   加载进来的图与真实场地不一致 ⇒ 建出来的图/定位"飘"。
    #   做法：续建时额外起一个**一次性**小节点（rm_utils/map_resume_check.py），
    #   它只订阅 /tf、不发任何话题/TF（「map→odom 单一发布者」契约逐字不变）；等 TF 可用 + 静置/
    #   收敛窗口（map_resume_check_delay）结束后判两条：① 自基线以来 map→odom 被修正了多少
    #   （图歪了会把位姿拉走，这条不需要机器人静止）② 实测 map→base_link 与**存档记录的
    #   map_start_pose** 的绝对偏差（只在"一步没动"时参与，抓"起点被挪/存档被 doctored"）。
    #   超阈值就喊响并可（strict）直接收栈 —— 两条判据的取舍见 docs/continue_mapping.md §8.3。
    #   ⚠️ 它由 launch 在 t=0 与其它节点**并行**起，自己的定时器负责等待 ⇒ 不推迟任何节点的启动；
    #      只有真的续建（map_file_name 有值）时才起；从零建图时压根不创建这个节点。
    declare_map_resume_check_cmd = DeclareLaunchArgument(
        'map_resume_check',
        default_value='True',
        description='True（默认）= 续建后做一次"加载的位姿图 vs 出生点"一致性检查（只喊不拦）；'
                    'False = 完全关掉这个检查（只续建、不体检）')

    declare_map_resume_check_delay_cmd = DeclareLaunchArgument(
        'map_resume_check_delay',
        default_value='8.0',
        description='续建一致性检查的**静置/收敛窗口**（秒）：从"第一次拿到 map→base_link"（= slam_toolbox '
                    '已反序列化完并开始发 TF）起算，等这么久再采样，让扫描匹配先收敛。')
    declare_map_resume_check_strict_cmd = DeclareLaunchArgument(
        'map_resume_check_strict',
        default_value='False',
        description='True = 检查不通过时**直接收栈**（检查节点退出码 1 ⇒ launch 收掉所有节点）；'
                    'False（默认）= 只打响亮 WARNING，继续跑')
    declare_map_resume_check_pos_tol_cmd = DeclareLaunchArgument(
        'map_resume_check_pos_tol',
        default_value='0.5',
        description='位置偏差阈值（m）。实测健康的 LIO 重启一致性在厘米级，0.5 m 留给扫描匹配收敛与'
                    '里程计补偿的余量；当天事故的 ATE max 是 1.15 m ⇒ 0.5 能抓住。')
    declare_map_resume_check_yaw_tol_deg_cmd = DeclareLaunchArgument(
        'map_resume_check_yaw_tol_deg',
        default_value='10.0',
        description='偏航偏差阈值（度），同上口径。')

    # ★ 2026-10-06（事故后追加）：**会话播报器**（map_session_announcer.py）。
    #   动机：`map_archive.sh save`（另一个终端）以前靠读 `<map_dir>/.session.yaml` 猜名字，
    #   而那个文件会被任何后启动的 launch 覆盖 —— 当天用户给自己那套栈（map_name:=RMUC2026_v2）
    #   跑 save，却被写到了并发测试栈的名字（RMUC2026_dropab_ab_g_long）上（31.89 MB 位姿图）。
    #   播报器把"本次会话是谁"挂到 ROS 图上（latched 话题 /map_session/info + 服务
    #   /map_session/query），并自检"图上是否只有一个 /slam_toolbox、且它提供
    #   /slam_toolbox/serialize_map"⇒ save 拿到的名字**来自活栈本身**，谁也没法覆盖。
    #   它是**只发布**的附加节点：不发 /map、不发 TF、不订阅、不改任何既有节点/时序；
    #   关掉它也只是少一条证据（save 会退到"活 launch 进程命令行 / .session.yaml + 活性证明"，
    #   两条都不成立就拒绝写盘）。详见 docs/continue_mapping.md §11。
    declare_map_session_announce_cmd = DeclareLaunchArgument(
        'map_session_announce',
        default_value='True',
        description='True（默认）= 起会话播报器 map_session（只广播"本次 launch 用了哪个 map_name/'
                    'world/存档基名/出生点/session_id"，供 map_archive.sh save 当场核对；'
                    '只发布，不影响建图）；False = 不起（save 需要 --name 或依赖活进程/文件证据）')

    # ★ 2026-12-23：Gazebo 世界/机器人 spawn 挪到 sim_world.launch.py（本文件只做编排）。
    sim_world = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(rm_nav_bringup_dir, 'launch', 'sim_world.launch.py')),
        launch_arguments={
            'world': world,
            'use_sim_time': use_sim_time,
            'robot': LaunchConfiguration('robot'),
            'robot11_visual': LaunchConfiguration('robot11_visual'),
            'lidar_tilt_rpy': LaunchConfiguration('lidar_tilt_rpy'),
            'sim_backend': LaunchConfiguration('sim_backend'),
            'gui': gui,
            'gazebo_offline': gazebo_offline,
        }.items(),
    )


    # ★ 2026-11-03：LIO-SAM 入口（只在 lio_sam:=True 时执行）。
    #   路径惰性解析：没装 lio_sam 包时，只有真的传 lio_sam:=True 才会报错。
    start_lio_sam = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            [_PackageShareFile('lio_sam', 'launch', 'sim.launch.py')]),
        launch_arguments={
            'start_delay': LaunchConfiguration('lio_sam_start_delay'),
            'rviz': LaunchConfiguration('lio_sam_rviz'),
        }.items(),
        condition=IfCondition(LaunchConfiguration('lio_sam')),
    )

    bringup_imu_complementary_filter_node = Node(
        package='imu_complementary_filter',
        executable='complementary_filter_node',
        name='complementary_filter_gain_node',
        output='screen',
        # 参数已回归 imu_complementary_filter 包 config/（R1）
        parameters=[os.path.join(get_package_share_directory('imu_complementary_filter'), 'config', 'imu_filter_params.yaml')],
        remappings=[
            ('/imu/data_raw', '/livox/imu'),
        ]
    )

    # ★ 2026-10-21（契约 §4.12，**按实车改约定**）：`robot11_mount:=sensor` 的
    #   `gravity_aligned_frame: base_link` **覆盖文件已删除** —— 点云现在本来就是**水平**的
    #   （`base_link→livox_frame` rpy=0、插件把点旋进这个帧），linefit 槽位那份
    #   `segmentation_sim_robot11.yaml`（`sensor_height: 0.2595` + `gravity_aligned_frame: ""`）
    #   的语义重新成立 ⇒ 与原 'plugin' 档走同一份参数文件。
    # ★★ 2026-10-29（契约 §4.12.3，**实车分解**的最后一步）：驱动器那样的外参。
    #   链路：`livox_physical`（物理斜 30°，mesh + 射线传感器都挂它）→ 插件发
    #   `/livox/lidar_raw`（点表达在**斜的**物理系）→ 本节点旋 Rx(+30°)（= 安装倾角的逆）
    #   → `/livox/lidar` + `frame_id=livox_frame`（**水平**数据帧）。
    #   ⇒ 下游（linefit / p2l / LIO）看到的仍是水平的 `/livox/lidar`，数据链一字未改。
    #   旋转默认**从 TF 读** `livox_frame←livox_physical`（唯一真源 = URDF 的 body_to_livox_physical）；
    #   其它机器人模型没有 `/livox/lidar_raw`（插件仍直接发 `/livox/lidar`）⇒ 本节点是空转，无副作用。
    bringup_livox_cloud_extrinsic_node = Node(
        package='cloud_accumulator',
        executable='livox_cloud_extrinsic',
        name='livox_cloud_extrinsic',
        output='screen',
        parameters=[{
            'use_sim_time': use_sim_time,
            'input_topic': '/livox/lidar_raw',
            'output_topic': '/livox/lidar',
            'frame_id': 'livox_frame',
            'source_frame': 'livox_physical',
            'extrinsic_rpy': [0.523598775598293, 0.0, 0.0],
            'use_tf': True,
        }],
    )

    def _linefit_node(params, condition):
        return Node(
            package='linefit_ground_segmentation_ros',
            executable='ground_segmentation_node',
            output='screen',
            # ★ 2026-09-23 修复：原来漏了 use_sim_time ⇒ 这个节点跑在**墙钟**上，而全链路（plugin/scan/
            #   costmap/AMCL/tf）都是仿真钟。它的输出戳虽然抄自输入（所以看起来还好），但任何依赖
            #   "本节点时钟"的逻辑（tf2 Buffer 的缓存窗口、超时判定）都会用错时间轴。
            parameters=params,
            condition=condition,
        )

    #   ↑ 与 2026-10-07 起的行为**逐个参数文件相同**。
    # ★ 2026-10-06：地面分割槽位 ground（默认 linefit ⇒ 本节点照旧启动，行为不变）。
    #   ⚠️ 历史（2026-10-09→2026-10-21）：曾有一个"`robot11_mount:=sensor` 专属、多一层
    #   `gravity_aligned_frame: base_link` 覆盖文件"的互斥 linefit；该覆盖文件已随 §4.12 删除，
    #   本文件现在只有 `linefit` 与 `gravity:=base` 两份互斥节点（见下）。
    # ★★ 2026-10-21（契约 §4.14）：`gravity:=base` 的**第二份互斥 linefit**（同一个节点名/可执行
    #   文件，只多一个 `gravity_aligned_frame: base_link` 覆盖键）。
    #   为什么 base 档要它：base 档把"高度语义"放在 base_link —— linefit 的 sensor_height 是
    #   "雷达在传感器系下离地高度"，只有先把点旋进 base_link（= 重力对齐的车体系）这个数才成立；
    #   默认档（tf）点云本来水平 ⇒ 保持 `gravity_aligned_frame: ""`（参数表与今天逐字段相同）。
    _linefit_common_params = [segmentation_params, *traversability_params_list, self_mask_params,
                              near_ground_params, {'use_sim_time': use_sim_time}]
    bringup_linefit_ground_segmentation_node = _linefit_node(
        list(_linefit_common_params),
        IfCondition(PythonExpression([
            "'", LaunchConfiguration('ground'), "' == 'linefit' and '",
            _Gravity(), "' != 'base'"])))
    bringup_linefit_ground_segmentation_node_base = _linefit_node(
        [*_linefit_common_params, {'gravity_aligned_frame': 'base_link'}],
        IfCondition(PythonExpression([
            "'", LaunchConfiguration('ground'), "' == 'linefit' and '",
            _Gravity(), "' == 'base'"])))

    # ★ 2026-10-06：ground:=patchwork —— 与上面 linefit 节点**同契约**的替代分割器。
    #   参数文件用惰性 substitution 解析（_PackageShareFile）：这样"没构建过
    #   patchwork_ground_segmentation 包"时，只要不选这个槽位，`--show-args` 与其它槽位组合
    #   都不会被它挡住（理由见本文件顶部那段"描述构建期陷阱"）。
    # ★ 2026-11-06：T-DT 规划器的动态障碍 Mask 生产者（planner:=tdt 时自动启动）
    # ★★ 2026-11-08：Mask 输入默认改成 **zlio 的 /localization/lio_world_cloud**
    #   （已经是 map 系 ⇒ 不需要 TF；z 带按实测地面 z≈−0.14 校准到"离地 0.12~1.24 m"）。
    #   想回到 patchwork 的老路：mask_input_topic:=/segmentation/obstacle mask_z_min:=0.10 mask_z_max:=1.20
    # ★★ 2026-11-09：**3D 体素 + 逐柱语义投影**（对标 BIT 的 ROGMap + ProjectionLayer）。
    #   mask_builder：z 带一刀切 ⇒ 坡被打成障碍、悬空下方表达不了；
    #   terrain_layer：3D 体素 hit/miss + 射线清空 + 衰减 + 逐柱分类
    #     ⇒ 坡=PASSABLE、横杆下=PASS_UNDER、墙=OCCUPIED。
    #   切换：mask_impl:=terrain（默认仍是 mask，便于 A/B）
    # ★★★ 2026-11-12：**STVL → /plan_mask 的桥**（mask_impl:=costmap，默认档）。
    #   背景：T-DT 规划器/控制器只吃 /map + /plan_mask（planner.cpp:122-126、
    #   controller.cpp:81-88），**不读 costmap 代价**；而 STVL 是 costmap 插件，
    #   它的成果只写进 Costmap2D ⇒ 不桥接的话 STVL 对 T-DT 完全不生效。
    #   关键实现点（离线测试已验证，见 tools/scripts/nav/test_plan_mask_offline.py）：
    #     只把 **253..254**（内切/致命）记为障碍；1..252 的膨胀软带与 255/未知一律丢弃
    #     —— 否则 T-DT 的 dilate_cells 会二次膨胀，窄道被挤没。
    #   几何必须与 /map 完全一致（560x313 @ -19.90,-8.89 @ 0.05），否则 T-DT 直接丢弃。
    tdt_plan_mask_from_costmap_node = Node(
        package='rm_tdt_planner',
        executable='plan_mask_from_costmap.py',
        name='plan_mask_from_costmap',
        output='screen',
        parameters=[{'use_sim_time': use_sim_time,
                     'input_topic': '/global_costmap/costmap',
                     'output_topic': '/plan_mask',
                     'map_topic': '/map',
                     'lethal_threshold': 253,
                     'obstacle_value': 100}],
        condition=IfCondition(PythonExpression([
            "'", LaunchConfiguration('planner'), "' == 'tdt' and '",
            LaunchConfiguration('mask_impl'), "' == 'costmap'"])),
    )

      # ★★★ 2026-11-13：**mask_impl:=terrain 档已弃用**（用户要求）。
      #   原因：terrain_layer（3D 体素 + 坡/可钻语义）从未实测通过，维护成本高；
      #   障碍层统一走 costmap（STVL→costmap→plan_mask 桥）或 mask（z 带一刀切）。
      #   代码保留在 `src/nav/rm_tdt_planner/src/terrain_layer.cpp` 备查，仍可单独 ros2 run 起。

    tdt_mask_builder_node = Node(
        package='rm_tdt_planner',
        executable='mask_builder',
        name='plan_mask_builder',
        output='screen',
        parameters=[{'map_yaml': nav2_map_dir, 'use_sim_time': use_sim_time,
                     'input_topic': LaunchConfiguration('mask_input_topic'),
                     'z_min': LaunchConfiguration('mask_z_min'),
                     'z_max': LaunchConfiguration('mask_z_max')}],
        condition=IfCondition(PythonExpression([
            "'", LaunchConfiguration('planner'), "' == 'tdt' and '",
            LaunchConfiguration('mask_impl'), "' == 'mask'"])),
    )

    bringup_patchwork_ground_segmentation_node = Node(
        package='patchwork_ground_segmentation',
        executable='patchwork_ground_segmentation_node',
        name='ground_segmentation',      # 与 linefit 节点同名（两者互斥 ⇒ 不会重名冲突）
        output='screen',
        parameters=[
            # ★ 2026-10-30：按 robot 槽位选 patchwork 参数文件（linefit 同款 _RobotSlotFile）——
            #   默认模型 sensor_height 0.226，起伏底盘 0.188（base_link 离地 0.098 + 雷达 0.09）。
            _RobotSlotFile(
                'patchwork_ground_segmentation',
                ('config', 'ground_segmentation_sim.yaml'),
                error_hint='该文件属于 patchwork 地面分割槽位：'
                           '`colcon build --symlink-install --packages-select '
                           'patchwork_ground_segmentation` 后重试；'
                           '或去掉 ground:=patchwork 回到 linefit',
                slot_map={'chassis': ('config', 'ground_segmentation_sim_chassis.yaml')}),
            *traversability_params_list,
            self_mask_params,
            near_ground_params,
            {'use_sim_time': use_sim_time}],
        condition=LaunchConfigurationEquals('ground', 'patchwork'),
    )

    # ★ 2026-10-07 Phase 3：p2l **不需要**槽位专用参数了（默认那份一个字节都没改）。
    #   为什么曾经想改：p2l 的 min_height/max_height 是在**点云自带帧**里量的高度带，
    #   而雷达斜 30° ⇒ 那条带子在重力系里是斜的（1 m 处约 ±0.5 m 偏差、随方位变号）。
    #   最终修法不在 p2l：Phase 3 把**点云本身**做成重力对齐的（livox_frame 的 rpy=0、
    #   倾角搬到 <sensor><pose>，见 sentry_robot_robot11_sim.xacro 与 docs/robot_models.md §11）
    #   ⇒ p2l 的高度带自动就是"离传感器的真高度"，且**保住了 target_frame="" 这个加固**
    #   （不做 TF、不建 MessageFilter —— 2026-09-23 刻意避开的那类故障面）。
    #   实测：robot:=robot11 的 /scan frame_id = livox_frame、10 Hz、有 >4 m 的波束。
    #   ★ 2026-10-09：`robot11_mount:=sensor` 这一档不成立（点云真的在斜的传感器系里）⇒
    #   只有这一档递进 `laserscan_params_sensor_frame.yaml`（**只含 `target_frame: base_link`**），
    #   让 `/scan` 回到"重力对齐的水平面里的一圈"、`min/max_heights` 恢复"离地高度"语义。
    #   代价与本仓 2026-09-23 的取舍（TF/MessageFilter 故障面）登记在 docs/tilted_lidar_fidelity.md §J。
    # ★ 2026-10-27（契约 §4.15）：`robot11_mount` 已删除 ⇒ **只保留一份** p2l 节点。删除前
    #   唯一合法值是 `sensor`，所以 `target_frame: base_link` 那份增量覆盖**一直是实际生效的**
    #   （`!= 'sensor'` 的门在参数删除前就恒假）⇒ 现在去掉门，起进程的节点集合与删除前
    #   逐字段相同（measurements §38 的 visited diff）。
    def _p2l_node(extra_params):
        return Node(
            package='pointcloud_to_laserscan', executable='pointcloud_to_laserscan_node',
            # 2026-10-30：p2l 吃 cloud_crop 的输出（车体已按几何盒子剔掉；其它 robot 是直通）
            remappings=[('cloud_in',  ['/segmentation/obstacle_cropped']),
                        ('scan',  ['/scan'])],
            # 参数已回归 pointcloud_to_laserscan 包 config/（R1）
            # ★ 2026-09-23 修复：同上，原来漏了 use_sim_time。p2l 内部用
            #   `tf2_ros::Buffer(this->get_clock())` 建 TF 缓存，节点时钟是墙钟时缓存窗口走的是墙钟，
            #   与消息里的仿真戳不在同一条时间轴上（本配置 target_frame==点云 frame，过滤器短路才没炸；
            #   一旦改 target_frame 就会立刻表现为"整条 Talker 被丢光"）。
            parameters=[os.path.join(get_package_share_directory('pointcloud_to_laserscan'),
                                     'config', 'laserscan_params.yaml'),
                        *extra_params,
                        {'use_sim_time': use_sim_time}],
            name='pointcloud_to_laserscan')

    # 「点云在斜系」的唯一安装约定：`target_frame: base_link`（只含这一个键的增量覆盖文件）。
    # ★ 2026-10-30：车体自身点的**几何裁剪**（cloud_crop，PCL CropBox 等价物）。
    #   为什么：chassis 的车体顶面离雷达 1.2 cm，p2l 的 min_height 高度带会误伤 0.2 m 矮墙；
    #   改成"点云层按 base_link 系的 AABB 剔车体" ⇒ p2l 的 min_height 可以放回"离地 2 cm"。
    #   其它 robot 的 boxes 为空 ⇒ 节点只做直通（数据不变）。
    # ★ 2026-10-30：车体盒的 z 下限从 -0.019 **扩到 -0.12**（base_link 系）——
    #   覆盖"车体底下的整块体积"（含地面在车身投影内的点、轮子、以及车底）。
    #   为什么：原来只剔 -0.019 以上，车身投影内的地面点（base 相对 ≈-0.098）留在
    #   obstacle 里 ⇒ 地图/扫描里"车底下有残影"。车底投影内本来就不该有可行驶目标。
    _crop_boxes = [-0.228, -0.223, -0.120, 0.228, 0.223, 0.078,
                   -0.220, -0.155, -0.120, 0.220, -0.125, 0.078,
                   -0.220, 0.125, -0.120, 0.220, 0.155, 0.078]

    def _launch_cloud_crop(context):
        robot = (LaunchConfiguration('robot').perform(context) or '').strip()
        boxes = _crop_boxes if robot == 'chassis' else []
        params = {
            'use_sim_time': use_sim_time,
            'input_topic': '/segmentation/obstacle',
            'output_topic': '/segmentation/obstacle_cropped',
            'target_frame': 'base_link',
            # chassis 才裁剪；非 chassis 直通（enabled=false + 不传 boxes，
            # 因为 launch_ros 不能传空 list 参数）
            'enabled': robot == 'chassis',
            # 近场圆柱：车体半对角 0.319 + 余量 ⇒ 0.36；覆盖"AABB 角落之外"的近场自击
            'min_radius': 0.36 if robot == 'chassis' else 0.0,
            'radius_z_min': -0.12,
            'radius_z_max': 0.25,
        }
        # ★ 2026-12-23（**实测缺陷**）：空 list 参数在 launch_ros 里会被 evaluate_parameter_dict
        #   变成 `()` 并在节点启动时报 TypeError ⇒ 非 chassis 槽位（默认 rigid / hzmirm /
        #   robot11）整条 launch 起不来。改成**只在 chassis 时传 boxes**，其它槽位不传、
        #   并传 enabled=false（cloud_crop_node 有该开关 ⇒ 原样转发，不裁剪）。
        if boxes:
            params['boxes'] = boxes
        return [Node(
            package='cloud_accumulator', executable='cloud_crop', name='cloud_crop',
            output='screen',
            parameters=[params])]

    bringup_cloud_crop_node = OpaqueFunction(function=_launch_cloud_crop)
    # ★ 2026-11-03：p2l 的 target_frame 跟着**派生帧**走（gravity:=tf ⇒ odom_level，与 YAML 相同；
    #   gravity:=lio|base|raw ⇒ odom）。不改的话 `gravity:=lio` 下 YAML 里的 odom_level 不存在
    #   ⇒ p2l 变换失败 ⇒ 没有 /scan ⇒ AMCL 没输入 ⇒ map→odom 永远不发。
    bringup_pointcloud_to_laserscan_node = _p2l_node(
        [_RobotSlotFile(
            'pointcloud_to_laserscan',
            ('config', 'laserscan_params_sensor_frame.yaml'),
            error_hint='pointcloud_to_laserscan 参数文件缺失：'
                       '`colcon build --symlink-install --packages-select '
                       'pointcloud_to_laserscan` 后重试',
            # 2026-10-30：chassis 用**专用 p2l 配置**：min_height = -0.068（= 世界高度 0.03 m）
            #   ⇒ 地面 3 cm 以上的点全保留、矮墙完整；地面噪声由 3 cm 下界 + patchwork 兜住，
            #   车体自击由 cloud_crop 的 AABB+圆柱剔。
            slot_map={'chassis': ('config', 'laserscan_params_chassis.yaml')}),
         # ★ 2026-11-03：**必须放在槽位文件之后** —— nav2/launch 的参数是"后者覆盖前者"，
         #   放前面会被 YAML 里的 `target_frame: odom_level` 盖掉（实测就是这么被盖的）。
         {'target_frame': _P2lFrame()}])

    bringup_LIO_group = GroupAction([
        GroupAction(
            condition = LaunchConfigurationEquals('lio', 'fastlio'),
            actions=[
            Node(
                package='fast_lio',
                executable='fastlio_mapping',
                parameters=[
                    fastlio_mid360_params,
                    # ★ 2026-09-24 修复：原来键名漏了引号（{use_sim_time: use_sim_time}）⇒ 这个参数
                    #   根本没传到节点（实测 /laser_mapping use_sim_time=False，而全栈其它节点都是 True）。
                    {'use_sim_time': use_sim_time},
                    {'runtime_pos_log_enable': False},
                    # ★ 2026-10-21（契约 §4.12）：**LIO 外参从 URDF 解析**（点云水平、IMU 斜装）
                    #   ⇒ robot11 的 extrinsic_R = Rx(+30°)、extrinsic_T = [0,0,0.05]（不变）；
                    #   非斜装槽位解析出来就是单位阵/同一平移 ⇒ 与配置里的默认值逐位相同。
                    # ★ 2026-10-27（契约 §4.12.5）：键名**由 `_LIO_EXTRINSIC_KEYS` 决定**。
                    #   FAST_LIO 只读 `mapping.extrinsic_T/R`（laserMapping.cpp:834–835/870–871）；
                    #   原来这里传的是顶层 `extrinsic_T/R` = **死键**（节点一个都没读到）。
                    _lio_extrinsic_params('fastlio'),
                    # 装配级：pcd 落盘路径按 world 自动指向 PCD/<world>.pcd
                    # （= icp_registration 的底图路径，建图产物直接可被重定位复用）。
                    # FAST-LIO 只在 /map_save 服务被调用时写这个文件，启动不加载它，所以不会"接着旧图建"。
                    {'map_file_path': fastlio_pcd_out}
                ],
                output='screen',
                # T2：统一里程计话题为 /odom（源话题 /Odometry）
                remappings=[('/Odometry', '/odom')],
                # 添加额外的参数以避免崩溃
                arguments=['--ros-args', '--log-level', 'info']
            ),
            # ★ 2026-10-27（契约 §4.12.5）：**运行期断言** —— 读回这个节点**生效的**
            #   `mapping.extrinsic_T/R`，与上面同一份 URDF 解析值比较；不一致/死键 ⇒
            #   ERROR + exit 1（以后键名再写错，不会再"照跑但 R=I"）。
            Node(
                package='rm_utils',
                executable='lio_extrinsic_receipt.py',
                name='lio_extrinsic_receipt',
                output='screen',
                parameters=[_lio_extrinsic_check_params('fastlio')],
            ),
            Node(
                package='rviz2',
                executable='rviz2',
                # ★ 2026-10-21（§4.11）：固定帧跟 level_frame（默认 odom_level=重力对齐的 LIO 世界）。
                #   两档的 .rviz 文件**不改**（`-f` 覆盖它；回滚档给的就是文件里原本的 odom）。
                arguments=['-d', fastlio_rviz_cfg_dir, '-f', _LocalFrame()],
                condition = IfCondition(use_lio_rviz),
            ),
        ]),

        GroupAction(
            condition = LaunchConfigurationEquals('lio', 'pointlio'),
            actions=[
            Node(
                package='point_lio',
                executable='pointlio_mapping',
                name='laserMapping',
                output='screen',
                parameters=[
                    pointlio_mid360_params,
                    # 算法调参键已并入 pointlio_mid360_sim.yaml（R1），此处仅留装配级 use_sim_time
                    # ★ 2026-10-21（契约 §4.12）：LIO 外参从 URDF 解析（同 fastlio 那条注释）
                    # ★ 2026-10-27（契约 §4.12.5）：point_lio 也只读 `mapping.extrinsic_T/R`
                    #   （parameters.cpp:179–183）；原来传的顶层键是**死键** ⇒ 运行期
                    #   `mapping.extrinsic_R = I`（measurements §34.3#4），robot11 的 +30° 丢失。
                    {'use_sim_time': use_sim_time, **_lio_extrinsic_params('pointlio')}
                ],
                # T2：统一里程计话题为 /odom（源话题 aft_mapped_to_init）
                remappings=[('/aft_mapped_to_init', '/odom'), ('aft_mapped_to_init', '/odom')],
            ),
            # ★ 2026-10-27（契约 §4.12.5）：运行期断言（读回 `/laserMapping` 生效的
            #   `mapping.extrinsic_T/R`，与 URDF 解析值比对；不一致/死键 ⇒ ERROR + exit 1）。
            Node(
                package='rm_utils',
                executable='lio_extrinsic_receipt.py',
                name='lio_extrinsic_receipt',
                output='screen',
                parameters=[_lio_extrinsic_check_params('pointlio')],
            ),
            Node(
                package='rviz2',
                executable='rviz2',
                # ★ 2026-10-21（§4.11）：固定帧跟 level_frame（默认 odom_level=重力对齐的 LIO 世界）。
                #   两档的 .rviz 文件**不改**（`-f` 覆盖它；回滚档给的就是文件里原本的 odom）。
                arguments=['-d', pointlio_rviz_cfg_dir, '-f', _LevelFrame()],
                condition = IfCondition(use_lio_rviz),
            )
        ]),

        # ===== lio:=small_point_lio（vendored Yancey2023/small_point_lio，MIT，pin 688d75c）=====
        # 与上面两个槽位的**本质区别**：它自己就发 `odom→base_link`（源码硬编码），所以**默认档**
        # （有效值 off —— 含默认 `auto` + 默认 `lio:=fastlio`；见契约 §4.10）下：
        #   ① /Odometry → /odom 仍要 remap（统一话题口径）；
        #   ② **绝不能**再起 lio_tf_adapter（否则 odom→base_link 两个发布者 → 双父边/抖动）；
        #   ③ 它不认 camera_init/body ⇒ T1 回退静态桥也要排除它（见下面 icp_frame_bridge_condition）。
        # 它**需要** base_link→livox_frame 这条静态 TF（源码 lookupTransform(lidar_frame,"base_link")，
        # 失败就丢帧、连 /Odometry 都不发）—— 仿真里由 robot_state_publisher 从 URDF 提供
        # （实测 /tf_static 里有 base_link→livox_frame (0.12,0,0.175)，见 docs/lio_slots.md §2）。
        #
        # ★★ 2026-10-20（契约 v3 §13 / 选项 U）：**有效值 != off 时换成下面第二个 Node** ——
        #   同一个可执行文件/节点名，只是参数不同，两个 definition 互斥（照抄本文件
        #   linefit / p2l 在 robot11_mount:=sensor 上的"两份互斥 Node"写法）：
        #     publish_tf:=false      ⇒ 它不再发 odom→base_link（那是 adapter 的活，契约 I2）
        #     odom_convention:=sensor ⇒ /Odometry 发**原始状态 T_ol**（不再是合成 T_ob）
        #     gravity_align_mode / gravity_align_rpy ⇒ E1 初始化对齐（rpy 由 URDF 自动算）
        #   ⇒ 配合下面新加的 `lio_tf_adapter_spl_node`，`odom→base_link` 全栈**恰好一个**发布者。
        #   ⚠️ 为什么不做成"一个 Node + 条件参数字典"：launch 的 parameters 是静态结构，
        #   给默认路径的节点参数表里多一个键都会让"默认路径逐字节不变"不再可证
        #   （见 tools/scripts/gzsim/launch_increment_diff.py 的 --strip-conditions 口径）。
        #
        # ★★ 2026-10-21（契约 §4.14）：**两份互斥的 Node**（同一个可执行文件/节点名）：
        #   ① **E1 关档**（gravity:=tf|base|raw）= 统一输出契约**减去 E1 参数**：
        #      publish_tf:=false + odom_convention:=sensor ⇒ `odom→base_link` 归 adapter
        #      （父帧 = odom_level（tf）/ odom（base|raw）），本节点一个 gravity_align_* 键都不多；
        #   ② **E1 档**（gravity:=lio）= ① + E1/E1b 参数（publish_tf/sensor 同左）。
        #   ⇒ "E1 在 tf/base/raw 上不存在"是**可证**的：①的参数表里根本没有那 3 个键。
        #   ★ 旧的三份（rollback=off+odom、默认=off+odom_level、E1 臂）已收口：raw/base 不再让
        #     LIO 自己发 `body` 档 TF（那会乘掉 §4.12 的 extrinsic_R，把 30° 倾角吞掉）。
        GroupAction(
            condition = LaunchConfigurationEquals('lio', 'small_point_lio'),
            actions=[
            # 把**实际加载的参数文件**打进日志（惰性解析 ⇒ 正好在这里才求值）：
            # 用户不必去猜"launch 到底给我读了 mid360_sim.yaml 还是 tuned 版"，日志里直接有。
            LogInfo(msg=['lio:=small_point_lio 使用的参数文件 = ', small_point_lio_params]),
            Node(
                # ② **E1 关档**（gravity:=tf|base|raw）：off + 任意 level_frame。E1 不参与，只改**输出**：
                #   publish_tf:=false      ⇒ 本节点不发 odom→base_link（唯一发布者 = adapter）
                #   odom_convention:=sensor⇒ /Odometry = LIO 原始状态 T_ol（表达在 `odom` = 原始世界）
                #   gravity_align_h        ⇒ **只作诊断**（初始化地面 vs URDF h ⇒ 响亮 WARN）
                #   init_settle_hold / init_map_extrinsic ⇒ 硬编码（不等落定 + 初始化地图含 t_IL）
                # ⇒ 配合 `lio_tf_adapter_spl_node`（父帧 = _LevelFrame()：tf ⇒ odom_level，
                #   base|raw ⇒ odom）+（tf 时）`odom_level_tf` 静态边。
                #   ★ 为什么 base/raw 也必须走 adapter：§4.12 之后点云在水平的 livox_frame、
                #   倾角在 extrinsic_R；LIO 自己的 `body` 档 TF 不乘 extrinsic_R ⇒ 它会发布
                #   一个**水平**的 base_link（= 把 30° 倾角吞掉，raw 就不"raw"了，§25 的
                #   43.7% 半盲也复现不出来）。adapter 用同一份 URDF 外参合成 ⇒ base_link
                #   在 odom 里真的斜 30°（raw）或由 odom_level 摆正（tf）。
                #   **没有任何 gravity_align_* 键**（E1 关）。
                condition = IfCondition(PythonExpression([
                    "'", _GravityAlignEffectiveMode(), "' == 'off'"])),
                package='small_point_lio',
                executable='small_point_lio_node',
                name='small_point_lio',
                output='screen',
                parameters=[
                    small_point_lio_params,
                    {'use_sim_time': use_sim_time,
                     'publish_tf': False,
                     'odom_convention': 'sensor',
                     # ★ 2026-10-21（契约 §4.12）：外参从 URDF 解析（点云水平、IMU 斜装）
                     # ★ 2026-10-27（§4.12.5）：SPL 读的是**顶层** `extrinsic_T/R`
                     #   （small_point_lio/parameters.cpp:110–116）⇒ 键名仍走同一张表。
                     **_lio_extrinsic_params('small_point_lio'),
                     # ★★ 2026-10-21（契约 §4.14）：初始化行为**硬编码**（删除了两个 launch 参数）：
                     #   · 不等落定（出生即落定；§32.8 证明门本来就不推迟任何一帧）；
                     #   · 初始化地图一律 `R_IL·p + t_IL`（§30 的根因之一；R_IL=I 时等价于 p+t_IL）；
                     #   · gravity_align_h 只作诊断（第一帧地面 vs URDF h >3 cm ⇒ 响亮 WARN）。
                     'init_settle_hold': 0.0,
                     'init_map_extrinsic': True,
                     'gravity_align_h': [_GravityAlignH()]},
                ],
                remappings=[('/Odometry', '/odom')],
            ),
            Node(
                # 统一输出契约档（**有效值** ∈ urdf|imu|hybrid；默认 auto + small_point_lio
                # ⇒ hybrid，也走这一份）。
                # 参数含义见 src/localization/rm_localization/small_point_lio/src/small_point_lio_node.cpp 的
                # "统一输出契约"注释块；两个发布参数默认值 = 现状，所以只有这一档显式传。
                condition = IfCondition(PythonExpression([
                    "'", _GravityAlignEffectiveMode(), "' != 'off'"])),
                package='small_point_lio',
                executable='small_point_lio_node',
                name='small_point_lio',
                output='screen',
                parameters=[
                    small_point_lio_params,
                    {'use_sim_time': use_sim_time,
                     # ★ 2026-10-21（契约 §4.12）：外参从 URDF 解析（点云水平、IMU 斜装）
                     # ★ 2026-10-27（§4.12.5）：顶层键（与上面那份同一张表）。
                     **_lio_extrinsic_params('small_point_lio'),
                     # ① 本节点不再发 odom→base_link（唯一发布者 = lio_tf_adapter，契约 I2）
                     'publish_tf': False,
                     # ② /Odometry 改发 LIO 原始状态 T_ol（frame_id=odom、child_frame_id=livox_frame）
                     'odom_convention': 'sensor',
                     # ③ E1：初始化时把 URDF 的安装倾角吸收进 odom
                     # ★ 2026-10-20：传**有效档**（auto 已解析；节点永远看不到 auto）
                     'gravity_align_mode': _GravityAlignEffectiveMode(),
                     'gravity_align_rpy': [_GravityAlignRpy()],
                     # ④ E1b：z 原点（契约 v3 §4.3）。`ground` ⇒ odom 的 z=0 = 初始化时刻的地面，
                     #   h 由 _gravity_align_h() 从 URDF 算（不手填）；`sensor` = 旧行为（回退用）。
                     #   ★ 2026-10-21（§4.14）：z 原点固定 `ground`（旧参数已删除）。
                     'gravity_align_z_origin': 'ground',
                     'gravity_align_h': [_GravityAlignH()],
                     # 初始化行为同样硬编码（不等落定 + 初始化地图含 t_IL）
                     'init_settle_hold': 0.0,
                     'init_map_extrinsic': True},
                ],
                remappings=[('/Odometry', '/odom')],
            ),
            # ★ 2026-10-27（契约 §4.12.5）：运行期断言（读回 `/small_point_lio` 生效的
            #   **顶层** `extrinsic_T/R`；两份互斥 Node 同名 ⇒ 这里只会看到一个）。
            Node(
                package='rm_utils',
                executable='lio_extrinsic_receipt.py',
                name='lio_extrinsic_receipt',
                output='screen',
                parameters=[_lio_extrinsic_check_params('small_point_lio')],
            ),
            Node(
                package='rviz2',
                executable='rviz2',
                # ★ 2026-10-21（§4.11）：固定帧跟 level_frame（默认 odom_level=重力对齐的 LIO 世界）。
                #   两档的 .rviz 文件**不改**（`-f` 覆盖它；回滚档给的就是文件里原本的 odom）。
                arguments=['-d', small_point_lio_rviz_cfg_dir, '-f', _LevelFrame()],
                condition = IfCondition(use_lio_rviz),
            ),
        ])
    ])

    # ===== lio:=cartographer（全包形态）=====
    # cartographer 同时发 odom→base_link 与 map→odom（见 configuration_files/cartographer_lio*.lua），
    # 因此：① mapper 槽、localization 槽都要跳过（否则地图/TF 出现第二个发布者）；
    #       ② lio_tf_adapter 与 T1 回退静态桥（body→odom）也必须关，否则 odom 多父边。
    carto_as_lio = ["'", LaunchConfiguration('lio'), "' == 'cartographer'"]
    carto_as_lio_mapping_condition = IfCondition(PythonExpression(
        carto_as_lio + [" and '", LaunchConfiguration('mode'), "' != 'nav'"]))
    carto_as_lio_nav_condition = IfCondition(PythonExpression(
        carto_as_lio + [" and '", LaunchConfiguration('mode'), "' == 'nav'"]))

    start_localization_group = GroupAction(
        condition = LaunchConfigurationEquals('mode', 'nav'),
        actions=[
            Node(
                condition = IfCondition(PythonExpression([
                    "'", LaunchConfiguration('localization'), "' == 'slam_toolbox' and '",
                    LaunchConfiguration('lio'), "' != 'cartographer'"])),
                package='slam_toolbox',
                executable='localization_slam_toolbox_node',
                name='slam_toolbox',
                parameters=[
                    slam_toolbox_localization_file_dir,
                    {'use_sim_time': use_sim_time,
                    'map_file_name': slam_toolbox_map_dir,
                    'map_start_pose': [0.0, 0.0, 0.0]}
                ],
            ),

            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(os.path.join(navigation2_launch_dir,'localization_amcl_launch.py')),
                condition = IfCondition(PythonExpression([
                    "'", LaunchConfiguration('localization'), "' == 'amcl' and '",
                    LaunchConfiguration('lio'), "' != 'cartographer'"])),
                # amcl_launch 现在同时启动 map_server + amcl（同一个 lifecycle_manager），故需传入地图
                launch_arguments = {
                    'use_sim_time': use_sim_time,
                    'map': nav2_map_dir,
                    **nav2_params_launch_args,
                    'initial_pose_x': amcl_init_x,
                    'initial_pose_y': amcl_init_y,
                    'initial_pose_z': '0.0',
                    'initial_pose_yaw': '0.0'}.items()
            ),

            # ★ 2026-10-05：localization:=beluga —— beluga_amcl（Ekumen-OS/beluga，Apache-2.0）。
            #   与 amcl 槽**同形态**：本 include 自己起 map_server + 定位节点 + lifecycle_manager
            #   （node_names = ['map_server','amcl']）⇒ 「map_server 照常在跑」这条契约与 amcl 一致，
            #   因此下面那条独立 map_server include 必须把 beluga 也排除掉（否则 /map 两个发布者）。
            #   只发 map→odom；/scan 是 BEST_EFFORT（beluga 内部用 SensorDataQoS 订阅）。
            #   参数文件 = 兄弟文件 nav2_params_sim_beluga.yaml（映射表见 docs/localization_slots.md §1.2）。
            #   ⚠️ 不给 initial_pose_z：beluga 的 2D 节点没有这个键（nav2_amcl 才有）。
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(os.path.join(navigation2_launch_dir, 'localization_beluga_launch.py')),
                condition = IfCondition(PythonExpression([
                    "'", LaunchConfiguration('localization'), "' == 'beluga' and '",
                    LaunchConfiguration('lio'), "' != 'cartographer'"])),
                launch_arguments = {
                    'use_sim_time': use_sim_time,
                    'map': nav2_map_dir,
                    **nav2_params_launch_args,
                    'beluga_params_file': beluga_params_file_dir,
                    'initial_pose_x': amcl_init_x,
                    'initial_pose_y': amcl_init_y,
                    'initial_pose_yaw': '0.0'}.items()
            ),

            # localization:=cartographer —— 纯定位（加载 .pbstream，frozen state）
            # 与本工程契约一致：只发 map→odom（lua 里 published_frame="odom" + provide_odom_frame=false），
            # odom→base_link 仍由 LIO 提供。栅格发到 /cartographer_map，把 /map 让给 map_server 的先验图，
            # 避免 /map 双发布者（map_server 的启动条件见下面那段 Include）。
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(os.path.join(rm_nav_bringup_dir, 'launch', 'cartographer_sim.launch.py')),
                condition = IfCondition(PythonExpression([
                    "'", LaunchConfiguration('localization'), "' == 'cartographer' and '",
                    LaunchConfiguration('lio'), "' != 'cartographer'"])),
                launch_arguments = {
                    'configuration_basename': 'cartographer_localization.lua',
                    'load_state_filename': carto_pbstream_dir,
                    'load_frozen_state': 'true',
                    'occupancy_grid_topic': '/cartographer_map'}.items()
            ),

            # lio:=cartographer（全包形态）+ mode:=nav —— cartographer 自己做纯定位**并且**兼任里程计源。
            # 与上面那条的区别只有两点：lua 用 cartographer_lio_localization.lua（provide_odom_frame=true），
            # 且由它自己发 odom→base_link（所以 lio 不能再是 fastlio/pointlio）。
            # /map 仍由 map_server 发先验图（map_server 的条件只看 localization != amcl/slam_toolbox，
            # 而本形态要求 localization 留空 → 条件成立，符合预期）。
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(os.path.join(rm_nav_bringup_dir, 'launch', 'cartographer_sim.launch.py')),
                condition = carto_as_lio_nav_condition,
                launch_arguments = {
                    'configuration_basename': 'cartographer_lio_localization.lua',
                    'load_state_filename': carto_pbstream_dir,
                    'load_frozen_state': 'true',
                    'occupancy_grid_topic': '/cartographer_map',
                    # 全包形态没有 LIO 的 /odom → 用仿真底盘里程计喂 use_odometry（实车换成下位机轮速）
                    'odom_topic': '/odom_ground_truth'}.items()
            ),

            TimerAction(
                period=7.0,
                actions=[
                    Node(
                        condition=IfCondition(PythonExpression([
                            "'", LaunchConfiguration('localization'), "' == 'icp' and '",
                            LaunchConfiguration('lio'), "' != 'cartographer'"])),
                        package='icp_registration',
                        executable='icp_registration_node',
                        output='screen',
                        parameters=[
                            icp_registration_params_dir,
                            {'use_sim_time': use_sim_time,
                                'pcd_path': icp_pcd_dir,
                                # ★ 2026-11-03：与 SC 同一真源（yaml 里的 odom_level 不再生效）
                                'ground_filter_frame': _LevelFrame()}
                        ],
                        # arguments=['--ros-args', '--log-level', ['icp_registration:=', 'DEBUG']]
                    ),

                    # localization:=gicp —— GICP 精配准（与 icp 槽同资产、同初值契约、同 IfCondition 形态）。
                    # 契约：只发 map→odom；**必须有初值**（/initialpose 或 config 里的 initial_pose），
                    # 否则节点不发 TF 并在日志里每 2 s 说明一次（不会静默发垃圾 TF）。
                    # 健康信号：/gicp_registration/{fitness_score,converged,pose}（见 docs/localization_slots.md §1）。
                    Node(
                        condition=IfCondition(PythonExpression([
                            "'", LaunchConfiguration('localization'), "' == 'gicp' and '",
                            LaunchConfiguration('lio'), "' != 'cartographer'"])),
                        package='gicp_registration',
                        executable='gicp_registration_node',
                        output='screen',
                        parameters=[
                            gicp_registration_params_dir,
                            {'use_sim_time': use_sim_time,
                                'pcd_path': icp_pcd_dir,
                                # ★ 2026-11-03：与 SC 同一真源（yaml 里的 odom_level 不再生效）
                                'ground_filter_frame': _LevelFrame()}
                        ],
                        # arguments=['--ros-args', '--log-level', ['gicp_registration:=', 'DEBUG']]
                    ),

                    # localization:=small_gicp —— **与 gicp 槽并列的第三个 ICP 族槽位**：
                    # 同一个包、同一个节点、同一套 GICP 数学、同一份资产与初值契约，
                    # 唯一区别是配准后端换成 vendored koide3/small_gicp（MIT，OpenMP 多线程）。
                    # ★ 槽位用户**不需要**知道这一点：backend 由本分支注入（就在下面那个 dict 里），
                    #   既不用改 config/gicp_registration_sim.yaml（那里的默认仍是 "pcl"），
                    #   也不用 -p backend:=small_gicp。选 localization:=small_gicp 就够了。
                    # ★ 故意不做成"一个槽 + 一个 backend 参数"：体验者要的是"选一个重定位器"，
                    #   两个实现必须在槽位层面分得清清楚楚（A/B 也各自可复现）。
                    # 契约与 gicp 槽逐条相同：只发 map→odom；必须有初值（/initialpose 或
                    #   initial_pose 参数），否则不发 TF 并每 2 s 说明一次。
                    # 健康信号：/gicp_registration/{fitness_score,converged,pose}
                    #   （backend=small_gicp 时另加 ~/small_gicp_error，非 m²，别混用）。
                    Node(
                        condition=IfCondition(PythonExpression([
                            "'", LaunchConfiguration('localization'), "' == 'small_gicp' and '",
                            LaunchConfiguration('lio'), "' != 'cartographer'"])),
                        package='gicp_registration',
                        executable='gicp_registration_node',
                        output='screen',
                        parameters=[
                            gicp_registration_params_dir,
                            {'use_sim_time': use_sim_time,
                                'pcd_path': icp_pcd_dir,
                                # ★ 2026-11-03：与 SC 同一真源（yaml 里的 odom_level 不再生效）
                                'ground_filter_frame': _LevelFrame(),
                                # ★ 本槽位的全部"实现细节"就在这一行：由 launch 注入，无需人工配置
                                'backend': 'small_gicp'}
                        ],
                    ),
                ]
            ),

            # ★ 2026-11-03：水平帧回读断言（ICP 族三个槽位：icp / gicp / small_gicp）。
            #   读回 `ground_filter_frame` 的**生效值**，与 `_LevelFrame()` 比对。
            Node(
                condition=IfCondition(PythonExpression([
                    "('",
                    LaunchConfiguration('localization'),
                    "' == 'icp' or '",
                    LaunchConfiguration('localization'),
                    "' == 'gicp' or '",
                    LaunchConfiguration('localization'),
                    "' == 'small_gicp') and '",
                    LaunchConfiguration('lio'), "' != 'cartographer'"])),
                package='rm_utils',
                executable='level_frame_receipt.py',
                name='level_frame_receipt_icp',
                output='screen',
                parameters=[{'target_node': '/gicp_registration',
                             'param': 'ground_filter_frame',
                             'expected': _LevelFrame(),
                             'timeout_s': 90.0,
                             'strict': True}],
            ),

            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(os.path.join(navigation2_launch_dir, 'map_server_launch.py')),
                # 仅 nav 模式 + icp/gicp/small_gicp（或未选重定位）时才单独起 map_server。
                # amcl / beluga 槽**自带** map_server（与定位节点同一个 lifecycle_manager），
                # slam_toolbox 自己发 /map ⇒ 这三种都不能再起第二个 map_server（/map 双发布者 +
                # 同名 lifecycle_manager_localization 冲突 ⇒ map_server 无法激活）。
                # ⚠️ 三个 ICP 族槽位（icp / gicp / small_gicp）**都**需要这个独立 map_server
                #   （它们只发 map→odom、不发 /map），因此下面这条排除条件**只排除 amcl/beluga/slam_toolbox**。
                # ⚠️ 必须带 mode=='nav'：建图模式下 localization 为空，若不判断 mode，
                # map_server 会把【磁盘上的旧 pgm】发到 /map，与 slam_toolbox/cartographer
                # 抢同一个话题，导致 map_saver_cli 可能存下旧图（幽灵墙就是这么留下的）。
                condition = IfCondition(PythonExpression([
                    "'", LaunchConfiguration('mode'), "' == 'nav' and '",
                    LaunchConfiguration('localization'), "' != 'slam_toolbox' and '",
                    LaunchConfiguration('localization'), "' != 'amcl' and '",
                    LaunchConfiguration('localization'), "' != 'beluga'"])),
                launch_arguments={
                    'use_sim_time': use_sim_time,
                    'map': nav2_map_dir,
                    **nav2_params_launch_args,
                    'container_name': 'nav2_container'}.items())
        ]
    )

    bringup_fake_vel_transform_node = Node(
        package='fake_vel_transform',
        executable='fake_vel_transform_node',
        output='screen',
        # ★★★ 2026-11-11：MINCO 档下**仍然保留**本节点，但把它的**输入**改掉。
        #   为什么不能直接关：它还负责发布 `base_link → base_link_fake` 那条 TF，
        #   而 goal checker（robot_frame=base_link_fake）和代价图都依赖它；
        #   关掉节点 ⇒ 该 TF 消失 ⇒ 目标检查/代价图全部失效。
        #   为什么必须改输入：它订阅 /cmd_vel 并**原样转发到 /cmd_vel_chassis**，
        #   而 MINCO 控制器的 /cmd_vel 是**世界系**速度 ⇒ 会和 world_vel_to_body
        #   抢同一个底盘话题，且发的是错的速度。
        #   ★★★ 2026-11-12（**实测修正**）：上面那条改道**必须撤掉**。
        #   T-DT 控制器输出的是**机体系**速度，走的正是 nav2 标准链
        #     controller_server → cmd_vel_nav → velocity_smoother → /cmd_vel
        #   而 `/cmd_vel` → `/cmd_vel_chassis` 的唯一桥梁就是本节点。
        #   改道后实测：
        #     `[L3控制] FAILED: 无 /cmd_vel_chassis`、`底盘实测 0.00 m/s`
        #     而控制器其实在正常出速（`cmd: vx=-1.66 vy=-2.50`）
        #   ⇒ 车不动就是这个原因。MINCO 档靠 `world_vel_to_body` 自己发底盘话题
        #   （它已被 use_world_vel_to_body 默认关闭），不需要本节点改道。
        # spin_speed 已回归 fake_vel_transform 包 config/（R1），此处仅留装配级 use_sim_time。
        # spin_speed 是「小陀螺」语义：nav2 只要发了非零角速度，底盘就按该固定角速度旋转
        # （真实机器人上电控本来就在自转，此值用于增减；仿真里没有云台补偿，雷达会跟着底盘一起转）。
        # 仿真调参建议：先用 spin_speed:=0.0（角速度直通，等价普通 nav2）把导航链路跑通，
        # 再打开 5.0 复现小陀螺行为做对比实验。
        parameters=[os.path.join(get_package_share_directory('fake_vel_transform'), 'config', 'fake_vel_params.yaml'),
                    {'use_sim_time': use_sim_time,
                     'spin_speed': spin_speed,
                       'stamp_ahead': LaunchConfiguration('tf_stamp_ahead')}]
    )

    # ★★★ 2026-11-11：BIT/MINCO 档的速度桥
    #   minco_controller 输出**世界系**速度（源码注释："输出 global_frame_ 系速度"），
    #   它同时把该速度返回给 nav2 ⇒ nav2 的 /cmd_vel 也是世界系的，**底盘不能直接用**。
    #   本节点：/cmd_vel_mpc（世界系）→ 机体系 → /cmd_vel_chassis，并把
    #   /localization/odometry 转发成 /aft_mapped_to_init（BIT 控制器硬编码订阅后者）。
    world_vel_to_body_node = Node(
        package='rm_zlio_bridge',
        executable='world_vel_to_body',
        name='world_vel_to_body',
        output='screen',
        # ★ 2026-11-12：**两个条件必须同时成立**才启动：
        #   ① use_minco_controller（世界系 MPC 控制器在用）
        #   ② use_world_vel_to_body（显式允许）
        #   T-DT 控制器自己发机体系速度 ⇒ 本节点必须关，否则它持续发零速
        #   抢 `/cmd_vel_chassis`（实测：车不动、底盘实测 0.01 m/s）。
        condition=IfCondition(PythonExpression([
            "'", LaunchConfiguration('use_minco_controller'), "' == 'True' and '",
            LaunchConfiguration('use_world_vel_to_body'), "' == 'True'"])),
        parameters=[{
            'use_sim_time': use_sim_time,
            'input_topic': '/cmd_vel_mpc',
            'output_topic': '/cmd_vel_chassis',
            'world_frame': 'map',
            'base_frame': 'base_link',
            'odom_topic': '/localization/odometry',
            'relay_odom_from': '/localization/odometry',
            'relay_odom_to': '/aft_mapped_to_init',
            'max_age': 0.5,
            'publish_rate': 50.0,
        }]
    )

    # ★★★ 2026-11-11：**补上 map → odom 静态边**。
    #   背景：zlio 前端 world_frame 默认是 `odom`（node.cpp:82），后端另发 `map → body`；
    #   而 nav2 的局部代价图用 `odom`（nav2_params_sim_base.yaml:132/547），
    #   全局代价图与 RViz 用 `map`。缺这条边 ⇒ RViz 报 "Frame [map] does not exist"，
    #   全局代价图也拿不到位姿。identity 即可：zlio 的 world_cloud 已经在 map 系。
    map_to_odom_tf = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='map_to_odom_static_tf',
        output='screen',
        # ★★★ 2026-12-23：**只在"没有人发 map→odom"的档位**才起这条静态 identity 桥。
        #   · 需要它的档：zlio 档（mode=nav、localization=''，本仓 bringup_zlio 走这条）、
        #     以及 LIO 当绝对定位的回退档（localization=''）；
        #   · **不需要/会重复**的档：amcl / beluga / slam_toolbox / icp / gicp / small_gicp /
        #     cartographer（各自发 map→odom）、mapping / slam_nav（在线 SLAM 自己发）。
        #     之前无条件发布 ⇒ 那些档位 /tf 与 /tf_static 里**同一条边两个发布者**
        #     （tf2 动态优先，通常无感；但 AMCL 没出 TF 时会被 identity 掩盖成"看起来正常"）。
        #   · small_point_lio + localization='' 已有专用 tf_bridge_spl_map_to_odom ⇒ 排除。
        condition=IfCondition(PythonExpression([
            "'", LaunchConfiguration('mode'), "' == 'nav' and '",
            LaunchConfiguration('localization'), "' == '' and '",
            LaunchConfiguration('lio'), "' != 'small_point_lio'"])),
        arguments=['--x', '0', '--y', '0', '--z', '0',
                   '--roll', '0', '--pitch', '0', '--yaw', '0',
                   '--frame-id', 'map', '--child-frame-id', 'odom'],
        parameters=[{'use_sim_time': use_sim_time}]
    )

    # ★★★ 2026-11-11：**启动兜底**（不是配置修正，只做事后补齐）。
    #   实测：启动瞬间 CPU 抢满时 lifecycle_manager 会超时，
    #   planner_server 没被 configure ⇒ L0/L1 全程无数据、点目标无反应。
    #   本节点等定位稳定后把漏掉的节点补成 active，随后自行退出。
    nav_lifecycle_guard_node = Node(
        package='rm_zlio_bridge',
        executable='nav_lifecycle_guard.py',
        name='nav_lifecycle_guard',
        output='screen',
        parameters=[{
            'use_sim_time': use_sim_time,
            'odom_topic': '/localization/odometry',
            'settle_s': 2.0,
            'first_delay_s': 8.0,
            'repair_interval_s': 3.0,
            'give_up_after_s': 90.0,
        }]
    )

    # ★★★ 2026-11-11：**zlio 位姿 → odom→base_link TF 适配器**。
    #   zlio 自己发的 `odom → imu` 是悬空边（URDF 里叫 imu_link），
    #   而改它的 body_frame 会让后端点云断流 ⇒ 由我们自己补这条边。
    zlio_tf_adapter_node = Node(
        package='rm_zlio_bridge',
        executable='zlio_tf_adapter',
        name='zlio_tf_adapter',
        output='screen',
        # ★ 2026-11-11：**默认不启动**。zlio 前端自己发 `odom → imu_link`（body_frame=imu_link），
        #   两个节点同时发同一条边会互相覆盖 ⇒ 只在 zlio 那边出问题时才打开本开关回退。
        condition=IfCondition(LaunchConfiguration('use_zlio_tf_adapter')),
        parameters=[{
            'use_sim_time': use_sim_time,
            'odom_topic': '/localization/odometry',
            'parent_frame': 'odom',
            'child_frame': 'base_link',
            'max_age': 0.5,
            'publish_rate': 50.0,
            'flatten_z': True,
            # ★ 2026-11-18：**TF 时间戳前瞻**（秒）。0 = 严格用 now()，与其它消息同一时间轴；
            #   0.04 = 历史补丁（nav2 costmap 激活时 `Requested time <now> but latest data at
            #   <now-Δ>` 的结构性差一拍）。想验证"时间戳是否干净"时用 `tf_stamp_ahead:=0.0` 跑一轮。
            'stamp_ahead': LaunchConfiguration('tf_stamp_ahead'),
        }]
    )

    # ★★★ 2026-11-11：速度链路诊断（只订阅、不发布）。每秒一行：
    #   全局期望(轨迹) | 局部期望(MPC) | MPC输出 | 车身命令 | 底盘实测
    vel_diag_node = Node(
        package='rm_zlio_bridge',
        executable='vel_diag',
        name='vel_diag',
        output='screen',
        condition=IfCondition(use_minco_controller),
        parameters=[{
            'use_sim_time': use_sim_time,
            # ★★★ 2026-11-12：T-DT 档的真实话题（旧的 /opt_path、/cmd_vel_mpc 是
            #   BIT/MINCO 专用，T-DT 不发 ⇒ 之前 L1/L2 每 2 s 刷假 FAILED）
            'plan_topic': '/plan',            # 全局轨迹（nav_msgs/Path，无速度字段）
            'ctrl_topic': '/cmd_vel',         # 控制器输出（smoother 之后）
            'chassis_topic': '/cmd_vel_chassis',
            'odom_topic': '/localization/odometry',
            # 下面两项仅 BIT 档有意义；保留以便切回时不用改
            'opt_path_topic': '/opt_path',
            'mpc_topic': '/cmd_vel_mpc',
            'period': 1.0,
        }]
    )

    # T3：LIO 位姿 → 标准帧树适配（odom→base_link），启用 LIO 时启动
    # （配合 T4 关闭 Gazebo 的 odom→base_link，使其成为唯一位姿来源；T2 已把里程计话题统一为 /odom）
    # ★ 2026-10-05：新增排除 'small_point_lio' —— 它**自己就发 odom→base_link**（源码硬编码），
    #   再叠加本适配器就是两个发布者（= 我们文档里反复强调的多父边）。
    #   它不需要适配器的另一个理由：适配器存在的意义是（a）把 LIO 的话题改名成 /odom、
    #   （b）补掉 body/imu_link 与 base_link 之间 0.125 m 杆臂；而 small_point_lio 是
    #   **先在节点内部用 TF 把雷达位姿换算到 base_link** 再发 TF 的（small_point_lio_node.cpp:63-76），
    #   杆臂由它自己处理（⚠️ 该换算的写法有瑕疵，见 docs/lio_slots.md §6 第 2 条）。
    lio_tf_adapter_node = Node(
        condition = IfCondition(PythonExpression([
            "'", LaunchConfiguration('lio'), "' != 'none' and '",
            LaunchConfiguration('lio'), "' != 'cartographer' and '",
            LaunchConfiguration('lio'), "' != 'small_point_lio' and '",
            LaunchConfiguration('robot'), "' != 'hzmirm' and '",
            LaunchConfiguration('robot'), "' != 'robot11'"])),
        package='lio_tf_adapter',
        executable='lio_tf_adapter_node',
        name='lio_tf_adapter',
        output='screen',
        parameters=[os.path.join(get_package_share_directory('lio_tf_adapter'), 'config', 'lio_tf_adapter.yaml'),
                    {'use_sim_time': use_sim_time,
                     # ★ 2026-10-21（§4.11）：父帧 = level_frame（默认 odom_level；回滚档 = odom，
                     #   值与该 YAML 的默认值相同 ⇒ 运行期参数 dump 逐字节不变）。
                     #   输入帧 = 契约的原始世界 `odom`（节点内置常量；父帧 == 输入帧时走直通分支、
                     #   连 tf2 监听都不建 ⇒ 回滚档 graph/数值不变）。
                     'odom_frame': _LevelFrame()}]
    )

    # ★ 2026-10-07：robot:=hzmirm 的 lio_tf_adapter —— **同一个包/可执行文件/节点名**，
    #   唯一区别是杆臂补偿量（与上面那条 condition 互斥 ⇒ 永远只有一个在跑、同一时刻只有一个
    #   odom→base_link 发布者；写法照抄本文件里 ground:=linefit / patchwork 的互斥两节点模式）。
    #   为什么必须换：适配器的 xyz = T_body←base_link = -(imu_link 在 base_link 系下的位置)。
    #     默认模型：imu_link = base_link+(0.12, 0, 0.125) ⇒ [-0.12, 0, -0.125]
    #     hzmirm  ：imu_link = base_link+(0.00, 0, 0.750) ⇒ [ 0.00, 0, -0.750]
    #   不换的后果：base_link 在 odom 里被抬到 z≈0.675（水平直行时 x/y/yaw 不受影响，
    #   但俯仰/侧倾一动就按 0.675 m 的假杆臂放大成 x/y 误差，RViz 里车也悬空）。
    lio_tf_adapter_hzmirm_node = Node(
        condition = IfCondition(PythonExpression([
            "'", LaunchConfiguration('lio'), "' != 'none' and '",
            LaunchConfiguration('lio'), "' != 'cartographer' and '",
            LaunchConfiguration('lio'), "' != 'small_point_lio' and '",
            LaunchConfiguration('robot'), "' == 'hzmirm'"])),
        package='lio_tf_adapter',
        executable='lio_tf_adapter_node',
        name='lio_tf_adapter',
        output='screen',
        parameters=[os.path.join(get_package_share_directory('lio_tf_adapter'), 'config', 'lio_tf_adapter.yaml'),
                    {'use_sim_time': use_sim_time,
                     'xyz': [0.0, 0.0, -0.75],   # hzmirm 的 imu_link 在 base_link+0,0,0.75
                     'rpy': [0.0, 0.0, 0.0],
                     # ★ 2026-10-21（§4.11）：父帧/输入帧（见默认模型那条的同名注释）
                     'odom_frame': _LevelFrame()}]
    )

    # ★ 2026-10-07：robot:=robot11 的 lio_tf_adapter —— 同包/同可执行文件/同节点名，
    #   唯一区别是杆臂（xyz）**和姿态补偿（rpy）**。与前两条互斥 ⇒ 同一时刻只有一个
    #    odom→base_link 发布者（契约不变）。
    #   为什么这次连 rpy 都要给：robot11 的雷达是**斜 30°** 装的，而 imu_link 按
    #   【MID-360 的 IMU 与雷达同壳】这条物理事实跟着雷达一起斜
    #   （好处：三份 LIO 配置的 extrinsic_T=[0,0,0.05]/extrinsic_R=I **一个字节都不用改**）。
    #   ⇒ LIO 的 body 系 = 斜 30° 的 IMU 系 ⇒ 必须用 rpy 把它转回水平的 base_link。
    #   数值由 _LioAdapterRobot11 从 URDF 几何**算**出来（不是手抄），随 URDF/安装方式变；
    #   用 Substitution 惰性求值（照抄本文件 _PackageShareFile 的设计原则：不选这个槽位零成本）。
    lio_tf_adapter_robot11_node = Node(
        condition = IfCondition(PythonExpression([
            "'", LaunchConfiguration('lio'), "' != 'none' and '",
            LaunchConfiguration('lio'), "' != 'cartographer' and '",
            LaunchConfiguration('lio'), "' != 'small_point_lio' and '",
            LaunchConfiguration('robot'), "' == 'robot11'"])),
        package='lio_tf_adapter',
        executable='lio_tf_adapter_node',
        name='lio_tf_adapter',
        output='screen',
        parameters=[os.path.join(get_package_share_directory('lio_tf_adapter'), 'config', 'lio_tf_adapter.yaml'),
                    {'use_sim_time': use_sim_time,
                     'xyz': [_LioAdapterRobot11('xyz')],   # T_imu_link←base_link（30° 倾斜下挂 0.05 m）
                     'rpy': [_LioAdapterRobot11('rpy')],   # 该 30° 旋转的逆 ⇒ 斜的 body 系转回水平
                     # ★ 2026-10-21（§4.11）：父帧/输入帧（见默认模型那条的同名注释）
                     'odom_frame': _LevelFrame()}]
    )

    # ★★ 2026-10-20（契约 v3 §13 / 选项 U）：`lio:=small_point_lio` **也**起 lio_tf_adapter。
    # ★★ 2026-10-21（契约 §4.14）：**所有 gravity 档都起它** —— SPL 节点统一走
    #    `publish_tf:=false + odom_convention:=sensor`（只发 T_ol），`odom→base_link` 的唯一
    #    发布者 = 本 adapter；父帧由 `_LevelFrame()` 给（tf ⇒ odom_level，base|lio|raw ⇒ odom）。
    #    为什么 raw/base 不能留给 LIO 自己发：§4.12 之后 LIO 的 `body` 档 TF 不含 extrinsic_R，
    #    会把 30° 安装倾角吞掉（raw 就不是 raw、base 的"斜 odom 里 2D scan 无逐点高度"也不成立）。
    #
    # ==================== 三方 `T_bl` 记账（写死在这里，改之前先读）====================
    # 记法（与 docs/frame_contract_v3.md §2.2 一致）：
    #   `T_bl := lookupTransform(livox_frame, "base_link")` = **base_link 在 livox 系里的位姿**
    #           （= URDF 里 `body_to_livox` 关节的位姿，robot11 sensor 档 = Rx(−30°) + t）。
    # 这 30° 倾角在整条链上**只允许被乘三次、每次方向固定**，且**三个数都从 URDF 来**：
    #   ① LIO **内部**：`T_il = (R=I, t=(0,0,0.05))`（livox→IMU body，MID-360 同壳）——
    #      在出点公式里乘**一次**（small_point_lio.cpp 的 `Lidar_R_wrt_IMU·p + Lidar_T_wrt_IMU`）。
    #      ★ 这一处**不含** 30°（倾角在 `base_link→livox_frame` 这条**外部**边上，不在雷达↔IMU 之间）；
    #      它的 0.05 m 又不是"倾斜外参"，所以别把它和下面两处混为一谈。
    #   ② E1 初始化（`gravity_align_rpy` = `_GravityAlignRpy()`）：把 `R_bl⁻¹ = R(base_link←livox_frame)`
    #      （= URDF 关节 rpy，robot11 sensor 档 **−30°**）当成"车体水平时雷达在世界里的姿态"，
    #      写成初始 `kf.x.rotation`，同时把初始地图按出点公式搬进世界系 —— **一次**。
    #      ⇒ odom 从此重力对齐；`base_link` 的倾角**不再**出现在 odom 里。
    #   ③ 本适配器（`xyz`/`rpy` = `_LioAdapterExtrinsic()`）：右乘 `T_bl`（robot11 sensor 档
    #      **rpy = +30°**、`xyz = −Rᵀ·p_imu`）把 LIO 的 body 位姿变成 base_link 位姿 —— **一次**：
    #          q_out = q_lio · q_offset、t_out = t_lio + q_lio·t_offset      （= T_ob = T_ol·T_bl）
    #      ⚠️ 与 ② 的方向**相反**（一个是 R_bl⁻¹ 进状态，一个是 T_bl 进输出）—— 这不是重复抵消：
    #         ② 决定"世界系是哪一系"（odom 竖直），③ 决定"车体在 odom 里的姿态"（base_link 水平）。
    #         把 ③ 的 rpy 写成 −30° 的**同号**、或把它归零，就会得到 30° 的假滚转/假俯仰。
    #  ⇒ 判据（可复核）：`T_ob·T_bl⁻¹ ≈ T_ol`（位姿一致性），且 `rpy(odom→base_link) ≈ 0`（静止）。
    # =============================================================================
    lio_tf_adapter_spl_node = Node(
        # ★ 2026-10-21（§4.11）：这个 adapter 现在**两档都要起** ——
        #   ① E1 实验臂（有效值 != off）：LIO 不发 TF、/Odometry = T_ol ⇒ 由它合成 T_bl；
        #   ② 默认档（有效值 off + level_frame=odom_level）：同上（LIO 的 off 档 Node C 也不发 TF），
        #      且它的**父帧 = odom_level**（左乘静态边）。
        #   只有回滚档（off + level_frame=odom）不起它：那时 odom→base_link 由 LIO 自己发。
        condition = IfCondition(PythonExpression([
            "'", LaunchConfiguration('lio'), "' == 'small_point_lio'"])),
        package='lio_tf_adapter',
        executable='lio_tf_adapter_node',
        name='lio_tf_adapter',
        output='screen',
        parameters=[os.path.join(get_package_share_directory('lio_tf_adapter'), 'config', 'lio_tf_adapter.yaml'),
                    {'use_sim_time': use_sim_time,
                     # 话题：LIO 的 /Odometry 已被 launch remap 成 /odom（统一口径）；
                     # 内容 = T_ol（odom_convention:=sensor 档），所以这里必须**合成**一次 T_bl。
                     'odom_topic': '/odom',
                     'xyz': [_LioAdapterExtrinsic('xyz')],   # T_imu_link←base_link（URDF 几何算，含 0.05 m）
                     'rpy': [_LioAdapterExtrinsic('rpy')],   # = R_bl 的逆（robot11 sensor 档 +30°）
                     # ★ 2026-10-21（§4.11）：父帧 = level_frame（默认 odom_level）+ 输入帧 = odom。
                     #   父帧 != 输入帧 ⇒ 本节点用 TF **左乘**那条静态边 T_odom_level←odom
                     #   （唯一来源 = odom_level_tf；查不到就不发 TF，绝不发错的边）。
                     'odom_frame': _LevelFrame()}]
    )

    # ★★ 2026-10-21（契约 v3 §4.11）：**静态边 `odom → odom_level` 的唯一发布者**。
    #   它把"重力对齐 + 地面 z 原点"从**估计器初始化补丁**（E1）搬到**帧图**上：
    #     · 一条 latched 静态变换（`/tf_static`，TRANSIENT_LOCAL，只发一次）⇒ 连续、不跳变；
    #     · 值只由 **URDF**（`gravity_align_rpy` = 解析出的 base_link←livox 安装 rpy）
    #       + **几何**（`gravity_align_h` = 传感器离地高度，`extrinsic_T` = livox 在 IMU 系）算出
    #       —— 与 E1 同一套数学（"把 body 系量到的重力方向转到 −z" + "把原点放到地面"），
    #       但**只算一次、只发一次**，不再改估计器的状态；
    #     · `input_world` / `input_z` / `output_z` 由 `_level_tf_geometry()` 按 LIO 槽位给：
    #       SPL-off → tilted/sensor（要转 −30° 并把地面放到 0）；pointlio → level/sensor（只平移，
    #       它的 Set_init 已经把世界摆正，**绝不能再转一次**）；E1 实验臂 → level/ground ⇒ 恒等；
    #       none/cartographer → 恒等别名（不接管这两个槽位）。
    #   诊断（只读、只写日志）：`gravity_align_h_check`（拟合地面 ⇒ h_meas，与 E1b 同阈值）
    #   和 URDF↔IMU 的 Δ 互检（2°/5° ⇒ INFO/WARN/ERROR，与 E1 hybrid 同一组阈值；
    #   但**不会**因此改用 IMU 值 —— 静态边的值是标定事实，URDF 是唯一所有者）。
    odom_level_tf_node = Node(
        condition = IfCondition(PythonExpression([
            "'", _LevelFrame(), "' == 'odom_level'"])),
        package='rm_nav_bringup',
        executable='odom_level_tf.py',
        name='odom_level_tf',
        output='screen',
        parameters=[{
            'use_sim_time': use_sim_time,
            'parent_frame': 'odom',
            'child_frame': 'odom_level',
            # 安装 rpy 与离地高度：**同一个 URDF 解析器**（与 robot_description 同源，禁手填）
            'gravity_rpy_deg': [_GravityAlignRpy()],
            'sensor_height': [_GravityAlignH()],
            # ★ 2026-10-21（契约 §4.12）：t_IL 从 URDF 解析（robot11 = [0,0,0.05]，与三份 LIO 配置同值）
            'extrinsic_t': [_MountExtrinsic('xyz')],
            'input_world': _LevelTfParam('input_world'),
            'input_z': _LevelTfParam('input_z'),
            'output_z': _LevelTfParam('output_z'),
            # 诊断（只读；`check_*=False` 只关日志，不改发布值）
            'check_ground': True,
            'cloud_topic': '/cloud_registered',
            # ★★ 2026-10-21（Part 1）：z 原点来源 = **`urdf`（默认，确定性）**。
            #   为什么能回到 urdf：`odom` 的 z 原点原本被"出生下沉期间的初始化"抬高 ~0.13 m
            #   （根因 = 初始化地图攒了整段下沉的点云 + 少 t_IL），那件事已经在估计器侧修掉
            #   （`init_settle_hold` / `init_map_extrinsic`，见 docs §30）⇒ 静态边可以直接用
            #   URDF 的 h_imu（= 0.216226 m），地面 z 应落在 0 ± 1 cm，**跑间可比较**。
            #   `measured` 保留：第一帧点云拟合地面（§29 的临时挡板；跑间抖 + h_meas 必然 ERROR）。
            # ★ 2026-10-21（§4.14）：z 原点来源固定 = URDF（确定性；旧参数已删除）
            'z_origin_source': 'urdf',
            'ground_check_delay_s': 0.5,
            'ground_check_timeout_s': 90.0,
            'check_imu': True,
            'imu_topic': '/imu/data',
            'imu_samples': 200,
        }],
    )

    # 注（2026-09-22 更正，原文写反了）：`body` **并不在 URDF 里**（曾试图用 imu_link→body 固定关节
    # 兜住 LIO 的 odom child_frame_id，但会造成 body 双父边，已撤销 —— 见 issues_and_findings.md #19/#21）。
    # 现在的做法：LIO 的 odom `child_frame_id` 直接写 `imu_link`（FAST_LIO laserMapping.cpp:631）→
    # **不需要任何 body 桥**。FAST-LIO 仍会发一条 `camera_init→body`，那是**孤立岛（无父）**，无害。
    # 真正要防的是"多父边"：`map`/`odom` 一旦出现两个父，tf2 的查找结果会在两条路径间跳
    # → 症状是 map→odom 高频甩动 + 几十度大跳（与"SLAM 在矫正"很容易混淆）。

    # T1（修正版）：帧桥只在「nav + 未选择任何重定位模块 + 启用 LIO」时启动，
    # 即把 LIO 当作绝对定位（map≡camera_init、odom≡body）的回退用法。
    # amcl / beluga(= beluga_amcl) / slam_toolbox / icp_registration / gicp_registration
    # （= 槽位 gicp 与 small_gicp —— 两者是同一个节点、只换 backend）都会自行
    # 发布 map→odom，绝不能再叠加静态桥（否则 map/odom 多父边）。
    # ★ 2026-10-05：再排除 'small_point_lio' —— 它既不发 camera_init→body（那条链的两个帧都不存在），
    #   又把 odom 直接当世界系（自己发 odom→base_link）⇒ 它需要的是 **map≡odom 单条静态桥**，
    #   见下面的 tf_bridge_spl_map_to_odom_node。
    icp_frame_bridge_condition = IfCondition(PythonExpression([
        "'", LaunchConfiguration('mode'), "' == 'nav' and '",
        LaunchConfiguration('localization'), "' == '' and '",
        LaunchConfiguration('lio'), "' != 'none' and '",
        LaunchConfiguration('lio'), "' != 'cartographer' and '",
        LaunchConfiguration('lio'), "' != 'small_point_lio'"]))

    tf_bridge_node = Node(
        condition=icp_frame_bridge_condition,
        package='tf2_ros',
        executable='static_transform_publisher',
        name='tf_bridge_camera_init_to_map',
        arguments=['0', '0', '0', '0', '0', '0', 'camera_init', 'map'],
        parameters=[{'use_sim_time': use_sim_time}]
    )
    
    tf_bridge_node2 = Node(
        condition=icp_frame_bridge_condition,
        package='tf2_ros',
        executable='static_transform_publisher',
        name='tf_bridge_body_to_odom',
        arguments=['0', '0', '0', '0', '0', '0', 'body', 'odom'],
        parameters=[{'use_sim_time': use_sim_time}]
    )

    # lio:=small_point_lio + localization:=''（回退用法：LIO 当绝对定位）的帧桥。
    # 它的 world 帧就叫 odom（自己发 odom→base_link，没有 camera_init/body）⇒ map≡odom 恒等即可。
    # 只发 map→odom 一条：绝不发 camera_init/body 桥（那两个帧在本槽位根本不存在，发了就是孤立岛）。
    tf_bridge_spl_map_to_odom_node = Node(
        condition=IfCondition(PythonExpression([
            "'", LaunchConfiguration('mode'), "' == 'nav' and '",
            LaunchConfiguration('localization'), "' == '' and '",
            LaunchConfiguration('lio'), "' == 'small_point_lio'"])),
        package='tf2_ros',
        executable='static_transform_publisher',
        name='tf_bridge_spl_map_to_odom',
        arguments=['0', '0', '0', '0', '0', '0', 'map', 'odom'],
        parameters=[{'use_sim_time': use_sim_time}]
    )

    # 注：base_link→base_link_fake 由 fake_vel_transform 以 20Hz 发布（含云台转角），
    # 原先这里的静态桥是重复发布（P4），已删除。
    
    # 在mapping模式下也需要启动map_server来显示静态地图（如果存在）
    # 但只在nav模式下才加载静态地图进行定位
    # 对于mapping模式，我们主要依赖LIO的点云地图
    # ===== 场景形态（mode）三种，启动集明显不同 =====
    #   mapping  : Gazebo + LIO(+RViz) + 在线 SLAM 后端         —— 无导航栈、无地图加载、无重定位
    #   slam_nav : 上述 + 导航栈（costmap 直接吃在线 SLAM 的 /map 与 map→odom）—— 无 map_server、无重定位
    #   nav      : Gazebo + LIO + 重定位(amcl/beluga/slam_toolbox-loc/icp/gicp/small_gicp/cartographer) + 导航栈 —— 无在线 SLAM 后端
    mode_nav = ["'", LaunchConfiguration('mode'), "' == 'nav'"]
    mode_slam_nav = ["'", LaunchConfiguration('mode'), "' == 'slam_nav'"]
    mode_mapping = ["'", LaunchConfiguration('mode'), "' == 'mapping'"]

    # 导航栈：先建后导(nav) + 边建边导(slam_nav)；纯建图(mapping)不启动，省下 7 个 nav2 节点与两张 costmap
    nav_stack_condition = IfCondition(PythonExpression(
        ['('] + mode_nav + [' or '] + mode_slam_nav + [')']))

    # 在线 SLAM 后端（slam_toolbox async / cartographer 在线建图）：纯建图 + 边建边导
    online_mapping_condition = IfCondition(PythonExpression(
        ['('] + mode_mapping + [' or '] + mode_slam_nav + [')']))

    # 2D 建图后端二选一（mapper:=slam_toolbox|cartographer，mode:=mapping 或 slam_nav 生效）
    # 注：lio:=cartographer（全包形态）时 mapper 槽整体跳过 —— 那一个 cartographer 已经在建图并发 /map。
    slam_mapping_condition = IfCondition(PythonExpression(
        ['('] + mode_mapping + [' or '] + mode_slam_nav + [") and '",
         LaunchConfiguration('mapper'), "' == 'slam_toolbox' and '",
         LaunchConfiguration('lio'), "' != 'cartographer'"]))
    carto_mapping_condition = IfCondition(PythonExpression(
        ['('] + mode_mapping + [' or '] + mode_slam_nav + [") and '",
         LaunchConfiguration('mapper'), "' == 'cartographer' and '",
         LaunchConfiguration('lio'), "' != 'cartographer'"]))

    # ===== 在线 2D 建图后端（slam_toolbox）+ 「续建 + 场地隔离」=====
    # 与改造前的差别只有两点：① 节点在 OpaqueFunction 里构造（这样才能按"存档在不在/合不合规"
    # 决定传不传 map_file_name）；② 判定/横幅提前到 t=0（节点本身仍由内部 TimerAction 延后 4 s）。
    # 节点的包/可执行文件/节点名/参数文件一律没变 ⇒ /map、map→odom 的"唯一发布者"契约不变。
    def _launch_slam_toolbox_mapping(context, *args, **kwargs):
        guard = _load_map_asset_guard()
        world_v = context.perform_substitution(LaunchConfiguration('world')).strip()
        name_v = context.perform_substitution(LaunchConfiguration('map_name')).strip() or world_v
        autocontinue = _as_bool(context.perform_substitution(LaunchConfiguration('map_autocontinue')),
                                'map_autocontinue')
        allow_mismatch = _as_bool(
            context.perform_substitution(LaunchConfiguration('map_allow_world_mismatch')),
            'map_allow_world_mismatch')
        start_pose = _as_pose3(context.perform_substitution(LaunchConfiguration('map_start_pose')),
                               'map_start_pose')
        map_dir_path = guard.map_dir(rm_nav_bringup_dir)
        base = os.path.join(map_dir_path, name_v)
        resolution = _mapper_resolution(slam_toolbox_mapping_file_dir)

        verdict = None
        if autocontinue:
            verdict = guard.verify(base, name_v, world_v, kind=guard.KIND_POSEGRAPH,
                                   allow_mismatch=allow_mismatch,
                                   map_start_pose=start_pose, resolution=resolution)
            if verdict['code'] == 'fresh':
                banner = (verdict['message'] +
                          '\n  · 本次会话的存档名 = %s（world=%s）；保存用：'
                          ' tools/scripts/mapping/map_archive.sh save'
                          '\n  · 想续建别的存档就加 map_name:=<名字>；想永远从零建就加 map_autocontinue:=False'
                          % (name_v, world_v))
            elif verdict['may_load']:
                banner = verdict['message']
            else:
                # ★ 拒绝：直接抛 ⇒ launch 收尾、退出码 1、错误整段打到 [ERROR]（不静默、不半启动）
                raise RuntimeError(verdict['message'])
        else:
            banner = ('[map_archive] map_autocontinue:=False ⇒ 本次**从零建图**，不加载任何旧状态'
                      '（存档名仍为 %s，保存时会同名覆盖 map/%s.*）' % (name_v, name_v))

        params = {'use_sim_time': use_sim_time}
        if verdict is not None and verdict['may_load']:
            params['map_file_name'] = base          # ← slam_toolbox 反序列化并接着建（续建的全部秘密）
            params['map_start_pose'] = start_pose   # ← 机器人在旧图里的位姿（出生点相对系 ⇒ [0,0,0]）
        # ★ 2026-10-29（meas §46.3）：**per-world mapper 槽** + 两个显式覆盖（<=0 = 用槽）。
        #   2026 不在 _MAPPER_PARAMS_BY_WORLD 里且两个覆盖都是 -1（默认）⇒ mapper_overrides 为空
        #   ⇒ params 与 node 的构造**逐字节不变**（默认路径不变）。
        mapper_overrides = dict(_MAPPER_PARAMS_BY_WORLD.get(world_v, {}))
        mt_dist_raw = context.perform_substitution(
            LaunchConfiguration('slam_min_travel_distance')).strip()
        mt_head_raw = context.perform_substitution(
            LaunchConfiguration('slam_min_travel_heading')).strip()
        try:
            mt_dist = float(mt_dist_raw) if mt_dist_raw else -1.0
            mt_head = float(mt_head_raw) if mt_head_raw else -1.0
        except ValueError:
            raise RuntimeError(
                '[mapper 槽] slam_min_travel_distance/heading 不是数字：%r / %r'
                % (mt_dist_raw, mt_head_raw))
        if mt_dist > 0.0:
            mapper_overrides['minimum_travel_distance'] = mt_dist
        if mt_head > 0.0:
            mapper_overrides['minimum_travel_heading'] = mt_head
        if mapper_overrides:
            params.update(mapper_overrides)
            banner += (
                '\n  · [mapper 槽] world=%s ⇒ %s'
                '（per-world 槽：2027 = meas §48 的 A/B 赢家；2026 保持参数文件原值。'
                'A/B：slam_min_travel_distance:=0.6 slam_min_travel_heading:=0.5；'
                '见 meas §45.2c / §46.3 / §48）'
                % (world_v,
                   ', '.join('%s=%s' % (k, mapper_overrides[k])
                             for k in sorted(mapper_overrides))))
        node = Node(
            package='slam_toolbox',
            executable='async_slam_toolbox_node',
            name='slam_toolbox',
            output='screen',
            parameters=[slam_toolbox_mapping_file_dir, params],
        )
        # ★ 2026-10-06（事故后）：本次会话的**唯一身份号**。`.session.yaml` 与 ROS 图上的
        #   会话播报器共用它 ⇒ `save` 能一眼看出"文件里记的"和"活栈上广播的"是不是同一次。
        session_id = uuid.uuid4().hex[:12]
        _write_session_state(map_dir_path, {
            'map_name': name_v,
            'world': world_v,
            'map_dir': map_dir_path,
            'pcd_dir': guard.pcd_dir(rm_nav_bringup_dir),
            'map_start_pose': start_pose,
            'map_autocontinue': autocontinue,
            'map_allow_world_mismatch': allow_mismatch,
            'resumed': bool(verdict is not None and verdict['may_load']),
            'archive_base': base,
            'session_id': session_id,
            'session_pid': os.getpid(),
            'launch_cmdline': list(sys.argv),     # save 用它把"记录的那次 launch"与活进程 argv 逐项对比
            'started_at': guard.now_iso(),
            'written_by': 'bringup_sim.launch.py',
        })
        actions = [LogInfo(msg=banner), TimerAction(period=4.0, actions=[node])]

        # ★ 2026-10-06（事故后）：**会话播报器**（只发布，不改变既有节点集/时序）。
        #   动机：`save` 在另一个终端跑，它必须知道"现在这套栈是谁"，而 `.session.yaml`
        #   会被任何后启动的 launch 覆盖（那天 31.89 MB 位姿图就是这么写到别人名字上的）。
        #   播报器随本次 launch 生、随本次 launch 死 ⇒ 身份不可被后人改写；它自己还会核对
        #   "图上是否只有一个 /slam_toolbox 且它提供 /slam_toolbox/serialize_map"。
        #   不需要它时：map_session_announce:=False（save 会退到"活 launch 进程命令行 /
        #   .session.yaml+活性证明"，两条都不成立就拒绝）。
        if _as_bool(context.perform_substitution(LaunchConfiguration('map_session_announce')),
                    'map_session_announce'):
            actions.append(Node(
                package='rm_utils',
                executable='map_session_announcer.py',
                name='map_session',
                output='screen',
                parameters=[{
                    'map_name': name_v,
                    'world': world_v,
                    'archive_base': base,
                    'map_start_pose': '[%r, %r, %r]' % tuple(start_pose),
                    'resumed': bool(verdict is not None and verdict['may_load']),
                    'autocontinue': autocontinue,
                    'allow_world_mismatch': allow_mismatch,
                    'started_at': guard.now_iso(),
                    'session_id': session_id,
                    'launch_pid': os.getpid(),
                }],
            ))

        # ★ 2026-10-06：**续建成功时**才追加"一次性一致性检查"节点（从零建图不创建它）。
        #   期望值取**存档 sidecar 里记录的 map_start_pose**（不是本次传的 map_start_pose）：
        #   要比的是"存档说它自己是什么样" vs "加载后现实是什么样"，用本次参数比等于自己跟自己比。
        if verdict is not None and verdict['may_load']:
            check_on = _as_bool(context.perform_substitution(LaunchConfiguration('map_resume_check')),
                                'map_resume_check')
            if check_on:
                man = verdict.get('manifest') or {}
                exp = [float(v) for v in (man.get('map_start_pose') or [0.0, 0.0, 0.0])]
                sp = man.get('spawn_pose') or {}
                check_node = Node(
                    package='rm_utils',
                    executable='map_resume_check.py',        # scripts= 装到 lib/rm_utils/
                    name='map_resume_check',
                    output='screen',
                    parameters=[{
                        'use_sim_time': use_sim_time,
                        'map_frame': 'map', 'odom_frame': 'odom', 'base_frame': 'base_link',
                        'expected_pose': exp,
                        'archive_name': name_v,
                        'archive_base': base,
                        'archive_world': man.get('world') or world_v,
                        'archive_spawn': [float(sp.get('x', 0.0)), float(sp.get('y', 0.0)),
                                          float(sp.get('z', 0.0)), float(sp.get('yaw', 0.0))],
                        'pcd_path': os.path.join(guard.pcd_dir(rm_nav_bringup_dir), name_v + '.pcd'),
                        'check_delay': _as_float(context.perform_substitution(
                            LaunchConfiguration('map_resume_check_delay')), 'map_resume_check_delay'),
                        'pos_tol': _as_float(context.perform_substitution(
                            LaunchConfiguration('map_resume_check_pos_tol')), 'map_resume_check_pos_tol'),
                        'yaw_tol_deg': _as_float(context.perform_substitution(
                            LaunchConfiguration('map_resume_check_yaw_tol_deg')),
                            'map_resume_check_yaw_tol_deg'),
                        'strict': _as_bool(context.perform_substitution(
                            LaunchConfiguration('map_resume_check_strict')), 'map_resume_check_strict'),
                    }],
                )
                actions.append(check_node)

                # strict 模式：检查节点以**非 0**退出码结束 ⇒ 收栈（非 0 才收，所以"检查通过后正常退出"
                # 不会误伤；退出码 0 时这个 handler 返回空列表，什么都不做）。
                def _on_check_exit(event, _context, _name=name_v):
                    rc = getattr(event, 'returncode', 0)
                    if rc not in (0, None):
                        return [LogInfo(msg=('[map_resume_check] ❌ 续建一致性检查不通过（退出码 %s）⇒ '
                                             'map_resume_check_strict:=True，收栈。存档 %s 未被写入。'
                                             % (rc, _name))),
                                Shutdown(reason='map_resume_check strict failure')]
                    return []

                actions.append(RegisterEventHandler(OnProcessExit(target_action=check_node,
                                                                  on_exit=_on_check_exit)))
        return actions

    start_mapping = GroupAction(
        condition=slam_mapping_condition,
        actions=[OpaqueFunction(function=_launch_slam_toolbox_mapping)],
    )

    start_cartographer_mapping = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(rm_nav_bringup_dir, 'launch', 'cartographer_sim.launch.py')),
        condition = carto_mapping_condition,
        launch_arguments={
            'configuration_basename': 'cartographer.lua',
            # ★ 先验来源必须是**独立的**底盘/轮速里程计，不能用 LIO 自己的 /odom：
            #   同源（同一份点云）+ 晚到（LIO 处理完整帧才发）→ 撞 cartographer 的时间序 CHECK
            #   → exit -6(SIGABRT)，并形成反馈回路。详见 cartographer.lua 顶部注释、
            #   docs/issues_and_findings.md #21、docs/sim_real_contract.md §七.5。
            #   仿真 = /odom_ground_truth（planar_move）；实车 = 下位机轮速 odom。
            'odom_topic': '/odom_ground_truth'}.items()
    )

    # lio:=cartographer（全包形态）+ mapping/slam_nav —— 同一个 cartographer 既建图又当里程计源。
    # mapper 槽此时被跳过（上面两个 condition 都要求 lio != cartographer）→ 不会出现两个 /map 发布者。
    start_cartographer_as_lio_mapping = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(rm_nav_bringup_dir, 'launch', 'cartographer_sim.launch.py')),
        condition = carto_as_lio_mapping_condition,
        launch_arguments={
            'configuration_basename': 'cartographer_lio.lua',
            # 全包形态没有 LIO 的 /odom → 用仿真底盘里程计喂 use_odometry（实车换成下位机轮速）
            'odom_topic': '/odom_ground_truth'}.items()
    )

    # ===== 3D 点云累加器（cloud_accumulator:=True，仅 mode:=mapping）=====
    # 目的：让 **3D 先验**（PCD/<map_name>.pcd）也能跨会话续建，同样受 world/spawn 守卫保护。
    # 契约：它只**订阅**点云 + 查 TF，不发 /map、不发任何 TF、不发 /segmentation
    #   ⇒ 「map→odom 单一发布者」「/segmentation/* 单一发布者」两条契约逐字不变。
    # 默认关闭（理由见 declare_cloud_accumulator_cmd 的 description）。
    cloud_accumulator_condition = IfCondition(PythonExpression([
        "'", LaunchConfiguration('mode'), "' == 'mapping' and '",
        LaunchConfiguration('cloud_accumulator'), "' == 'True'"]))

    def _launch_cloud_accumulator(context, *args, **kwargs):
        guard = _load_map_asset_guard()
        world_v = context.perform_substitution(LaunchConfiguration('world')).strip()
        name_v = context.perform_substitution(LaunchConfiguration('map_name')).strip() or world_v
        autocontinue = _as_bool(context.perform_substitution(LaunchConfiguration('map_autocontinue')),
                                'map_autocontinue')
        allow_mismatch = _as_bool(
            context.perform_substitution(LaunchConfiguration('map_allow_world_mismatch')),
            'map_allow_world_mismatch')
        target_frame_v = (context.perform_substitution(
            LaunchConfiguration('cloud_accumulator_target_frame')) or '').strip() or 'map'
        if target_frame_v not in ('map', 'odom'):
            raise RuntimeError("[launch] cloud_accumulator_target_frame:=%r 不是可用取值（map | odom）"
                               % target_frame_v)
        # 3D 先验一旦越过场地边界同样是"把两张图叠在一起"⇒ 走同一份 sidecar / 同一套判定
        # （节点内部还会在 load/save 前各查一次；这里先查是为了在**起栈时**就把问题喊出来，
        #   但 3D 存档不匹配**不终止 launch** —— 2D 位姿图才是主线，用户可能只想建 2D）。
        verdict = None
        if autocontinue:
            verdict = guard.verify(os.path.join(guard.pcd_dir(rm_nav_bringup_dir), name_v),
                                   name_v, world_v, kind=guard.KIND_PCD,
                                   allow_mismatch=allow_mismatch)
            if verdict['may_load']:
                banner = verdict['message']
            elif verdict['code'] == 'fresh':
                banner = ('[map_archive] 3D 先验：没有 PCD/%s.pcd ⇒ 本次从零点云开始累积'
                          '（cloud_accumulator 的 save/load 服务在 ~/save、~/load）' % name_v)
            else:
                # 3D 这一路被拒绝**不终止 launch**（2D 位姿图才是主线，用户可能只想建 2D）；
                # 节点内部还会在 load/save 前再各查一次 ⇒ 它不会加载、也不会覆盖那份 PCD。
                banner = ('[map_archive] ⚠️ 3D 先验这一路被守卫拒绝（**2D 建图不受影响**）：\n' +
                          verdict['message'])
        else:
            banner = ('[map_archive] 3D 先验：map_autocontinue:=False ⇒ 不加载 PCD/%s.pcd，'
                      '从零点云开始累积' % name_v)
        node = Node(
            package='cloud_accumulator',
            executable='cloud_accumulator_node',
            name='cloud_accumulator',
            output='screen',
            parameters=[{
                'use_sim_time': use_sim_time,
                'map_name': name_v,
                'world': world_v,
                'allow_world_mismatch': allow_mismatch,
                'autoload': autocontinue,
                'pcd_dir': guard.pcd_dir(rm_nav_bringup_dir),
                # 与 PCD/ 既有资产的体素口径一致（0.10 m，见 docs/mapping_small_point_lio.md §6.2）
                'voxel_size': 0.10,
                # 累积坐标系（§24.5 鬼影修法）：map（默认）| odom
                'target_frame': target_frame_v,
            }],
        )
        return [LogInfo(msg=banner), TimerAction(period=6.0, actions=[node])]

    start_cloud_accumulator = GroupAction(
        condition=cloud_accumulator_condition,
        actions=[OpaqueFunction(function=_launch_cloud_accumulator)],
    )

    # 纯建图（mode:=mapping）不再启动 nav2，因此 nav2 自带的 rviz_launch 也不会起。
    # 但建图时最需要的可视化恰恰是 RViz（看 /map 边建边长）→ 这里单独补一个 RViz。
    mapping_rviz_node = Node(
        condition = IfCondition(PythonExpression([
            "'", LaunchConfiguration('mode'), "' == 'mapping' and '",
            LaunchConfiguration('nav_rviz'), "' == 'True'"])),
        package='rviz2',
        executable='rviz2',
        name='rviz2_mapping',
        # 建图档用 nav2.rviz（只关心 /map 边建边长；这里不是导航的显示配置，
        # 导航那份由上面的 `rviz_config` 决定 = tdt.rviz）。
        arguments=['-d', os.path.join(get_package_share_directory('rm_navigation'), 'rviz', 'nav2.rviz')],
        parameters=[{'use_sim_time': use_sim_time}],
    )

    # ★ 2026-10-21：`band_guard:=True` 才存在的只读诊断节点（默认档 condition 恒假 ⇒ 节点集不变）。
    #   它在 t=0 起（不挡 nav2 的 10 s 时序），自己轮询 /scan、TF 与两张 costmap 的参数服务；
    #   参数**单一真源** = 运行期参数服务（不是 launch 传参）⇒ 不会与深合并/rewrite 后的值漂移。
    band_guard_node = Node(
        condition=IfCondition(PythonExpression([
            "'", LaunchConfiguration('band_guard'), "'.lower() == 'true' and (",
            "'", LaunchConfiguration('mode'), "' == 'nav' or '",
            LaunchConfiguration('mode'), "' == 'slam_nav')"])),
        package='rm_utils',
        executable='band_guard.py',
        name='band_guard',
        output='screen',
        parameters=[{
            'use_sim_time': use_sim_time,
            'scan_topic': '/scan',
            'costmap_nodes': ['/local_costmap/local_costmap',
                              '/global_costmap/global_costmap'],
            'period_s': 5.0,
            'params_refresh_s': 30.0,
            'min_scan_rate_hz': 1.0,
            'scan_stale_s': 1.0,
            'inband_warn_fraction': 0.10,
            'y_onesided_margin_m': 0.05,
            'rate_limit_s': 5.0,
            'status_topic': '/band_guard/status',
            'publish_status': True,
        }],
    )

    start_navigation2 = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(navigation2_launch_dir, 'bringup_rm_navigation.py')),
        # 只在 nav / slam_nav 下启动；纯建图(mapping)不需要规划控制，省 CPU（重场景 RTF 本来就紧张）
        condition = nav_stack_condition,
        launch_arguments={
            'use_sim_time': use_sim_time,
            'map': empty_map_dir,
            **nav2_params_launch_args,
            'global_obstacle': LaunchConfiguration('global_obstacle'),
            'local_obstacle': _EffectiveLocalObstacle(),
            'nav_rviz': use_nav_rviz,
            # ★★★ 2026-11-11（最终决定）：`planner:=tdt` 槽位**回到 T-DT 规划器**
            #   （nav2_params_sim_planner_tdt.yaml 已回退到 `rm_tdt_planner/TdtPlanner`），
            #   因此这里也回到 **tdt.rviz**（与 T-DT 发布的话题一一对应）。
            #   历史教训：这个 rviz_config 才是**真正生效**的那条路径；
            #   另一处 `-d ...nav2.rviz` 只服务建图档（mode:=mapping），与这里无关。
            'rviz_config': PathJoinSubstitution([
                get_package_share_directory('rm_navigation'), 'rviz',
                PythonExpression([
                    "'tdt.rviz' if '", LaunchConfiguration('planner'), "' == 'tdt' else 'nav2.rviz'"])])}.items()
    )

    # 在mapping模式下且不使用slam时，加载空地图
    # map_server现在由lifecycle_manager管理

    ld = LaunchDescription()

    # ★ 2026-10-27（契约 §4.15）：已删除参数的 **t=0 守卫** —— 必须是**第一个** Action：
    #   传了 `robot11_mount:=…` / `turret_yaw_deg:=…` / `turret_pitch_deg:=…` 就在这里停，
    #   任何节点都不会被起（ROS 2 Humble 对未知 launch 参数本身是静默接受的，见 §28.4）。
    ld.add_action(OpaqueFunction(function=_check_removed_launch_args))

    # Declare the launch options
    ld.add_action(declare_use_sim_time_cmd)
    ld.add_action(declare_use_lio_rviz_cmd)
    ld.add_action(declare_nav_rviz_cmd)
    # ★ 2026-10-07：Gazebo GUI / 在线模型库（默认值 = 改造前行为；纯增量，无节点集合/时序变化）
    ld.add_action(declare_mask_input_topic)
    ld.add_action(declare_mask_z_min)
    ld.add_action(declare_mask_impl)
    ld.add_action(declare_robot_height)
    ld.add_action(declare_mask_z_max)
    ld.add_action(declare_gui_cmd)
    ld.add_action(declare_gazebo_offline_cmd)
    # ★ 2026-10-07 Phase 3：`robot` 必须**声明在 spin_speed 之前** —— spin_speed 的默认值是
    #   "按槽位给"的（robot11 ⇒ 0.0），而 launch 的声明动作是**按顺序执行**的：
    #   声明顺序反了就读不到 robot（实测会退化成旧默认 5.0，甚至抛 SubstitutionFailure）。
    ld.add_action(declare_robot_cmd)
    ld.add_action(declare_spin_speed_cmd)
    ld.add_action(declare_world_cmd)
    ld.add_action(declare_lio_sam_cmd)
    ld.add_action(declare_lio_sam_delay_cmd)
    ld.add_action(declare_lio_sam_rviz_cmd)
    ld.add_action(declare_lidar_tilt_cmd)
    ld.add_action(declare_sim_backend_cmd)
    # ★ 2026-10-27（契约 §4.15）：`turret_yaw_deg` / `turret_pitch_deg` / `robot11_mount` 已删除
    #   （云台固定 0/0；安装方式只剩 xacro 默认的 sensor）⇒ 这里不再有它们的声明。
    # ★★ 2026-10-21（契约 §4.14）：重力/水平帧的**唯一用户开关**。必须最先声明（下游派生都读它）。
    ld.add_action(declare_gravity_cmd)
    ld.add_action(declare_local_frame_cmd)
    # ---- 以下 6 个 = **硬报错别名**（只为让 --show-args 还能看到"它们被 gravity 取代"）----
    ld.add_action(declare_level_frame_cmd)
    ld.add_action(declare_gravity_align_mode_cmd)
    ld.add_action(declare_gravity_align_z_origin_cmd)
    ld.add_action(declare_lio_init_settle_cmd)
    ld.add_action(declare_lio_init_map_extrinsic_cmd)
    ld.add_action(declare_z_origin_source_cmd)
    # ★ Phase 4：robot:=robot11 的视觉 mesh 档位（decimated | full）
    ld.add_action(declare_robot11_visual_cmd)
    # 选了哪个模型，日志里给一句收据（两条互斥；默认那条不改变任何行为）
    ld.add_action(LogInfo(
        condition=IfCondition(PythonExpression(["'", LaunchConfiguration('robot'), "' == ''"])),
        msg='[robot] 模型槽位 = 默认（urdf/sentry_robot_sim_rigid.xacro = 单刚体底盘生成物；'
            '几何与 urdf/sentry_robot_sim.xacro 逐条相等）：雷达 base_link+0.12,0,0.175，'
            'linefit sensor_height=0.226（现行标定，未改）；'
            '⚠️ 与旧默认的差别只有"轮关节 fixed + 轮子对地摩擦 0.02"，见 docs §20'))
    ld.add_action(LogInfo(
        condition=IfCondition(PythonExpression(["'", LaunchConfiguration('robot'), "' == 'hzmirm'"])),
        msg=['[robot] 模型槽位 = hzmirm（urdf/sentry_robot_hzmirm_sim.xacro）：用户给的哨兵 URDF，'
             '雷达在云台头上、离地 ~0.80 m（比默认模型高 0.57 m）⇒ '
             '本次 linefit 用 segmentation_sim_hzmirm.yaml（sensor_height 重新标定 + '
             'gravity_aligned_frame=base_link），lio_tf_adapter 杆臂改为 [0,0,-0.75]。'
             '云台**固定**在 yaw=0 / pitch=0（2026-10-27 起 `turret_yaw_deg`/`turret_pitch_deg` '
             '已删除：云台没有控制器、上游两个关节都是 fixed，它们只是 spawn 时的静态姿态；'
             '0/0 = 与上游 URDF 数值等价）。数值对照/回滚见 docs/robot_models.md']))
    ld.add_action(LogInfo(
        condition=IfCondition(PythonExpression(["'", LaunchConfiguration('robot'), "' == 'robot11'"])),
        msg=['[robot] 模型槽位 = robot11（urdf/sentry_robot_robot11_sim.xacro）：用户的哨兵，'
             '真 mesh 视觉 + 真 inertial；雷达在**底盘**上（不在云台）斜 30° 下俯，离地 0.2595 m；'
             '足印内切 0.300 / 外接 0.3565 m；质量 9.5521 kg。',
             '  · 雷达安装倾角 = 上游 URDF 的 body_to_livox.rpy（生成器烘进 xacro；launch 无冻结常数）',
             '  · 视觉 mesh：robot11_visual=', LaunchConfiguration('robot11_visual'),
             '（decimated = **专用视觉 LOD** meshes/decimated/*.stl：整车 2,821,320 → 163,995 面、'
             '141.07 → 8.20 MB，逐 mesh 的包围盒差/表面误差/剪影 IoU 量化在 '
             'inventory/visual_decimation.json；full = 上游原始 STL。两者只差 `<visual>` 的 '
             'mesh 文件名，`<collision>`/`<inertial>` 逐字节相同 ⇒ 物理/感知/契约不变）',
             # ★ Phase 4 更正：上一轮这里写的是"linefit 参数**没有**跟着切" —— 那是**错的**
             #   （Phase 3 已经用 _RobotSlotFile 的 slot_map 切了），横幅在骗人。
             #   现在改为**运行时从真正递给节点的那份 YAML 里读出生效值**，不可能再分叉。
             '  · linefit 参数**已跟着槽位切**（生效值由 launch 运行时读该文件打印）：',
             _YamlKeysReadout(segmentation_params,
                              ('sensor_height', 'gravity_aligned_frame',
                               'input_topic', 'ground_output_topic')),
             '  · 自击掩膜（只作用于判据/限速，不动点云与 /segmentation/* 标签）：',
             _SelfMaskReadout(self_mask_params),
             '  · lio_tf_adapter：lio:=small_point_lio/cartographer/none 时**不启动**该节点',
             '（它由 LIO 自己用 TF 做 odom→base_link 的相似变换）。',
             '  · gravity=', _Gravity(),
             '（tf = odom 保持原始世界、静态边 odom→odom_level 负责重力对齐；',
             'base = 高度语义在 base_link、局部障碍层强制逐点；lio = E1 hybrid 把 odom 摆正；',
             'raw = off 档复现半盲。语义/实测见契约 §4.14 + measurements §33）',
             _MountReadout()]))
    ld.add_action(declare_mode_cmd)
    ld.add_action(declare_localization_cmd)
    ld.add_action(declare_global_relocalizer_cmd)
    ld.add_action(declare_LIO_cmd)
    ld.add_action(declare_nav_cmd)
    ld.add_action(declare_planner_cmd)
    ld.add_action(declare_mapper_cmd)
    ld.add_action(declare_slam_min_travel_distance_cmd)
    ld.add_action(declare_slam_min_travel_heading_cmd)
    ld.add_action(declare_ground_cmd)
    # ★ 2026-10-27（契约 §4.15）：`_check_robot11_mount_combination` 已随 `robot11_mount` 删除
    #   （它检查的 "sensor ⇔ ground:=linefit" 前提已不存在：sensor 语义现在是唯一且无覆盖文件）。
    ld.add_action(declare_global_obstacle_cmd)
    ld.add_action(declare_use_world_vel_to_body_cmd)
    ld.add_action(declare_use_zlio_tf_adapter_cmd)
    ld.add_action(declare_tf_stamp_ahead_cmd)
    ld.add_action(declare_local_obstacle_cmd)
    # ★★ 2026-10-21（契约 §4.14）：`gravity` 的组合检查 + t=0 收据。
    #   · 6 个旧参数（硬报错别名）在这里**统一**校验：传非默认值 ⇒ t=0 停，消息指向 gravity；
    #   · gravity:=lio 只对 lio:=small_point_lio（有效档解析时抛）；
    #   · gravity:=base 的局部障碍层强制逐点（显式 scan ⇒ 停；默认/混合档 ⇒ 强制 + WARN）；
    #   · gravity:=tf + localization:='' 的既有告警（§4.11）。
    #   位置：必须在 declare_LIO_cmd / declare_local_obstacle_cmd / 6 个别名声明**之后**
    #   （launch 的 DeclareLaunchArgument 按顺序生效），且在所有节点之前（t=0）。
    ld.add_action(OpaqueFunction(function=_check_gravity_contract))
    # ★ 2026-10-20：局部 2D scan 高度带下界（默认 −0.05；回滚 scan_band_min:=0.0，见 §26）
    ld.add_action(declare_scan_band_min_cmd)
    # ★ 2026-10-21：高度带静默过滤守卫（opt-in；默认 False ⇒ 不起节点，见 §17）
    ld.add_action(declare_band_guard_cmd)
    # ★ 2026-10-06：「续建 + 场地隔离」相关（默认值下现有行为不变，详见各自的 description）
    ld.add_action(declare_map_name_cmd)
    ld.add_action(declare_map_yaml_cmd)
    ld.add_action(declare_map_autocontinue_cmd)
    ld.add_action(declare_map_start_pose_cmd)
    ld.add_action(declare_map_allow_world_mismatch_cmd)
    ld.add_action(declare_cloud_accumulator_cmd)
    ld.add_action(declare_cloud_accumulator_target_frame_cmd)
    ld.add_action(declare_map_resume_check_cmd)
    ld.add_action(declare_map_resume_check_delay_cmd)
    ld.add_action(declare_map_resume_check_strict_cmd)
    ld.add_action(declare_map_resume_check_pos_tol_cmd)
    ld.add_action(declare_map_resume_check_yaw_tol_deg_cmd)
    ld.add_action(declare_map_session_announce_cmd)
    # mode/地图校验（★ 必须放在所有 DeclareLaunchArgument 之后：它会读 map_yaml）
    ld.add_action(OpaqueFunction(function=_check_mode_contract))

    # ★ 2026-10-08：`model://` 本地解析根（= `robot:=robot11` 不再需要手工前缀 GAZEBO_MODEL_PATH）。
    #   ⚠️ **必须在 `start_rm_simulation` 之前**：它内部的 gzserver/gzclient launch 在**执行时**
    #   读 launch 进程的 `os.environ['GAZEBO_MODEL_PATH']`；本 Action 通过 `AppendEnvironmentVariable`
    #   改的正是这个 `os.environ`（launch 的 `context.environment` 就是 `os.environ`）。
    #   顺序反了 ⇒ mesh 解析根晚一步，gzclient 照样会回落到在线模型库并卡住（本 Task 的回归点）。
    # ★ 2026-10-28（契约 §4.16）：global_relocalizer 槽（默认 none ⇒ condition 假，节点集不变）。
    #   放在 `start_rm_simulation` **之前**：选 scan_context 但 DB 缺失时，`_WorldScDbFile.perform()`
    #   在起 Gazebo 之前就抛错（fail fast，不留半个仿真）；正常档它在 t=0 起，自己等 TF/点云。
    ld.add_action(sc_relocalizer_node)
    ld.add_action(sc_level_frame_receipt)
    ld.add_action(sim_world)
    ld.add_action(start_lio_sam)
    ld.add_action(bringup_imu_complementary_filter_node)
    # 地面分割槽位：两个节点都进 LaunchDescription，但各自的 condition 保证**只有一个**真的被启动
    #（⇒ /segmentation/obstacle 与 /segmentation/ground 恒定只有一个发布者）。
    # 先有水平点云（/livox/lidar），再做分割/降采样
    ld.add_action(bringup_livox_cloud_extrinsic_node)
    ld.add_action(bringup_linefit_ground_segmentation_node)
    # ★ 2026-10-21（§4.14）：gravity:=base 的 linefit（gravity_aligned_frame=base_link）；与上面互斥
    ld.add_action(bringup_linefit_ground_segmentation_node_base)
    ld.add_action(bringup_patchwork_ground_segmentation_node)
    ld.add_action(bringup_cloud_crop_node)
    ld.add_action(bringup_pointcloud_to_laserscan_node)
    ld.add_action(bringup_LIO_group)
    
    # T1：ICP 模式的帧桥（由条件控制，仅 nav+icp+LIO 时生效）
    ld.add_action(tf_bridge_node)
    ld.add_action(tf_bridge_node2)
    # lio:=small_point_lio 的回退帧桥（仅 nav + localization:='' + 该槽位时生效）
    ld.add_action(tf_bridge_spl_map_to_odom_node)
    
    # 启动时序：Gazebo 生成机器人 + LIO 初始化需要几秒，
    # 定位链延后 4s、Nav2 延后 10s，避免 costmap/amcl 在 odom/map 尚未出现时激活失败
    ld.add_action(TimerAction(period=4.0, actions=[start_localization_group]))
    ld.add_action(bringup_fake_vel_transform_node)
    ld.add_action(declare_use_minco_controller_cmd)
    ld.add_action(map_to_odom_tf)
    ld.add_action(nav_lifecycle_guard_node)
    ld.add_action(zlio_tf_adapter_node)
    ld.add_action(world_vel_to_body_node)
    ld.add_action(vel_diag_node)
    # ★ 2026-10-21（契约 §4.11）：静态边 odom→odom_level 的唯一发布者（默认档才起）。
    #   放在 adapter 之前：静态边先在 /tf_static 上（latched），adapter 第一次 lookup 就能拿到
    #   （adapter 侧也有"查不到就不发 TF + 限速 WARN"的兜底，不依赖这个顺序）。
    ld.add_action(odom_level_tf_node)
    # 两条互斥的适配器（默认模型 / robot:=hzmirm），同一时刻只有一个真的启动
    ld.add_action(lio_tf_adapter_node)
    ld.add_action(lio_tf_adapter_hzmirm_node)
    ld.add_action(lio_tf_adapter_robot11_node)
    # ★ 2026-10-20：lio:=small_point_lio 的适配器（**只在统一输出契约档**启动；与上面三条互斥）
    ld.add_action(lio_tf_adapter_spl_node)
    # ★ 续建/从零的判定与横幅在 **t=0** 就执行（OpaqueFunction 是 Action，`--show-args` 不执行它）；
    #   slam_toolbox 节点本身仍由 OpaqueFunction 内部的 TimerAction 延后 4 s 起 ⇒ 时序与改造前一致。
    ld.add_action(start_mapping)
    ld.add_action(tdt_mask_builder_node)
    ld.add_action(tdt_plan_mask_from_costmap_node)
    ld.add_action(start_cloud_accumulator)
    ld.add_action(TimerAction(period=4.0, actions=[start_cartographer_mapping,
                                                   start_cartographer_as_lio_mapping]))
    ld.add_action(TimerAction(period=10.0, actions=[start_navigation2]))
    # ★ 2026-10-21：band_guard（opt-in；默认 condition 假 ⇒ 该 Action 不执行、节点集不变）
    ld.add_action(band_guard_node)
    # 纯建图模式的 RViz（nav2 未启动时 nav_rviz 仍要能出图）
    ld.add_action(mapping_rviz_node)

    return ld

