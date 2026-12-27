#!/usr/bin/env python3
"""localization.launch.py —— LIO / 重定位槽位 / TF 桥（从 bringup_sim.launch.py 拆出，2026-12-23）。

包含 scan_context 重定位、LIO-SAM、FAST_LIO/POINT_LIO/small_point_lio、amcl/beluga/
slam_toolbox/icp/gicp/small_gicp/cartographer 重定位，以及 LIO/ICP 的 odom→base_link、
map→odom TF 桥与静态边。不含 nav2、感知、建图后端。
"""
import os
import sys

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, GroupAction, IncludeLaunchDescription,
                            LogInfo, TimerAction)
from launch.conditions import IfCondition, LaunchConfigurationEquals
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node

_support_dir = os.path.dirname(os.path.abspath(__file__))
if _support_dir not in sys.path:
    sys.path.insert(0, _support_dir)
from launch_support import (  # noqa: E402
    _declare_default_args,
    _GravityAlignEffectiveMode,
    _GravityAlignH,
    _GravityAlignRpy,
    _LIO_EXTRINSIC_KEYS,
    _LevelFrame,
    _LevelTfParam,
    _LioAdapterExtrinsic,
    _LioAdapterRobot11,
    _LocalFrame,
    _MountExtrinsic,
    _PackageShareFile,
    _SCAN_BAND_MIN_DEFAULT,
    _WorldScDbFile,
    _gravity_align_h,
    _level_frame,
    _lio_extrinsic_check_params,
    _lio_extrinsic_params,
    _lio_param_files,
    _localization_param_files,
    _nav2_param_subs,
    _slam_toolbox_dirs,
)


def generate_launch_description():
    args = {
        'use_sim_time': 'True',
        'mode': '',
        'localization': '',
        'lio': 'fastlio',
        'global_relocalizer': 'none',
        'nav': 'rpp',
        'planner': 'navfn',
        'global_obstacle': 'stvl',
        'robot': '',
        'world': 'RMUL2026',
        'map_name': '',
        'gravity': 'tf',
        'local_frame': '',
        'local_obstacle': 'scan',
        'scan_band_min': _SCAN_BAND_MIN_DEFAULT,
        'level_frame': 'odom_level',
        'gravity_align_mode': 'auto',
        'gravity_align_z_origin': 'ground',
        'lio_init_settle_s': '1.0',
        'lio_init_map_extrinsic': 'True',
        'z_origin_source': 'urdf',
        'lio_rviz': 'False',
        'lio_sam': 'False',
        'lio_sam_start_delay': '6.0',
        'lio_sam_rviz': 'False',
        'use_zlio_tf_adapter': 'false',
        'tf_stamp_ahead': '0.04',
    }
    rm_nav_bringup_dir = get_package_share_directory('rm_nav_bringup')
    args['map_yaml'] = PathJoinSubstitution([
        rm_nav_bringup_dir, 'map',
        PythonExpression(["('" , LaunchConfiguration('map_name'), "' or '",
                          LaunchConfiguration('world'), "') + '.yaml'"])])
    decls = [_declare_default_args(args)]
    navigation2_launch_dir = os.path.join(get_package_share_directory('rm_navigation'), 'launch')
    use_sim_time = LaunchConfiguration('use_sim_time')
    use_lio_rviz = LaunchConfiguration('lio_rviz')
    world = LaunchConfiguration('world')
    (nav2_map_dir, empty_map_dir, nav2_params_dir, nav2_params_file_dir,
     nav2_base_params_for_slot, nav2_params_launch_args) = _nav2_param_subs(rm_nav_bringup_dir)
    (fastlio_mid360_params, fastlio_rviz_cfg_dir, pointlio_mid360_params,
     pointlio_rviz_cfg_dir, small_point_lio_params,
     small_point_lio_rviz_cfg_dir) = _lio_param_files(rm_nav_bringup_dir)
    (slam_toolbox_map_dir, slam_toolbox_localization_file_dir,
     slam_toolbox_mapping_file_dir) = _slam_toolbox_dirs(rm_nav_bringup_dir)
    (beluga_params_file_dir, amcl_init_x, amcl_init_y, carto_pbstream_dir,
     icp_pcd_dir, fastlio_pcd_out, icp_registration_params_dir,
     gicp_registration_params_dir, sc_relocalizer_params) = _localization_param_files(
        rm_nav_bringup_dir, nav2_params_dir)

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

    start_lio_sam = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            [_PackageShareFile('lio_sam', 'launch', 'sim.launch.py')]),
        launch_arguments={
            'start_delay': LaunchConfiguration('lio_sam_start_delay'),
            'rviz': LaunchConfiguration('lio_sam_rviz'),
        }.items(),
        condition=IfCondition(LaunchConfiguration('lio_sam')),
    )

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
                # 参数含义见 src/rm_localization/rm_localization/small_point_lio/src/small_point_lio_node.cpp 的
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
    return LaunchDescription([*decls,
                              sc_relocalizer_node,
                              sc_level_frame_receipt,
                              start_lio_sam,
                              bringup_LIO_group,
                              tf_bridge_node,
                              tf_bridge_node2,
                              tf_bridge_spl_map_to_odom_node,
                              TimerAction(period=4.0, actions=[start_localization_group]),
                              map_to_odom_tf,
                              zlio_tf_adapter_node,
                              odom_level_tf_node,
                              lio_tf_adapter_node,
                              lio_tf_adapter_hzmirm_node,
                              lio_tf_adapter_robot11_node,
                              lio_tf_adapter_spl_node])
