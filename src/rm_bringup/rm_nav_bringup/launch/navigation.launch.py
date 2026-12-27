#!/usr/bin/env python3
"""navigation.launch.py —— nav2 栈 + 规划/控制相关节点（从 bringup_sim.launch.py 拆出，2026-12-23）。

包含 nav2 栈的 include、T-DT 的 /plan_mask 生产者、fake base_link TF、速度桥/诊断、
nav lifecycle 兜底与 band guard。不含感知、LIO/定位、建图。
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
    _EffectiveLocalObstacle,
    _SCAN_BAND_MIN_DEFAULT,
    _SlotSpinSpeedDefault,
    _declare_default_args,
    _nav2_param_subs,
)


def generate_launch_description():
    args = {
        'use_sim_time': 'True',
        'mode': '',
        'planner': 'navfn',
        'nav': 'rpp',
        'global_obstacle': 'stvl',
        'local_obstacle': 'scan',
        'scan_band_min': _SCAN_BAND_MIN_DEFAULT,
        'robot': '',
        'gravity': 'tf',
        'local_frame': '',
        'world': 'RMUL2026',
        'map_name': '',
        'mask_input_topic': '/localization/lio_world_cloud',
        'mask_z_min': '0.30',
        'mask_impl': 'costmap',
        'mask_z_max': '0.65',
        'band_guard': 'False',
        'spin_speed': _SlotSpinSpeedDefault(),
        'nav_rviz': 'True',
        'use_minco_controller': 'true',
        'use_world_vel_to_body': 'false',
        'tf_stamp_ahead': '0.04',
    }
    rm_nav_bringup_dir = get_package_share_directory('rm_nav_bringup')
    args['map_yaml'] = PathJoinSubstitution([
        rm_nav_bringup_dir, 'map',
        PythonExpression(["('", LaunchConfiguration('map_name'), "' or '",
                          LaunchConfiguration('world'), "') + '.yaml'"])])
    decls = [_declare_default_args(args)]

    navigation2_launch_dir = os.path.join(get_package_share_directory('rm_navigation'), 'launch')
    use_sim_time = LaunchConfiguration('use_sim_time')
    use_nav_rviz = LaunchConfiguration('nav_rviz')
    use_minco_controller = LaunchConfiguration('use_minco_controller')
    spin_speed = LaunchConfiguration('spin_speed')
    (nav2_map_dir, empty_map_dir, nav2_params_dir, nav2_params_file_dir,
     nav2_base_params_for_slot, nav2_params_launch_args) = _nav2_param_subs(rm_nav_bringup_dir)
    mode_nav = ["'", LaunchConfiguration('mode'), "' == 'nav'"]
    mode_slam_nav = ["'", LaunchConfiguration('mode'), "' == 'slam_nav'"]
    nav_stack_condition = IfCondition(PythonExpression(
        ['('] + mode_nav + [' or '] + mode_slam_nav + [')']))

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
    return LaunchDescription([*decls,
                              band_guard_node,
                              tdt_mask_builder_node,
                              tdt_plan_mask_from_costmap_node,
                              bringup_fake_vel_transform_node,
                              nav_lifecycle_guard_node,
                              world_vel_to_body_node,
                              vel_diag_node,
                              TimerAction(period=10.0, actions=[start_navigation2])])
