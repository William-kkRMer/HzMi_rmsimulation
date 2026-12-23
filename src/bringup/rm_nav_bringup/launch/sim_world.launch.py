#!/usr/bin/env python3
"""sim_world.launch.py —— Gazebo 世界 + 机器人（从 bringup_sim.launch.py 拆出，2026-12-23）。

负责：起 rm_simulation.launch.py（classic）或 gz_sim.launch.py（gz）、robot_description、
spawn 高度、`GAZEBO_MODEL_PATH` 本地模型根。**不含**感知/LIO/定位/nav2。

所有 launch 参数由调用方（bringup_sim.launch.py）声明并传入；本文件也自带同值默认，
可单独 `ros2 launch rm_nav_bringup sim_world.launch.py world:=RMUC2027` 使用。
"""
import os
import sys
import yaml

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.conditions import LaunchConfigurationEquals
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration

_support_dir = os.path.dirname(os.path.abspath(__file__))
if _support_dir not in sys.path:
    sys.path.insert(0, _support_dir)
from launch_support import (  # noqa: E402
    _PackageShareFile,
    _RobotXacroCommand,
    _SpawnZForRobot,
    _gazebo_model_path_setup,
)


def generate_launch_description():
    args = {
        'world': 'RMUL2026',
        'use_sim_time': 'True',
        'robot': '',
        'robot11_visual': 'decimated',
        'lidar_tilt_rpy': '',
        'sim_backend': 'classic',
        'gui': 'True',
        'gazebo_offline': 'False',
    }
    decls = [DeclareLaunchArgument(k, default_value=v) for k, v in args.items()]

    world = LaunchConfiguration('world')
    use_sim_time = LaunchConfiguration('use_sim_time')
    gui = LaunchConfiguration('gui')
    gazebo_offline = LaunchConfiguration('gazebo_offline')
    hzmi_rm_simulation_launch_dir = os.path.join(get_package_share_directory('hzmi_rm_simulation'), 'launch')

    ################################ robot_description parameters start ###############################
    # 平台外参（base_link↔livox）随仿真平台包 hzmi_rm_simulation 存放（规则③）
    launch_params = yaml.safe_load(open(os.path.join(
    get_package_share_directory('hzmi_rm_simulation'), 'config', 'measurement_params_sim.yaml')))
    # ★ 2026-10-07：robot:=<模型> 槽位（**opt-in**）。
    #   robot 留空（默认）= 默认模型 `sentry_robot_sim_rigid.xacro`（2026-10-20 起；它是
    #                       `sentry_robot_sim.xacro` 的**单刚体底盘生成物** —— 差别只有
    #                       轮关节 continuous→fixed 与轮子对地摩擦，几何逐条相等，
    #                       由 tools/scripts/regress/default_make_sim_xacro.py 自证）；
    #   robot:=hzmirm     = 用户给的哨兵 URDF（urdf/sentry_robot_hzmirm_sim.xacro = 其运动学逐字
    #                       保留 + 我们补的 inertial/IMU/雷达/底盘，见该文件头与 docs/robot_models.md）。
    #   惰性：路径/命令都在 Substitution.perform() 里才求值 ⇒ 不选这个槽位零成本，
    #   选错值时的可操作报错也只在真正执行时抛（与 _PackageShareFile 同一套设计原则）。
    robot_description = Command([_RobotXacroCommand(
        os.path.join(get_package_share_directory('rm_nav_bringup'), 'urdf'),
        launch_params['base_link2livox_frame']['xyz'],
        launch_params['base_link2livox_frame']['rpy'])])
    ################################# robot_description parameters end ################################

    # Specify the actions
    start_rm_simulation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(hzmi_rm_simulation_launch_dir, 'rm_simulation.launch.py')),
        launch_arguments={
            'use_sim_time': use_sim_time,
            'world': world,
            'robot_description': robot_description,
            # ★ 2026-10-21（契约 §4.13.5）：出生高度 = 该模型落定时的 base_link 高度 + 1 mm
            #   （robot11 0.103499 / hzmirm 0.001 / 默认 0.061；只有 floor z=0 的 RMUC2026/RMUL2026
            #   才传，别处返回 '' = 用 world 配置的 z，逐字节回到改造前）。动机见 `_SpawnZForRobot`。
            'spawn_z': _SpawnZForRobot(),
            # ★ 2026-09-24：nav2 不共用组合容器（use_composition=False）。
            #   当时的假设：两张 costmap 同处一个 component_container_mt 会互相拖死（摄入静默冻死）。
            #   ⚠️ **该假设已被后续实测否定**：拆成独立进程后同样复现；真因是 livox 插件的 sensor 回调被
            #   CustomMsg 的 RELIABLE 背压锁死 ⇒ /livox/lidar 与 /livox/lidar/pointcloud 同时停发 ⇒ 没有 /odom
            #   ⇒ TF 里不存在 odom 帧 ⇒ costmap 的 getRobotPose() 取到的「最新公共时刻」被钉死在启动那一刻
            #   （published_footprint 恒为 644.682，而它自己的 costmap_raw 戳是新鲜的）⇒ planner/controller 拿过期 TF
            #   ⇒ 撞上上游 nav2 `isGoalReached()` 丢弃 transformPose 返回值那个 bug ⇒ 目标被当成 (0,0,0) ⇒ 假"到达"、车不动。
            #   真因与修法见 docs/debug_fastlio_cartographer.md §9.2 候选④（CustomMsg/订阅 QoS 已于 2026-09-24 修复）。
            #   本行保留 False 属「故障隔离」的保守选择，代价是多几个进程；想省进程可删掉本行，但需重跑验收。
            'use_composition': 'False',
            # ★ 2026-10-07：Gazebo GUI / 在线模型库开关（默认值 = 改造前行为）
            'gui': gui,
            'gazebo_offline': gazebo_offline,
            'rviz': 'False'}.items(),
        # ★ 2026-10-18：sim_backend 的门。默认 classic ⇒ 条件恒真 ⇒ 这个 IncludeLaunch-
        #   Description 的参数/命令行/时序与改造前逐字节相同（证据：
        #   `tools/scripts/gzsim/launch_increment_diff.py` 对比 HEAD 前后 --show-args 与
        #   整棵 Action 树的转储）。选 gz 时它整块不执行，由下面的 start_gz_simulation 接手。
        condition=LaunchConfigurationEquals('sim_backend', 'classic'),
    )

    # ★ 2026-10-18：`sim_backend:=gz` 的仿真世界入口（**只在 gz 档执行**）。
    #   它只负责"把世界起起来 + /clock + TF"，本文件后面的感知/LIO/nav2 节点全部原样复用。
    start_gz_simulation = IncludeLaunchDescription(
        # 用 _PackageShareFile 做**惰性**路径解析：没装 rm_livox_gz_sim 时，只要不选
        # sim_backend:=gz，这个路径就永远不会被 perform ⇒ 默认路径零影响（--show-args 也是）。
        PythonLaunchDescriptionSource(
            [_PackageShareFile('rm_livox_gz_sim', 'launch', 'gz_sim.launch.py')]),
        launch_arguments={
            'world': world,
            'robot': LaunchConfiguration('robot'),
            'robot_description': robot_description,
            # ★ 2026-10-27（契约 §4.15）：不再传 `robot11_mount` —— 本 launch 已没有这个参数，
            #   gz_sim.launch.py 的**同名声明也已删除**（安装方式固定 = xacro 默认 `sensor`）
            #   ⇒ 启动参数与删除前传 `sensor` 逐字节相同（gz 生成物 md5 见 measurements §38.2e）。
            'gui': gui,
            'use_sim_time': use_sim_time,
            # ★ 2026-11-04：雷达安装倾角同时喂给 gz 生成器（SDF 里传感器 link 的 rpy）
            'tilt_rpy': LaunchConfiguration('lidar_tilt_rpy'),
        }.items(),
        condition=LaunchConfigurationEquals('sim_backend', 'gz'),
    )


    ld = LaunchDescription([*decls,
                            OpaqueFunction(function=_gazebo_model_path_setup),
                            start_rm_simulation,
                            start_gz_simulation])
    return ld
