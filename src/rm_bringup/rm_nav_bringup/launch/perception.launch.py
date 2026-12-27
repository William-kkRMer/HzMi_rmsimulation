#!/usr/bin/env python3
"""perception.launch.py —— 感知链路（从 bringup_sim.launch.py 拆出，2026-12-23）。

IMU 互补滤波、雷达外参、linefit/patchwork 地面分割、cloud_crop、pointcloud_to_laserscan。
不含 T-DT 的 /plan_mask 节点（仍在 bringup_sim）、LIO、定位、nav2。
"""
import os
import sys

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition, LaunchConfigurationEquals
from launch.substitutions import LaunchConfiguration, PythonExpression

from launch_ros.actions import Node

_support_dir = os.path.dirname(os.path.abspath(__file__))
if _support_dir not in sys.path:
    sys.path.insert(0, _support_dir)
from launch_support import (  # noqa: E402
    _Gravity,
    _PackageShareFile,
    _P2lFrame,
    _RobotSlotFile,
    _perception_param_subs,
)


def generate_launch_description():
    args = {
        'use_sim_time': 'True',
        'robot': '',
        'world': 'RMUL2026',
        'ground': 'linefit',
        'gravity': 'tf',
        'local_frame': '',
        'local_obstacle': 'scan',
        'mode': '',
        'lio': 'fastlio',
    }
    decls = [DeclareLaunchArgument(k, default_value=v) for k, v in args.items()]

    use_sim_time = LaunchConfiguration('use_sim_time')
    rm_nav_bringup_dir = get_package_share_directory('rm_nav_bringup')
    (segmentation_params, traversability_params_list,
     self_mask_params, near_ground_params) = _perception_param_subs(rm_nav_bringup_dir)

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


    return LaunchDescription([*decls,
                              bringup_imu_complementary_filter_node,
                              bringup_livox_cloud_extrinsic_node,
                              bringup_linefit_ground_segmentation_node,
                              bringup_linefit_ground_segmentation_node_base,
                              bringup_patchwork_ground_segmentation_node,
                              bringup_cloud_crop_node,
                              bringup_pointcloud_to_laserscan_node])
