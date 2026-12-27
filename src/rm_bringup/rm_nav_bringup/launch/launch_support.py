"""launch_support —— `bringup_sim.launch.py` 的纯 Python 助手/校验（2026-12-23 拆出）。

原来这 ~2400 行（URDF/mount 解析、槽位表、gravity/level 校验、map guard、读回替换……）
和 launch 动作挤在同一个 5.2k 行文件里。这里只留**没有 Node/Include 动作**的函数/类/常量，
`bringup_sim.launch.py` 只负责声明参数、把动作串起来。

⚠️ 时机约定（原文件头部同样的话）：所有 `get_package_share_directory(...)` 的调用
都必须留在**惰性替换/`OpaqueFunction` 里**，不能在模块导入期执行（见下方 §get_package_share_directory 陷阱）。
"""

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


# =============================================================================
# get_package_share_directory() 的「描述构建期」陷阱（2026-10-05 实测踩到后修复）
# -----------------------------------------------------------------------------
# ❌ 老写法（本文件里三个新槽位原来都这么写）：
#       params = os.path.join(get_package_share_directory('pkg'), 'config', 'x.yaml')
#    这一行在 generate_launch_description() 里 = **描述构建期无条件执行**。
#    于是只要本机没装 'pkg'（没构建过，或构建完**没有重新 source install/setup.bash**），
#    **任何** ros2 launch 组合都会在「解析 launch 文件」这一步直接炸掉 —— 哪怕你选的是
#    `lio:=fastlio localization:=amcl`，跟那个槽位毫无关系：
#        ament_index_python.packages.PackageNotFoundError: "package 'small_point_lio' not found, searching: [...]"
#        launch.invalid_launch_file_error.InvalidLaunchFileError: Caught multiple exceptions ...
#    （`ros2 launch ... --show-args` 同样炸 —— 它也必须先构建 LaunchDescription。）
#    ⚠️ 用户 2026-10-05 就是被这条挡住的：新包还没编进 install/，整个 bringup 一个都起不来。
#
# ✅ 现在：把「查包」推迟到 **真正要用这个路径的那一刻**（= 对应节点被启动时）。
#    `_PackageShareFile` 是一个 launch Substitution，只有 Node.execute() 才会 perform：
#      · 没选该槽位 ⇒ 永不 perform ⇒ 该包不存在也**完全无影响**（--show-args 同理）；
#      · 选了但包/文件不在 ⇒ 抛一条**可操作**的 RuntimeError；launch 会把它打成
#          [ERROR] [launch]: Caught exception in launch (see debug for traceback): <这条消息>
#        （**不是** Python traceback，launch 正常收尾、退出码 1），消息里直接给出
#        `colcon build --symlink-install --packages-select <包名>` 与可替代的槽位值。
#    覆盖的槽位：lio:=small_point_lio、localization:=icp、localization:=gicp | small_gicp
#    （后两者共用 gicp_registration 包）。另外核对了任务点名的两处：
#      · beluga —— 没有任何 get_package_share_directory 调用，只是 IncludeLaunchDescription
#        （在 IfCondition 里 ⇒ 本来就惰性）；参数文件是 rm_navigation 包内的兄弟 YAML。✔ 无需改
#      · small_gicp —— 只是一个字符串 backend 值（库 vendored 在 gicp_registration 内）。✔ 无需改
#    ⚠️ 仍未改的老槽位（fast_lio / point_lio / slam_toolbox / 那批常开节点）**仍是构建期查包**：
#       它们属「基础安装集」，且多处路径要被 os.path.join / PathJoinSubstitution 在构建期拼接，
#       改动面更大 ⇒ 本次不动，登记为已知项（见 docs/lio_slots.md §4 的说明）。
# =============================================================================

# 槽位被选中但包不在时的「替代槽位值」（只进报错消息，不影响任何逻辑）
_SLOT_ALTERNATIVES = {
    'small_point_lio': 'lio:=fastlio（默认值）或 lio:=pointlio',
    'icp_registration': 'localization:=amcl（默认 2D 栅格图路线）或 localization:=gicp',
    'gicp_registration': 'localization:=amcl（默认 2D 栅格图路线）或 localization:=icp',
    'patchwork_ground_segmentation': 'ground:=linefit（默认值，现有已验证路径）',
    'rm_ground_traversability': '无替代槽位：它是两个地面分割节点的**编译期依赖**（header-only 判据库），'
                                '不构建它两个节点都编不过 —— 见 docs/ground_segmentation_slots.md §10',
    'scan_context_relocalizer': 'global_relocalizer:=none（默认，当前行为）或先建 DB：'
                                'ros2 run scan_context_relocalizer build_sc_db -- --bag <建图 bag/raw> '
                                '--world <world> --out <PCD/<world>_sc_db.npz>',
}


class _PackageShareFile(Substitution):
    """惰性解析「某个包 share 目录下的文件」；缺包/缺文件时给出可操作的报错。

    为什么不用 get_package_share_directory() 直接在构建期拼路径：见上方那段说明。
    它的 perform() 只在「用到这个路径的节点真的被执行」时才会跑 ⇒ 不选这个槽位就零成本。
    """

    def __init__(self, package_name, *relative_path, alternatives=''):
        super().__init__()
        self.__package_name = package_name
        self.__relative_path = relative_path
        self.__alternatives = alternatives or _SLOT_ALTERNATIVES.get(package_name, '')

    def perform(self, context):
        try:
            share_dir = get_package_share_directory(self.__package_name)
        except PackageNotFoundError:
            raise RuntimeError(self.__message(
                '当前 AMENT_PREFIX_PATH 里找不到这个包'
                '（= 没构建过，或构建之后没有重新 source install/setup.bash）'))
        path = os.path.join(share_dir, *self.__relative_path)
        if not os.path.isfile(path):
            raise RuntimeError(self.__message(
                '包在，但里面的文件不在（多半是"加了这个文件之后没重新构建这个包"）：缺失 %s' % path))
        return path

    def __message(self, why):
        alt = ''
        if self.__alternatives:
            alt = '\n  · 或者换一个槽位值：%s' % self.__alternatives
        return (
            "[launch] 缺少本次 launch 需要的 ROS 包 '%(pkg)s'：%(why)s\n"
            '  本次命令**选中了需要这个包的槽位** ⇒ 二选一：\n'
            '  · 构建它并重新 source（推荐）：\n'
            '      cd <你的工作空间> && source /opt/ros/humble/setup.bash\n'
            '      colcon build --symlink-install --packages-select %(pkg)s\n'
            '      source install/setup.bash%(alt)s\n'
            '  （本文件里每个槽位需要的包都是**单独惰性解析**的：缺一个包不会再连带挡住别的组合，'
            '`--show-args` 也不再受影响。）'
            % {'pkg': self.__package_name, 'why': why, 'alt': alt})

    def describe(self):
        return '%s(package=%s, path=%s)' % (
            type(self).__name__, self.__package_name, os.path.join(*self.__relative_path))


# =============================================================================
# global_relocalizer 槽位（2026-10-28）—— 全局重定位器（可选；默认关）
# -----------------------------------------------------------------------------
# 语义（契约 §4.16 / I3 / I4）：
#   · `none`（默认）= **当前行为逐字节不变**：不声明节点、不引入任何话题；
#   · `scan_context` = 起 scan_context_relocalizer：一帧激光 → SC keyframe DB → 闸门通过后
#     发 `/initialpose`（map 系粗位姿）+ `~/health`；**绝不发 TF**（map→odom 仍归 local tracker）。
#   · 与 `localization` **正交**：`localization:=gicp|small_gicp|icp|amcl|beluga|…` 都消费
#     `/initialpose`；槽位只决定"要不要有人替操作员点 2D Pose Estimate"。
#
# DB 路径 = `<rm_nav_bringup>/PCD/<world>_sc_db.npz`。**缺文件 = 响亮失败**：
#   `_WorldScDbFile` 在 Node.execute() 时才求值（--show-args / 不选该槽位 ⇒ 零成本），
#   报错里直接给建库命令 —— 与文件顶部 `_PackageShareFile` 的原则一致。
# =============================================================================
class _WorldScDbFile(Substitution):
    """按 `world` 惰性解析 `PCD/<world>_sc_db.npz`；缺文件时给出可操作的建库命令。"""

    def perform(self, context):
        world = (context.launch_configurations.get('world') or '').strip()
        if not world:
            raise RuntimeError('[launch] global_relocalizer:=scan_context 需要 world:=<name>（不能为空）')
        share = get_package_share_directory('rm_nav_bringup')
        path = os.path.join(share, 'PCD', '%s_sc_db.npz' % world)
        if not os.path.isfile(path):
            raise RuntimeError(
                "[launch] global_relocalizer:=scan_context 缺少 Scan Context DB：\n"
                "  期望：%(path)s\n"
                "  本次命令**显式选了** scan_context 槽 ⇒ 先离线建库（用该 world 的建图跑 bag）：\n"
                "    source /opt/ros/humble/setup.bash && source install/setup.bash\n"
                "    ros2 run scan_context_relocalizer build_sc_db -- \\\n"
                "      --bag <mapping run bag/raw> --world %(world)s \\\n"
                "      --pcd <rm_nav_bringup>/PCD/%(world)s.pcd \\\n"
                "      --out <workspace>/src/rm_bringup/rm_nav_bringup/PCD/%(world)s_sc_db.npz\n"
                "    colcon build --symlink-install --packages-select rm_nav_bringup\n"
                "  （格式/命令/诚实边界见 docs/frame_contract_v3.md §4.16）\n"
                "  · 或者回退到默认：global_relocalizer:=none"
                % {'path': path, 'world': world})
        return path

    def describe(self):
        return '%s(world→PCD/<world>_sc_db.npz)' % type(self).__name__


# =============================================================================
# robot:=<模型> 槽位（2026-10-07 新增）——「换机器人模型试一试」的**唯一开关**
# -----------------------------------------------------------------------------
# 为什么要有它：用户给了一份别人的哨兵 URDF（hzmirmvision-master/configs/sentry_robot.urdf，
# 里面雷达装在云台头上），想在本仿真里"试一试"。但那份 URDF 是**纯描述文件**：
# 没有 inertial（Gazebo 会把无惯性的 link 整条丢掉 ⇒ spawn 出来是空模型）、
# 没有 <gazebo>/<sensor>/<plugin>、没有 imu_link ⇒ 直接换上去本栈一个话题都不会有。
# 所以做法是：**新增一个 opt-in 槽位**，默认值仍然是现在的模型（一个字节都不变），
# 只有显式 `robot:=hzmirm` 才切到"他们的运动学 + 我们补的仿真件"。
#
# 设计要点（与文件开头那段 _PackageShareFile 的原则一致）：
#   · 全部惰性：不选这个槽位时，这两个 Substitution 的 perform() 根本不会被调用
#     ⇒ 路径不存在/文件没构建也不会挡住别的组合，`--show-args` 同样不受影响；
#   · 默认路径逐字节不变：robot 留空时 _RobotXacroCommand 返回的命令字符串
#     与改造前 Command([...]) 拼接出来的**完全相同**；
#   · 选错值 → 抛一条可操作的 RuntimeError（列出可用取值），launch 正常收尾退出码 1。
# =============================================================================

#: 可用的 robot 槽位值 → (相对 urdf/ 的文件名, 人话说明)
_ROBOT_SLOTS = {
    # ★ 2026-10-20：默认槽位改为**单刚体底盘**变体（生成物；几何与源文件逐条相等）。
    #   为什么（实测，见 docs/frame_contract_v3_measurements.md §20）：planar_move 把同一个
    #   (v, ω) 写给模型里的**每一个 link**，对多刚体 + 关节树不自洽 ⇒ 原 5 刚体/4 关节版本
    #   纯原地转只执行 **4.3%**（wz=0.8 → 实测 0.034 rad/s）。单刚体 + 轮子对地摩擦 0.02
    #   ⇒ **95.4%**；前进 80.9% → 88.1%（同一台车/世界/命令的台架实测）。
    #   源文件 `sentry_robot_sim.xacro` **一个字节都没改**：它仍是生成器的输入，
    #   也是 `--chassis articulated` 回退档的基准。
    '': ('sentry_robot_sim_rigid.xacro',
         '默认模型（单刚体底盘；几何 = urdf/sentry_robot_sim.xacro 逐条相等，'
         '雷达在 base_link+0.12,0,0.175）'),
    'hzmirm': ('sentry_robot_hzmirm_sim.xacro',
               '用户给的哨兵 URDF（雷达在云台头上 base_link+0,0,0.8；运动学逐字保留）'),
    'robot11': ('sentry_robot_robot11_sim.xacro',
                '用户的哨兵 robot11（SolidWorks 导出：真 mesh + 真 inertial；'
                '雷达在底盘上、斜 30° 下俯、离地 0.2595 m）'),
    'chassis': ('sentry_robot_chassis_sim.xacro',
                '用户的起伏底盘（4 轮、固定轮；真 mesh + 真 inertial；'
                '雷达**平放**在车顶、离地 0.188 m；IMU 平放）'),
}

#: robot:=robot11 的雷达安装倾角 **不再有 launch 常数**（2026-10-21 收口，契约 §4.12）。
#: 唯一来源 = 上游 URDF 的 `body_to_livox` joint 的 `<origin rpy>` → 生成器
#: `tools/scripts/regress/robot11_make_sim_xacro.py` 把它烘进生成物
#: `urdf/sentry_robot_robot11_sim.xacro` 的 `<xacro:arg name="livox_tilt_rpy" default="..."/>`
#: （以及插件 `<tilt_rpy>` / `imu_joint` 的 rpy/xyz）。本 launch 只从**这次真要 spawn 的
#: xacro** 里读回它（`_robot11_tilt_rpy_from_xacro()`，只服务旧表回退/交叉校验）；
#: 运行期真值仍然由 `_parsed_livox_mount()` 展开关节链得到。要换倾角 ⇒ 改上游 URDF + 重跑
#: 生成器（scratch：`robot11_make_sim_xacro.py --livox-tilt-rpy "r p y"`），**不是**改这里。

#: ★ 2026-10-27（契约 §4.15）：`robot11_mount` 已**删除**（不是"保留成硬报错别名"）。
#:   安装方式只剩**一种**（= 2026-10-21 起 `sensor` 的唯一语义）：`base_link→livox_frame`
#:   rpy=0（与实车 TF 一致、只有平移）、倾角在 `livox_frame→imu_link`（IMU 物理上真的斜）、
#:   插件 `<tilt_rpy>` 把**射线**旋斜并把**点**旋进水平的 `livox_frame`。这套语义已经**烘进
#:   生成物 xacro**（`<xacro:arg name="livox_mount" default="sensor"/>` + 三条常量 property）
#:   ⇒ 本 launch 不再传 `livox_mount`，xacro 取默认值 = **生成物逐字节不变**（measurements §38）。
#:   ⚠️ Humble 对未知的 `name:=value` **静默接受**（§28.4 实测）⇒ 传 `robot11_mount:=...`
#:   会在 t=0 被 `_check_removed_launch_args()` **硬拦下**（不静默忽略、也不静默等价）。


def _rpy_deg_to_R(rpy_rad):
    """固定关节 rpy（弧度，URDF 的 Rz·Ry·Rx 约定）→ 旋转矩阵（行主序 3x3）。"""
    import math as _m
    r, p, y = rpy_rad
    cr, sr = _m.cos(r), _m.sin(r)
    cp, sp = _m.cos(p), _m.sin(p)
    cy, sy = _m.cos(y), _m.sin(y)
    Rx = [[1, 0, 0], [0, cr, -sr], [0, sr, cr]]
    Ry = [[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]]
    Rz = [[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]]
    return [[sum(Rz[i][k] * sum(Ry[k][j] * Rx[j][m] for j in range(3))
                 for k in range(3)) for m in range(3)] for i in range(3)]


_ROBOT11_TILT_CACHE = {}


def _robot11_tilt_rpy_from_xacro():
    """robot11 的安装倾角（弧度字符串）—— 从**生成物** xacro 的 `livox_tilt_rpy` arg 默认值读回。

    这是 2026-10-21 收口后的**唯一** launch 侧来源（契约 §4.12）：倾角从上游 URDF 的
    `body_to_livox.rpy` 出发，由 `tools/scripts/regress/robot11_make_sim_xacro.py` 烘进
    `urdf/sentry_robot_robot11_sim.xacro` 的 `<xacro:arg .../>`，本函数只是把那个默认值读回来。
    **正常路径永远走 `_parsed_livox_mount()`**（展开这次真要 spawn 的 xacro、沿 fixed 关节链
    合成）；这里只给旧表回退/交叉校验（`_adapter_table()` / `_warn_adapter_drift()`）用，
    解析失败时表格也得有一个**独立于解析器**的倾角值，否则"回退"就没有意义。

    读不到 ⇒ 硬报错（不猜、不回退到某个字面值）。
    """
    if _ROBOT11_TILT_CACHE.get('v') is not None:
        return _ROBOT11_TILT_CACHE['v']
    import xml.etree.ElementTree as _et
    path = os.path.join(get_package_share_directory('rm_nav_bringup'), 'urdf',
                        _ROBOT_SLOTS['robot11'][0])
    try:
        doc = _et.parse(path).getroot()
    except Exception as e:                                   # noqa: BLE001
        raise RuntimeError(
            "[launch] 读不了 robot11 的生成物 %s 里的 `livox_tilt_rpy` arg：%s: %s。"
            "该文件由 tools/scripts/regress/robot11_make_sim_xacro.py 生成（倾角从上游 URDF 的 "
            "body_to_livox.rpy 烘进来）⇒ 请重新生成，**不要**在 launch 里手填角度。" % (path, type(e).__name__, e))
    for el in doc.iter('{http://ros.org/wiki/xacro}arg'):
        if el.get('name') == 'livox_tilt_rpy':
            v = (el.get('default') or '').strip()
            if len(v.split()) == 3:
                _ROBOT11_TILT_CACHE['v'] = v
                return v
            raise RuntimeError(
                "[launch] %s 的 `livox_tilt_rpy` 默认值不是 3 个数：%r（生成器坏了？）" % (path, v))
    raise RuntimeError(
        "[launch] %s 里没有 `livox_tilt_rpy` arg ⇒ 安装倾角没有单一来源（生成器/生成物不一致）"
        % path)


def _lio_adapter_robot11():
    """robot:=robot11 的 lio_tf_adapter 补偿量（xyz = base_link 原点在 imu 系下的坐标，rpy = 其姿态）。

    纯几何、无魔法：imu_link 的位姿 = body_to_livox(rpy) ∘ (0,0,-0.05)（imu_joint 是 rpy=0 的
    固定关节 ⇒ **IMU 跟着雷达一起动**，这正是让三份 LIO 配置的 extrinsic_T=[0,0,0.05]
    一个字节都不用改的原因）。T_imu←base_link 就是它的逆。

    ★ 2026-10-21（契约 §4.12 收口）：倾角**不再从 launch 常数读**，而是从生成物 xacro 的
    `livox_tilt_rpy` 默认值读（`_robot11_tilt_rpy_from_xacro()`）—— 那个值的源头是上游 URDF。
    `base_link→livox_frame` 现在 rpy=0、倾角只在 `livox_frame→imu_link`，所以这里**总是**用
    倾角构旋转。★ 2026-10-27（§4.15）：`mount` 参数已删除（安装方式不再是 launch 参数）。
    """
    tilt = [float(v) for v in _robot11_tilt_rpy_from_xacro().split()]
    rpy = tilt
    p_livox = (0.000561701465058485, 0.130915824456595, 0.15702816968305)
    R = _rpy_deg_to_R(rpy)                      # R_body←livox
    # imu 原点在 body 系 = p_livox + R·(0,0,−0.05)；姿态 = R
    off = [R[i][2] * -0.05 for i in range(3)]
    p_imu = [p_livox[i] + off[i] for i in range(3)]
    # T_imu←base_link：xyz = −Rᵀ·p_imu，rpy = R 的逆（= 同一个轴的负角）
    Rt = [[R[j][i] for j in range(3)] for i in range(3)]
    t = [-sum(Rt[i][j] * p_imu[j] for j in range(3)) for i in range(3)]
    rpy_out = [-v for v in rpy]
    return ([round(v, 9) for v in t], [round(v, 9) for v in rpy_out])


# =============================================================================
# URDF 安装参数解析器（2026-10-21）—— 从**这次真要 spawn 的 xacro** 读安装参数
# -----------------------------------------------------------------------------
# `_robot_xacro_args()` 同时喂 `robot_description` 与解析器（同一份参数，不许各写一套）。
# 从 `livox_frame`/`imu_link` 沿 child→parent 合成到 `base_link`（只允许 fixed 关节）：
#   T(base←livox) → gravity_align_rpy（度）+ gravity_align_h 的 livox_z（+地面偏移表）；
#   T(imu←base)   → lio_tf_adapter 的 xyz/rpy（**弧度**，含 livox→imu 的 0.05 m）。
# 缓存 (robot,mount,全部参数,urdf)；解析 vs 旧表差 >0.05° 或 >1 mm ⇒ WARN 但保留解析值；
# 已知模型解析失败 ⇒ WARN + 旧表回退；未知模型 ⇒ 硬报错。
# =============================================================================
import math as _math
import xml.etree.ElementTree as _ET

#: 解析值 vs 旧表的告警阈值（契约口径：0.05° / 1 mm）
_RPY_AXIS_TOL_DEG = 0.05
_XYZ_AXIS_TOL_M = 0.001

#: (robot, mount, xacro 参数, urdf 路径) → 解析结果 dict | None（None = 解析失败、已回退旧表）
_MOUNT_PARSE_CACHE = {}

#: linefit 每个槽位的参数文件（与 generate_launch_description 里 _RobotSlotFile 的 slot_map 同源；
#: 解析器只**读**它做交叉检查，不修改任何参数 —— 默认路径零改动）
_LINEFIT_SLOT_FILES = {
    '': ('config', 'segmentation_sim.yaml'),
    'hzmirm': ('config', 'segmentation_sim_hzmirm.yaml'),
    'robot11': ('config', 'segmentation_sim_robot11.yaml'),
    'chassis': ('config', 'segmentation_sim_chassis.yaml'),
}


class _MountParseError(RuntimeError):
    """URDF/xacro 解析失败（可回退旧表；与"用户参数写错"的 RuntimeError 区分开）。"""


class _MountUnitError(RuntimeError):
    """弧度参数里出现了 |值| > π（= 度/弧度混用的硬错误；不回退、不许静默变成 30 rad）。"""


def _assert_radians(what, values, where):
    """守卫：弧度参数的每个分量必须落在 ±π（+1e-6）内。

    为什么是硬错误（不是 WARN/回退）：`30.0`（度）当弧度进 `setRPY()` 会让
    `odom→base_link` 滚转 −110.7°、scan z −0.552、local costmap 几乎空（2026-10-21 实测踩到）。
    这类泄漏只会来自**单位换算写错**，必须在第一个消费者处停机，而不是"回退旧表"继续跑。
    """
    bad = [v for v in values if abs(v) > _math.pi + 1e-6]
    if bad:
        raise _MountUnitError(
            "[launch] %s 的取值超出 ±π：%s（rad）；where=%s。\n"
            "  这几乎一定是**度/弧度混用**：URDF <origin rpy>、TF、tf2 的 setRPY()/四元数都是"
            "**弧度**；表里的 -30° 必须只在**唯一一处**乘 M_PI/180。\n"
            "  ⇒ 拒绝继续（不会把 30 rad 静默写进 TF）；请检查 _R_to_rpy_rad() 的调用方与所有"
            "带 '°' 的变量。" % (what, values, where))


def _known_robot(context):
    """robot 槽位 → 已登记模型名；未登记 ⇒ 保持原来的硬报错（不回退、不猜）。"""
    robot = (LaunchConfiguration('robot').perform(context) or '').strip()
    if robot not in _ROBOT_SLOTS:
        raise RuntimeError(
            "[launch] 需要从 URDF 推出 `base_link→livox_frame` 的安装参数，但 robot:=%r "
            "这一档本 launch 没有它的安装几何（目前只有 ''|hzmirm|robot11）。"
            "请改用已知模型，或把该模型加进 _ROBOT_SLOTS（**不要**手填一个数兜底）" % robot)
    return robot


def _urdf_path_for_robot(robot):
    """robot 槽位 → 包 share 下的 xacro 绝对路径（与 _RobotSlot 选的是同一个文件）。"""
    return os.path.join(get_package_share_directory('rm_nav_bringup'), 'urdf',
                        _ROBOT_SLOTS[robot][0])


def _xacro_unquote(value):
    """去掉 measurement_params_sim.yaml 里为了让 shlex 不切分而写的**字面双引号**。"""
    v = str(value).strip()
    if len(v) >= 2 and v[0] == '"' and v[-1] == '"':
        return v[1:-1]
    return v


def _platform_livox_origin():
    """默认模型 xacro 的 `xyz`/`rpy` 实参（与 generate_launch_description 读的是**同一份 YAML**）。"""
    path = os.path.join(get_package_share_directory('hzmi_rm_simulation'), 'config',
                        'measurement_params_sim.yaml')
    with open(path, encoding='utf-8') as f:
        d = yaml.safe_load(f)['base_link2livox_frame']
    return _xacro_unquote(d['xyz']), _xacro_unquote(d['rpy'])


def _robot_xacro_args(context, xyz, rpy):
    """**唯一真源**：robot_description 的 xacro 命令行参数列表。

    返回 [(name, value, needs_quote)]，顺序 = 原 command 字符串的顺序。
    `_RobotXacroCommand.perform`（真的 spawn 用）与 `_robot_xacro_mappings`（解析器用）都走这里
    ⇒ "解析的模型"与"spawn 的模型"在参数层面不可能分叉。改这里两边同时变。
    """
    robot = (LaunchConfiguration('robot').perform(context) or '').strip()
    # ★ 2026-10-30：起伏底盘的雷达平放在车顶（xyz=0 0 0.09 / rpy=0 0 0）——覆盖平台 yaml 的
    #   "默认模型"安装几何（0.12,0,0.175），否则 spawn 的模型与解析的模型会分叉。
    if robot == 'chassis':
        xyz, rpy = '0 0 0.09', '0 0 0'
        # ★ 2026-11-04：`lidar_tilt_rpy` 非空时把倾角烘进 URDF 的雷达 origin
        #   （TF 与 gz 侧传感器必须同值，否则点云朝向与外参打架）。
        _tilt = (LaunchConfiguration('lidar_tilt_rpy').perform(context) or '').strip()
        if _tilt:
            rpy = _tilt
    args = [('xyz', _xacro_unquote(xyz), True), ('rpy', _xacro_unquote(rpy), True)]
    # ★ 2026-10-27（契约 §4.15）：`robot:=hzmirm` 的 `turret_yaw_deg` / `turret_pitch_deg`
    #   **已删除** —— 云台是**静态**的（上游 URDF 里两个云台关节都是 fixed，本仓**没有**
    #   gimbal 控制器），这两个参数只改 spawn 时的静态姿态；默认 0/0 ⇒ 不再传，
    #   xacro 用默认 0/0，生成物逐字节不变。要试别的姿态请用 scratch xacro
    #   （见 docs/robot_models.md §3.3）。
    if robot == 'robot11':
        # ★ 2026-10-21（契约 §4.12 收口）：**不再传 `livox_tilt_rpy`** —— 安装倾角的唯一来源是
        #   上游 URDF，生成器把它烘进生成物 xacro 的 `<xacro:arg name="livox_tilt_rpy" .../>`
        #   默认值；这里再传一份就等于第二个所有者（已删除 `_LIVOX_TILT_RPY_ROLL`）。
        #   `livox_raise_m` 同样不再从 launch 传（xacro 默认 0 = 与上游几何逐字相同）。
        # ★ 2026-10-27（契约 §4.15）：`livox_mount` 也已**不再传** —— 安装方式只剩 `sensor` 一种，
        #   且已烘进 xacro（`<xacro:arg name="livox_mount" default="sensor"/>` + 常量 property）
        #   ⇒ 取默认值 = 同一个字符串，生成的 `robot_description` 逐字节不变（measurements §38）。
        args += [('visual_decimated',
                  'true' if (LaunchConfiguration('robot11_visual').perform(context) or '').strip()
                  == 'decimated' else 'false', False)]
    return args


def _render_robot_xacro_command(context, urdf_path, xyz, rpy):
    """把 `_robot_xacro_args` 渲染成 command 字符串。

    ★ 2026-10-21：robot11 的 `livox_raise_m:=0.0` 已删除（冻结 0），command 字符串因此比 1b5db4b
    少这一个参数；xacro 同默认值 ⇒ **生成的 robot_description 仍逐字节相同**（见 measurements §28）。
    ★ 2026-10-21（契约 §4.12 收口）：`livox_tilt_rpy:=...` 也已删除（倾角烘在生成物 xacro 的
    arg 默认值里）⇒ command 再少一个参数；xacro 取默认值 = 同一个字符串 ⇒ 输出仍逐字节相同
    （见 measurements §31）。
    """
    parts = ['xacro ', urdf_path]
    for name, value, needs_quote in _robot_xacro_args(context, xyz, rpy):
        parts += [' ', name, ':=', ('"%s"' % value) if needs_quote else value]
    return ''.join(parts)


def _robot_xacro_mappings(context):
    """解析器要传给 `xacro.process_file` 的 mappings（= 上面那份参数，去掉引号）。"""
    xyz, rpy = _platform_livox_origin()
    return {name: value for name, value, _ in _robot_xacro_args(context, xyz, rpy)}


def _expand_urdf_xml(path, mappings):
    """展开 xacro → XML 文本。返回 (xml_text, source)。

    两级（够用且不引第三份机制）：
      ① in-process `xacro.process_file` —— 与 launch 真 spawn 的 `xacro` CLI **同一个库**、
         同一份 mappings（`_robot_xacro_mappings`）；空文档视为失败。
      ② 仅当文件**本来就是 plain URDF** 时直接读 XML（含 xacro 构造 ⇒ 明确失败，不猜）。
    ⚠️ 不再单独起 `xacro` CLI 子进程：CLI 依赖的就是这个 Python 模块，两级已覆盖本仓槽位；
    删掉它是为了不把"解析器"变成一个自带进程管理的子系统（复杂度审查，2026-10-21）。
    """
    errors = []
    try:
        import xacro
        doc = xacro.process_file(path, mappings=dict(mappings))
        xml_text = doc.toxml() if hasattr(doc, 'toxml') else str(doc)
        if not xml_text.strip():
            raise RuntimeError('xacro returned an empty document')
        return xml_text, 'xacro.process_file'
    except Exception as e:                                   # noqa: BLE001 - 只用于回退
        errors.append('xacro.process_file: %s: %s' % (type(e).__name__, e))
    try:
        with open(path, encoding='utf-8') as f:
            text = f.read()
        if 'xacro:' in text or '<xacro' in text:
            errors.append('plain-XML fallback not applicable: file still contains xacro constructs')
        else:
            return text, 'plain XML (URDF)'
    except Exception as e:                                   # noqa: BLE001
        errors.append('read plain XML: %s: %s' % (type(e).__name__, e))
    raise _MountParseError('cannot expand %s: %s' % (path, ' | '.join(errors)))


def _T_from_origin(origin_el, label):
    """`<origin xyz rpy>`（URDF 约定：R = Rz(yaw)·Ry(pitch)·Rx(roll)）→ 4x4。"""
    xyz = [0.0, 0.0, 0.0]
    rpy_rad = [0.0, 0.0, 0.0]
    if origin_el is not None:
        for attr, dst in (('xyz', xyz), ('rpy', rpy_rad)):
            raw = (origin_el.get(attr) or '').split()
            if raw:
                if len(raw) != 3:
                    raise _MountParseError('%s: <origin %s="%s"> 不是 3 个数'
                                           % (label, attr, ' '.join(raw)))
                dst[:] = [float(v) for v in raw]
    R = _rpy_deg_to_R(rpy_rad)          # 该函数名里的 deg 是历史误名：参数是**弧度**
    return [[R[0][0], R[0][1], R[0][2], xyz[0]],
            [R[1][0], R[1][1], R[1][2], xyz[1]],
            [R[2][0], R[2][1], R[2][2], xyz[2]],
            [0.0, 0.0, 0.0, 1.0]]


def _round9(v):
    """round 9 位，并把 -0.0 归一成 +0.0（数值相同，避免 YAML/日志里出现 -0.000000 的假漂移）。"""
    return round(v, 9) + 0.0


def _mat4_mul(A, B):
    return [[sum(A[i][k] * B[k][j] for k in range(4)) for j in range(4)] for i in range(4)]


def _mat3_transpose(R):
    return [[R[j][i] for j in range(3)] for i in range(3)]


def _R_to_rpy_rad(R):
    """旋转矩阵 → URDF rpy（**弧度**），与 `_rpy_deg_to_R` 的 Rz·Ry·Rx 约定互逆。"""
    sy = _math.hypot(R[0][0], R[1][0])
    if sy > 1e-9:
        roll = _math.atan2(R[2][1], R[2][2])
        pitch = _math.atan2(-R[2][0], sy)
        yaw = _math.atan2(R[1][0], R[0][0])
    else:                       # 万向锁：roll/yaw 只有组合有意义，取 roll=0 的标准解
        roll = 0.0
        pitch = _math.atan2(-R[2][0], sy)
        yaw = _math.atan2(-R[0][1], R[1][1])
    return [roll, pitch, yaw]


def _R_to_rpy_deg(R):
    """旋转矩阵 → rpy（**度**）；只用于 `gravity_align_rpy`（LIO 参数是度）。"""
    return [_math.degrees(v) for v in _R_to_rpy_rad(R)]


def _compose_fixed_chain(xml_text, target_link, root_link, label):
    """沿 target→root 的关节树合成 T(root ← target)，只允许 fixed 关节。

    返回 (4x4, chain)；chain = [{'joint','type','child','parent'}, ...]（从 target 往上）。
    """
    try:
        doc = _ET.fromstring(xml_text)
    except _ET.ParseError as e:
        raise _MountParseError('%s: 展开后的 XML 解析失败：%s' % (label, e))
    links = {el.get('name') for el in doc.findall('link')}
    for name in (target_link, root_link):
        if name not in links:
            raise _MountParseError(
                '%s: 解析出的 URDF 里没有 link %r（目标/根帧）；现有 links=%s'
                % (label, name, sorted(n for n in links if n)[:20]))
    child2joint = {}
    for joint in doc.findall('joint'):
        parent_el, child_el = joint.find('parent'), joint.find('child')
        if parent_el is None or child_el is None:
            continue
        child2joint[child_el.get('link')] = (parent_el.get('link'), joint.get('name') or '?',
                                            (joint.get('type') or '').strip(), joint.find('origin'))
    T = [[1.0 if i == j else 0.0 for j in range(4)] for i in range(4)]
    chain, seen, cur = [], set(), target_link
    while cur != root_link:
        if cur in seen:
            raise _MountParseError('%s: 关节树成环（link %r 重复出现）' % (label, cur))
        seen.add(cur)
        entry = child2joint.get(cur)
        if entry is None:
            raise _MountParseError(
                '%s: 从 %r 往上找不到父关节（断树 / 根不是 %r）；已走链路=%s'
                % (label, cur, root_link, ' → '.join([root_link] + [c['child'] for c in reversed(chain)])))
        parent, jname, jtype, origin_el = entry
        chain.append({'joint': jname, 'type': jtype, 'child': cur, 'parent': parent})
        if jtype != 'fixed':
            raise _MountParseError(
                "%s: 安装链上出现**非 fixed** 关节 %r（type=%s）：%s → %s。"
                "本解析器只合成 fixed 关节（不猜运动学）：请把该安装链改成 fixed，"
                "或先把它固定到该跑姿态再把角度写进 URDF；**不要**在 launch 里手填。"
                % (label, jname, jtype, parent, cur))
        T = _mat4_mul(_T_from_origin(origin_el, '%s joint %r' % (label, jname)), T)
        cur = parent
    return T, chain


def _parse_mount_from_urdf(urdf_path, mappings, robot='?', mount='?'):
    """展开 + 解析。返回 dict（rpy_deg/xyz/livox_z/adapter_*/chain/source/urdf...）。"""
    xml_text, source = _expand_urdf_xml(urdf_path, mappings)
    label = '%s (robot=%r mount=%r)' % (urdf_path, robot, mount)
    T_livox, chain = _compose_fixed_chain(xml_text, 'livox_frame', 'base_link', label)
    R = [row[:3] for row in T_livox[:3]]
    p = [T_livox[i][3] for i in range(3)]
    out = {
        'robot': robot, 'mount': mount, 'urdf': urdf_path, 'source': source,
        'rpy_deg': [_round9(v) for v in _R_to_rpy_deg(R)],
        'xyz': [_round9(v) for v in p],
        'livox_z': p[2],
        'chain': chain,
        'adapter_xyz': None, 'adapter_rpy': None, 'imu_chain': None, 'imu_error': None,
    }
    # IMU 链（adapter 的 T(imu←base)）；IMU 不在链上时不让整次解析失败（h/rpy 仍然可用）
    try:
        T_imu, imu_chain = _compose_fixed_chain(xml_text, 'imu_link', 'base_link', label)
        R_imu = [row[:3] for row in T_imu[:3]]
        p_imu = [T_imu[i][3] for i in range(3)]
        Rt = _mat3_transpose(R_imu)                       # R(imu←base) = R(base←imu)ᵀ
        t = [-sum(Rt[i][j] * p_imu[j] for j in range(3)) for i in range(3)]
        out['adapter_xyz'] = [_round9(v) for v in t]
        out['adapter_rpy'] = [_round9(v) for v in _R_to_rpy_rad(Rt)]   # ⚠️ 弧度：lio_tf_adapter 的 rpy 进 setRPY()
        _assert_radians('T(imu_link←base_link) 的 rpy', out['adapter_rpy'], label)
        out['imu_chain'] = imu_chain
        # ★ 2026-10-21（契约 §4.12）：**重力先验现在来自 IMU 链**（`base_link→imu_link`）。
        #   为什么：`base_link→livox_frame` 已经 rpy=0（与实车 TF 一致），倾角只存在于 IMU 链上；
        #   而 `odom` 是 IMU 系的原始世界 ⇒ R_grav = R(base_link←imu_link)。
        out['gravity_rpy_deg'] = [_round9(v) for v in _R_to_rpy_deg(R_imu)]
        # LIO 的 `extrinsic_R/T` = T(imu←livox)：p_imu = R_IL·p_lidar + T_IL。
        #   `extrinsic_T` 仍然是 [0,0,0.05]（= 雷达原点在 IMU 系里的位置：沿两者共同的 z 偏 5 cm）；
        #   `extrinsic_R` = R(imu←livox) = 倾角的**逆**（水平点云 → 斜的 IMU 系）。
        # ★ 2026-10-30：IMU 与 livox 可能是**兄弟**（都挂在 base_link 下，如起伏底盘）⇒ 直接
        #   向上走链会失败；此时用两条 base 链合成 T(livox←imu) = T(base←livox)^-1 · T(base←imu)。
        try:
            T_il, _ilk = _compose_fixed_chain(xml_text, 'imu_link', 'livox_frame', label)  # T(livox←imu)
        except _MountParseError:
            # T(base←livox) 的逆
            R_l = [row[:3] for row in T_livox[:3]]
            p_l = [T_livox[i][3] for i in range(3)]
            R_lt = _mat3_transpose(R_l)
            p_lt = [-sum(R_lt[i][j] * p_l[j] for j in range(3)) for i in range(3)]
            T_livox_inv = [[R_lt[i][0], R_lt[i][1], R_lt[i][2], p_lt[i]] for i in range(3)] + [[0.0, 0.0, 0.0, 1.0]]
            T_il = _mat4_mul(T_livox_inv, T_imu)   # T(livox←imu) = T(livox←base)·T(base←imu)
        R_li = [row[:3] for row in T_il[:3]]
        p_li = [T_il[i][3] for i in range(3)]
        R_il = _mat3_transpose(R_li)
        t_il = [-sum(R_il[i][j] * p_li[j] for j in range(3)) for i in range(3)]
        out['extrinsic_xyz'] = [_round9(v) for v in t_il]
        out['extrinsic_rpy_rad'] = [_round9(v) for v in _R_to_rpy_rad(R_il)]
        out['extrinsic_R'] = [_round9(v) for row in R_il for v in row]     # 行主序 9 个
    except _MountParseError as e:
        out['imu_error'] = str(e)
        out['gravity_rpy_deg'] = None
        out['extrinsic_xyz'] = None
        out['extrinsic_R'] = None
        out['extrinsic_rpy_rad'] = None
    return out


def _urdf_livox_mount_table(context):
    """**旧规则表**（1b5db4b 及以前 launch 里那张）：只作交叉校验与解析失败时的回退。"""
    robot = _known_robot(context)
    if robot == 'robot11':
        # ★ 2026-10-21（契约 §4.12）：`base_link→livox_frame` 现在**只有平移**（倾角搬到
        #   `livox_frame→imu_link`）⇒ 这张旧表的 rpy 变成 0（交叉校验用；倾角见 gravity_rpy_deg）。
        # ★ 2026-10-27（§4.15）：`robot11_mount` 已删除 —— 安装方式只剩 `sensor` 一种，
        #   这里不需要再校验什么（几何完全由 URDF 决定）。
        rpy = [0.0, 0.0, 0.0]
        xyz = [0.000561701465058485, 0.130915824456595, 0.15702816968305]
    elif robot == 'hzmirm':
        # ★ 2026-10-27（契约 §4.15）：`turret_yaw_deg` / `turret_pitch_deg` 已删除 ⇒ 云台
        #   **固定**在默认姿态 yaw=0 / pitch=0（= 上游 URDF 的数值）。原来那三行按 yaw/pitch
        #   构造 R 的代码在 0/0 时就是单位阵 ⇒ 这里直接写下等价常量：
        #   R = I ⇒ xyz = [0, 0, 0.6 + 0.2] = [0, 0, 0.8]，rpy = [0, 0, 0]。
        #   （云台是**静态**的：上游两个关节都是 fixed，本仓没有 gimbal 控制器。）
        rpy = [0.0, 0.0, 0.0]
        xyz = [0.0, 0.0, 0.8]
    elif robot == 'chassis':
        # 起伏底盘：雷达平放在车顶（z 0.09），与 sentry_robot_chassis_sim.xacro 的一致。
        rpy = [0.0, 0.0, 0.0]
        xyz = [0.0, 0.0, 0.09]
    else:                                   # 默认模型：平台外参 YAML = xacro 的 xyz/rpy 实参
        xyz_s, rpy_s = _platform_livox_origin()
        xyz = [float(v) for v in xyz_s.split()]
        rpy = [float(v) for v in rpy_s.split()]
        if len(xyz) != 3 or len(rpy) != 3:
            raise RuntimeError('[launch] measurement_params_sim.yaml 的 base_link2livox_frame '
                               '不是 3+3 个数：xyz=%r rpy=%r' % (xyz_s, rpy_s))
    return {'rpy_deg': [_round9(v) for v in rpy], 'xyz': [_round9(v) for v in xyz],
            'livox_z': xyz[2]}


def _adapter_table(context):
    """旧表的 adapter 补偿量（T(imu←base)），解析失败时回退。"""
    robot = _known_robot(context)
    if robot == 'robot11':
        return _lio_adapter_robot11()
    if robot == 'hzmirm':
        return [0.0, 0.0, -0.75], [0.0, 0.0, 0.0]
    if robot == 'chassis':
        return [0.0, 0.0, -0.04], [0.0, 0.0, 0.0]
    return [-0.12, 0.0, -0.125], [0.0, 0.0, 0.0]


def _linefit_yaml_path(robot):
    rel = _LINEFIT_SLOT_FILES.get(robot)
    if rel is None:
        return None
    try:
        share = get_package_share_directory('linefit_ground_segmentation_ros')
    except PackageNotFoundError:
        return None
    path = os.path.join(share, *rel)
    return path if os.path.isfile(path) else None


def _read_sensor_height(path):
    with open(path, encoding='utf-8') as f:
        data = yaml.safe_load(f)

    def walk(node):
        if isinstance(node, dict):
            for k, v in node.items():
                if k == 'sensor_height' and isinstance(v, (int, float)):
                    return float(v)
                found = walk(v)
                if found is not None:
                    return found
        elif isinstance(node, list):
            for v in node:
                found = walk(v)
                if found is not None:
                    return found
        return None
    return walk(data)


def _check_linefit_sensor_height(robot, h_parsed):
    """交叉检查（**只 WARN、不改任何参数**）：linefit YAML 的 sensor_height vs 解析出的 h。

    ⚠️ 本 launch 从不给 linefit 传 sensor_height（它按 robot 槽位选整份 YAML）；两份都是
    "雷达离地高度"的副本 ⇒ 这里只负责让它**不能悄悄漂**：URDF 一改，YAML 没跟上就报。
    """
    path = _linefit_yaml_path(robot)
    if path is None:
        return
    try:
        yaml_h = _read_sensor_height(path)
    except Exception as e:                                   # noqa: BLE001
        print('[bringup_sim][WARN] linefit 参数交叉检查读不了 %s：%s' % (path, e), flush=True)
        return
    if yaml_h is None or abs(yaml_h - h_parsed) <= 0.01:
        return
    print('[bringup_sim][WARN] linefit sensor_height 与 URDF 解析高度不一致：'
          'yaml=%.6f m vs parsed h=%.6f m（Δ=%+.4f m）← %s。'
          '本 launch **不改**该 YAML（避免第二真源/默认路径变化），请同步它。'
          % (yaml_h, h_parsed, yaml_h - h_parsed, path), flush=True)


def _fmt_vec(v):
    return '[%s]' % ', '.join('%.6f' % x for x in v)


def _angle_diff_deg(a, b):
    return (a - b + 180.0) % 360.0 - 180.0


def _warn_mount_drift(parsed, table, robot, mount, path):
    """解析值 vs 旧表：>0.05°/轴 或 >1 mm/xyz ⇒ 响亮 WARN，并**保留解析值**。"""
    d_rpy = [_angle_diff_deg(p, t) for p, t in zip(parsed['rpy_deg'], table['rpy_deg'])]
    d_xyz = [p - t for p, t in zip(parsed['xyz'], table['xyz'])]
    if (max(abs(v) for v in d_rpy) <= _RPY_AXIS_TOL_DEG
            and max(abs(v) for v in d_xyz) <= _XYZ_AXIS_TOL_M):
        return
    print('[bringup_sim][WARN] URDF 安装参数与旧表不一致（**保留解析值** = 这次真的 spawn 的模型）：\n'
          '  robot=%r mount=%r urdf=%s（source=%s）\n'
          '  rpy(parsed)=%s° vs rpy(table)=%s°  Δ=%s°\n'
          '  xyz(parsed)=%s m vs xyz(table)=%s m  Δ=%s m\n'
          '  ⇒ 表只作交叉校验；若解析值才是实物，请同步 docs/frame_contract_v3.md §13 '
          '与 linefit 的 sensor_height。'
          % (robot, mount, path, parsed['source'],
             _fmt_vec(parsed['rpy_deg']), _fmt_vec(table['rpy_deg']), _fmt_vec(d_rpy),
             _fmt_vec(parsed['xyz']), _fmt_vec(table['xyz']), _fmt_vec(d_xyz)), flush=True)


def _warn_adapter_drift(parsed, robot, mount, path, context):
    """解析出的 T(imu←base) vs 旧表（阈值同 0.05°/1 mm）：不一致 ⇒ WARN。

    ⚠️ `lio_tf_adapter` 的 `rpy` 参数是**弧度**（C++ `q_offset.setRPY(rpy_[0], ...)`），
    而 `gravity_align_rpy` 是**度** —— 两个参数单位不同，别把解析器的度直接喂给 adapter。

    为什么连 adapter 也要比：`lio_tf_adapter_hzmirm_node`（mode=off 的 legacy 非-spl 路径）
    仍用字面值 `[0,0,-0.75]` —— 本函数保证"URDF 改了但那个字面值没跟"时**至少是响的**。
    """
    if parsed.get('adapter_xyz') is None:
        return
    try:
        t_xyz, t_rpy = _adapter_table(context)
    except Exception:                                        # noqa: BLE001 - 只是交叉检查
        return
    d_rpy = [_angle_diff_deg(_math.degrees(p), _math.degrees(t))
             for p, t in zip(parsed['adapter_rpy'], t_rpy)]
    d_xyz = [p - t for p, t in zip(parsed['adapter_xyz'], t_xyz)]
    if (max(abs(v) for v in d_rpy) <= _RPY_AXIS_TOL_DEG
            and max(abs(v) for v in d_xyz) <= _XYZ_AXIS_TOL_M):
        return
    print('[bringup_sim][WARN] adapter 的 T(imu<-base_link) 与旧表不一致（**保留解析值**）：\n'
          '  robot=%r mount=%r urdf=%s\n'
          '  xyz(parsed)=%s m vs xyz(table)=%s m  Δ=%s m\n'
          '  rpy(parsed)=%s rad vs rpy(table)=%s rad  Δ=%s°\n'
          '  ⇒ mode!=off 的 spl adapter 用解析值；legacy `lio_tf_adapter_hzmirm_node` 若仍写字面值，'
          '请同步它（这是"URDF 改了、字面值没跟"的告警）。'
          % (robot, mount, path,
             _fmt_vec(parsed['adapter_xyz']), _fmt_vec(t_xyz), _fmt_vec(d_xyz),
             _fmt_vec(parsed['adapter_rpy']), _fmt_vec(t_rpy), _fmt_vec(d_rpy)), flush=True)


def _parsed_livox_mount(context, urdf_path=None, mappings=None, robot=None, mount=None,
                        use_cache=True):
    """解析入口（带缓存/交叉校验/回退）。

    正常路径（launch 用）：`_parsed_livox_mount(context)`。
    测试路径（决定性 30°→20°）：传 `urdf_path=` / `mappings=` / `robot=` / `mount=` 指向 scratch 副本。
    返回：解析 dict；解析失败（已知模型）⇒ 已打 WARN，返回 None（调用方回退旧表）。
    """
    robot = robot if robot is not None else _known_robot(context)
    if robot not in _ROBOT_SLOTS:
        raise RuntimeError("[launch] robot:=%r 不在 _ROBOT_SLOTS 里" % robot)
    if mount is None:
        # ★ 2026-10-27（契约 §4.15）：`robot11_mount` 已删除 ⇒ `mount` 现在只是**日志/缓存标签**
        #   （安装方式只剩 xacro 里烘死的一种）。不再读任何 launch 参数，也不会失败。
        mount = 'sensor' if robot == 'robot11' else ''
    if mappings is None:
        mappings = _robot_xacro_mappings(context)          # 配置错误（轴/挂法非法）不吞、直接抛
    if urdf_path is None:
        urdf_path = _urdf_path_for_robot(robot)
    key = (robot, mount, tuple(sorted(mappings.items())), urdf_path)
    if use_cache and key in _MOUNT_PARSE_CACHE:
        return _MOUNT_PARSE_CACHE[key]
    try:
        parsed = _parse_mount_from_urdf(urdf_path, mappings, robot=robot, mount=mount)
        # 防御式再查一次：解析器内部的 guard 是主防线；这里保证"任何 _parse_mount_from_urdf
        # 实现返回的 adapter rpy"都必须是弧度（测试会 monkeypatch 它来模拟度泄漏）。
        if parsed.get('adapter_rpy') is not None:
            _assert_radians('T(imu_link←base_link) 的 rpy', parsed['adapter_rpy'],
                            'robot=%r mount=%r' % (robot, mount))
    except _MountUnitError:
        raise                                            # 单位 bug = 硬错误，绝不回退成"能跑"
    except Exception as e:                                   # noqa: BLE001 - 只回退，不掩盖参数错
        if use_cache:
            _MOUNT_PARSE_CACHE[key] = None
        print('[bringup_sim][WARN] 从 URDF 解析安装参数失败 ⇒ **本次回退旧表**（不是静默）：\n'
              '  robot=%r mount=%r urdf=%s\n  原因：%s: %s\n'
              '  ⇒ rpy/xyz/h 用 _urdf_livox_mount_table()/表内几何；请修好 xacro 或 URDF。'
              % (robot, mount, urdf_path, type(e).__name__, e), flush=True)
        return None
    # ★ 启动日志：度 + 弧度并排，肉眼可查（单位 bug 的现场证据）；缓存 ⇒ 每条 run 只打一次。
    print('[bringup_sim] URDF mount T(base_link<-livox_frame): robot=%r mount=%r '
          'rpy=%s° = %s rad, xyz=%s m, livox_z=%.9f, source=%s'
          % (robot, mount,
             _fmt_vec(parsed['rpy_deg']),
             _fmt_vec([_math.radians(v) for v in parsed['rpy_deg']]),
             _fmt_vec(parsed['xyz']), parsed['livox_z'], parsed['source']), flush=True)
    # 解析成功：与旧表交叉校验（只 WARN，不改变返回值 = 解析值）
    try:
        table = _urdf_livox_mount_table(context)
    except Exception as e:                                   # noqa: BLE001
        table = None
        print('[bringup_sim][WARN] 解析成功但旧表交叉校验不可用：%s: %s' % (type(e).__name__, e),
              flush=True)
    if table is not None:
        _warn_mount_drift(parsed, table, robot, mount, urdf_path)
        off = _HZMI_BASE_LINK_HEIGHT_M.get(robot)
        if off is not None:
            _check_linefit_sensor_height(robot, round(off + parsed['livox_z'], 9))
    _warn_adapter_drift(parsed, robot, mount, urdf_path, context)
    if use_cache:
        _MOUNT_PARSE_CACHE[key] = parsed
    return parsed


# =============================================================================
# ★ 2026-10-21（契约 v3 §4.14）：`gravity` —— 重力/水平帧参数组的**唯一用户开关**
# -----------------------------------------------------------------------------
# 用户决定（原话）："123都可以感觉raw也可以留着可以学cod以baselink为基准"。
# 四个取值 = 旧 4 个参数（level_frame × gravity_align_mode × gravity_align_z_origin ×
# z_origin_source）的**组合**，一次选完：
#
#   gravity:=tf（默认）
#       odom = **原始**（IMU）世界（E1 off）；局部代价图/静态边帧 = `odom_level`
#       （唯一发布者 odom_level_tf、latched；z=0 = 地面，值从 URDF 的 h 算）；
#       E1 关；z 原点 = ground/urdf；障碍层 = 今天（local_obstacle 的 2D scan / stvl）。
#   gravity:=base
#       odom = **原始**（IMU）世界（E1 off）；**没有** odom_level 边、局部代价图 = odom；
#       高度语义放在 **base_link**（p2l target_frame=base_link、linefit gravity_aligned_frame=
#       base_link）；局部障碍层强制**逐点**（cloud | stvl）—— 2D scan 平盘在斜 odom 里没有
#       逐点高度可言（§25 的 43.7% 半盲）。显式 local_obstacle:=scan ⇒ **硬报错**。
#   gravity:=lio
#       odom = **水平**（E1 hybrid；只对 lio:=small_point_lio，其它 LIO 硬报错）；
#       局部代价图 = odom；z 原点 = ground（E1b）；障碍层 = 今天。
#   gravity:=raw
#       odom = **原始**（IMU）世界（E1 off）；局部代价图 = odom；障碍层 = 今天的 off 档
#       （2D scan 允许 = 复现 §25 的"半盲"臂）。
#
# 旧参数（gravity_align_mode / gravity_align_z_origin / level_frame / z_origin_source /
# lio_init_settle_s / lio_init_map_extrinsic）**只作为硬报错别名保留**：传非默认值 ⇒ t=0 停，
# 消息指向 gravity（见 `_check_gravity_contract` / `_LEGACY_GRAVITY_ALIASES`）。
# =============================================================================
_GRAVITY_MODES = ('tf', 'base', 'lio', 'raw')
_GRAVITY_DEFAULT = 'tf'


def _gravity(context):
    """`gravity` 的取值（tf | base | lio | raw）—— 容错读（未声明/取不到 ⇒ 默认档）。"""
    try:
        raw = str(context.launch_configurations.get('gravity', _GRAVITY_DEFAULT)).strip()
    except Exception:                                              # noqa: BLE001
        raw = _GRAVITY_DEFAULT
    raw = raw or _GRAVITY_DEFAULT
    if raw not in _GRAVITY_MODES:
        raise RuntimeError("[launch] gravity:=%r 不是可用取值（%s）—— 选错不静默回退"
                           % (raw, ' | '.join(_GRAVITY_MODES)))
    return raw


class _Gravity(Substitution):
    """把 `gravity` 喂给下游（node 参数 / condition / 合并层）。惰性求值。"""

    def perform(self, context):
        return _gravity(context)

    def describe(self):
        return '%s()' % type(self).__name__


def _level_frame(context):
    """派生：水平帧（局部代价图 / 静态边 / rviz）—— 只有 `gravity:=tf` 才有 `odom_level`。"""
    return 'odom_level' if _gravity(context) == 'tf' else 'odom'


class _LevelFrame(Substitution):
    """把派生的水平帧喂给下游（node 参数 / condition / 合并层）。

    惰性求值（同 `_Gravity` 的原则：不读这个槽位的 launch 组合零成本）。
    """

    def perform(self, context):
        return _level_frame(context)


def _local_frame(context):
    """**局部代价图 / behavior_server** 的帧。

    默认 = `map`（2026-11-02 试）：与全局同帧 ⇒ 高度带语义天然一致（不用再记 odom_level
    与 map 之间 0.138 m 的偏置），且 `isGoalReached` 的 `transformPose` 因同帧直接短路。
    前提：局部图跟随 map→base_link_fake，该链在 tf2 0.25.24（ABBA 死锁修复）之后是健康的。
    回退：`local_frame:=odom_level`（= 老行为，gravity:=tf 时的派生值）；
          或 `local_frame:=`（空）⇒ 完全按 gravity 派生，与改动前逐字节一致。
    """
    try:
        raw = str(context.launch_configurations.get('local_frame', '') or '').strip()
    except Exception:                                             # noqa: BLE001
        raw = ''
    return raw if raw else _level_frame(context)


def _p2l_frame(context):
    """`pointcloud_to_laserscan` 的 target_frame。

    · `gravity:=tf`  ⇒ **odom_level**（与 p2l YAML 相同；重力水平帧，安全）
    · 其它档（lio|base|raw）⇒ **base_link**。原因（2026-11-03 实测 `gravity:=lio`）：
      那时派生帧是 `odom`，p2l 要排 `base_link→odom` 的 TF，而 TF 时间戳落后点云
      （RTF 0.69）⇒ `Message Filter dropping message ... queue is full` 连发 ⇒ `/scan` 断供
      ⇒ AMCL 拿不到扫描 ⇒ **map→odom 永远不发** ⇒ 全局代价图报
      `Invalid frame ID "map" ... frame does not exist`、导航栈卡在激活。
      而 `cloud_crop` 的输出本来就是 **base_link** ⇒ target_frame=base_link 时 TF 是恒等、
      不需要任何等待，`/scan` 立刻恢复。
    """
    lf = _local_frame(context)
    # ★ 2026-11-03 二次修正：非 tf 档返回 **空串** 而不是 base_link。
    #   原因（实测）：`target_frame` 非空 ⇒ p2l 无条件建 `tf2_ros::MessageFilter`，即使
    #   目标帧与点云帧**同为 base_link** 也要按消息时间戳查一次 TF；Sim 时间 + RTF 0.69 下
    #   查不到/来不及 ⇒ `Message Filter dropping message ... queue is full` 照旧出现
    #   ⇒ /scan 断供 ⇒ AMCL 不出 map→odom ⇒ 全局代价图 `Invalid frame ID "map"`。
    #   `target_frame: ""` 才是**完全旁路 TF**（p2l 直接把点云当自带帧处理、frame_id=base_link）。
    return 'odom_level' if lf == 'odom_level' else ''


class _LocalFrame(Substitution):
    """`local_frame` 求值器（懒；未声明/空 ⇒ 落到 _level_frame()）。"""

    def perform(self, context):
        return _local_frame(context)


class _P2lFrame(Substitution):
    """`_p2l_frame(context)` 的求值器（p2l 的 target_frame：tf 档 odom_level，其它档 base_link）。"""

    def perform(self, context):
        return _p2l_frame(context)

    def describe(self):
        return '%s()' % type(self).__name__


def _launch_arg_was_given(context, name):
    """用户是否**显式**给了这个 launch 参数（只在命令行 argv 里找）。

    Humble 的 `ros2 launch` 把 `name:=value` 原样放进 `LaunchContext.argv`；而 launch 的
    默认值与显式值在 `launch_configurations` 里**无法区分**。父 include 给的 launch_arguments
    不可见 ⇒ 按默认处理（这是本仓"尽力而为"的边界，已写进 §4.14 的诚实清单）。
    """
    try:
        argv = context.argv or []
    except Exception:                                              # noqa: BLE001
        return False
    prefix = name + ':='
    return any(str(a).startswith(prefix) for a in argv)


#: ★ 2026-10-27（契约 §4.15）：三个**已删除**的 launch 参数 → 给用户的替代说明。
#: 为什么还要这张表：ROS 2 Humble 对**未知**的 `name:=value` 是**静默接受**的（§28.4 实测）——
#: 删掉 `DeclareLaunchArgument` 只是让 `--show-args` 里不再出现，传了却**不会**报错。
#: 本表 + `_check_removed_launch_args()` 把"静默忽略"变成 **t=0 硬报错**。
_REMOVED_LAUNCH_ARGS = (
    ('robot11_mount',
     '`robot:=robot11` 的安装方式只剩**一种**（= 2026-10-21 起的 `sensor` 语义），已烘进生成物 '
     'xacro 的 `<xacro:arg name="livox_mount" default="sensor"/>`；launch 不再需要也不再接受它。'),
    ('turret_yaw_deg',
     '`robot:=hzmirm` 的云台是**静态**的（上游两个关节都是 fixed、本仓**没有** gimbal 控制器），'
     '现在固定 yaw=0° = 原来的默认值。'),
    ('turret_pitch_deg',
     '`robot:=hzmirm` 的云台是**静态**的（上游两个关节都是 fixed、本仓**没有** gimbal 控制器），'
     '现在固定 pitch=0° = 原来的默认值；`h = 0.6 + 0.2·cos(0) = 0.8 m` 不变。'),
)


def _check_removed_launch_args(context):
    """★ 2026-10-27（契约 §4.15）：三个**已删除** launch 参数的 t=0 硬报错守卫。

    检测面（两条，任一命中就停）：
      ① `context.launch_configurations`：这三个名字**没有** `DeclareLaunchArgument` ⇒ 没有默认值
         ⇒ 它们出现在这里 = 有人显式设了（命令行、或父 include 的 `launch_arguments`；
         launch 的 include 会把 `SetLaunchConfiguration` 先执行、再访问子 LD）；
      ② `context.argv`（`_launch_arg_was_given()`，与 gravity 的旧别名同口径）：命令行原文。
         ①已覆盖②；保留②是为了"即使将来有人给它们加回声明（带默认值），命令行显式传仍然会被抓"。

    为什么不用"声明成硬报错别名"（像 §4.14 的 6 个 gravity 旧名）：本任务要求这三项从
    `--show-args` 里**消失**（§4 的验收），而声明了就一定还在。

    ⚠️ 边界（诚实清单）：若父 launch 自己在**它自己的作用域**里声明了同名参数、又不传给本
    launch，本文件看不到"来源"——但那样它也不会进本 context 的 `launch_configurations`
    （除非父 include 真的传了 `launch_arguments`，那正是我们要拦的）。
    """
    given = []
    for name, hint in _REMOVED_LAUNCH_ARGS:
        value = context.launch_configurations.get(name)
        from_argv = _launch_arg_was_given(context, name)
        if value is None and not from_argv:
            continue
        if value is None:                                  # 只在 argv 里出现（防御式，不猜值）
            value = '<见命令行 argv>'
        given.append('  · %s:=%s\n      %s' % (name, value, hint))
    if given:
        raise RuntimeError(
            "[launch] 这三个 launch 参数**已删除**（契约 §4.15 / measurements §38），"
            "但本命令仍然传了：\n%s\n"
            "  ⇒ 直接去掉它们重跑即可（默认行为 = 唯一行为）：\n"
            "     · `robot11_mount`：xacro 默认 `sensor`，生成物与传 `robot11_mount:=sensor` 逐字节相同；\n"
            "     · `turret_yaw_deg` / `turret_pitch_deg`：hzmirm 云台固定 0/0（静态 spawn 姿态，"
            "没有控制器），`h = 0.8 m` 不变。\n"
            "  历史与证据：docs/frame_contract_v3.md §4.15 + "
            "docs/frame_contract_v3_measurements.md §38"
            % '\n'.join(given))
    return []


#: `gravity:=base` 允许的局部障碍层 = **逐点**层（带逐点高度语义）。
_PER_POINT_LOCAL_OBSTACLE = ('cloud', 'stvl')


def _effective_local_obstacle(context):
    """局部障碍层的**有效值**（`gravity:=base` 时强制逐点层）。

    为什么 base 档不能留 2D scan：局部代价图帧 = `odom`（LIO 的**原始**世界，IMU 斜装就斜 30°），
    而 `/scan` 是 2D 平盘 —— nav2 的 `obstacle_layer` 先 `projectLaser`（z 置 0）再搬到代价图帧
    ⇒ 每条波束的 z 恒等于那一帧传感器原点的 z，**没有逐点高度**可判（§25 实测 in-band 43.7%、
    kept-y 单侧 = 半盲）。逐点云（cloud / stvl）才有"离 base_link 多高"的语义。
    """
    raw = (context.launch_configurations.get('local_obstacle', 'scan') or 'scan').strip() or 'scan'
    if _gravity(context) != 'base':
        return raw
    if raw in _PER_POINT_LOCAL_OBSTACLE:
        return raw
    if raw == 'scan' and _launch_arg_was_given(context, 'local_obstacle'):
        raise RuntimeError(
            "[launch] gravity:=base 与 local_obstacle:=scan **不能组合**：\n"
            "  gravity:=base 的局部代价图帧是 `odom`（LIO 的**原始**世界，IMU 斜装就斜 30°），"
            "而 `/scan` 是 2D 平盘 —— nav2 的 obstacle_layer 先 projectLaser（z 置 0）再搬到"
            "代价图帧 ⇒ 每条波束的 z 恒等于那一帧传感器原点的 z，**没有逐点高度**可判。\n"
            "  实测代价（measurements §25 的 off 档）：in-band 只有 43.7%、kept-y 单侧 = 半盲。\n"
            "  ⇒ 用逐点层：local_obstacle:=cloud|stvl；或换 gravity:=tf（odom_level 水平帧）")
    if raw == 'scan':
        return 'cloud'
    if raw == 'both':
        return 'cloud'
    if raw == 'stvl_both':
        return 'stvl'
    return raw


class _EffectiveLocalObstacle(Substitution):
    """把局部障碍层的有效值喂给 nav2 include / scan 高度带覆盖层。"""

    def perform(self, context):
        return _effective_local_obstacle(context)

    def describe(self):
        return '%s()' % type(self).__name__


#: 三个 LIO 槽位的 `extrinsic_T`（= **livox 原点在 IMU body 系里的位置**），三份配置**同值**：
#:   small_point_lio/config/mid360_sim.yaml、point_lio/config/pointlio_mid360_sim.yaml、
#:   FAST_LIO/config/fastlio_mid360_sim.yaml 都是 `[0.0, 0.0, 0.05]`。
#: 静态边的 z 原点要用它把"livox 离地高度 h"换成"状态原点（IMU）离地高度 h_imu"（契约 §4.7 的公式）。
#: ⚠️ 改任何一份 LIO 配置的 extrinsic_T 都必须同步这里（否则 odom_level 的 z=0 会偏 5 cm 量级）；
#:    运行期 `odom_level_tf` 会把它打进日志，`gravity_align_h_check` 会暴露偏差。
_LEVEL_EXTRINSIC_T = (0.0, 0.0, 0.05)


def _level_tf_geometry(context):
    """静态边 `odom → odom_level` 的三个**输入事实**：(input_world, input_z, output_z)。

    只在 `gravity:=tf` 时被使用（`odom_level_tf` 的 condition）。`gravity:=tf` ⇒ E1 关、
    z 原点固定 = ground/urdf（§4.14）：

    · `input_world`：喂进来的 odom 是否**已经**重力对齐？
        `tilted` = 原始 body 世界（E1 关：SPL-off / fastlio）⇒ 旋转部分 = `R_mount`；
        `level`  = 已经对齐（pointlio 的 Set_init / none / cartographer）⇒ 旋转 = I；
    · `input_z`：喂进来的 odom 的 z=0 在哪？（`sensor` = 状态原点=IMU 原点；`ground` = 地面）；
    · `output_z`：`odom_level` 的 z=0 要放在哪（`gravity` 的 z 原点约定，tf ⇒ `ground`）。

    ⇒ `t_level = (0, 0, h_imu)` 当 `input_z=sensor` 且 `output_z=ground`，否则 `(0,0,0)`
      （`h_imu = h − (R_mount·t_IL)_z`，见 `odom_level_tf.py`）。
    """
    lio = _Nav2ParamsForSlot._cfg(context, 'lio') or 'fastlio'
    if lio in ('none', 'cartographer'):
        # 这两个槽位不接管 odom→base_link：静态边做成**恒等别名**（odom_level ≡ odom）
        # ⇒ 局部代价图/consumer 只换帧名、**零行为变化**，也不对它们的世界系做任何重力假设。
        return ('level', 'ground', 'ground')
    if lio == 'pointlio':
        # Point-LIO 的 `Set_init` 已经把世界摆正（ImuProcess::Set_init），但 z 原点在 IMU
        return ('level', 'sensor', 'ground')
    if lio == 'small_point_lio' and _effective_gravity_align_mode(context) != 'off':
        # 只有 gravity:=lio 会到这里（那时 level_frame=odom、本节点根本不启动）；保留成恒等，
        # 防止以后有人把 E1 臂接回静态边时"再转一次"。
        return ('level', 'ground', 'ground')
    # SPL-off / fastlio（以及未来"原始 body 世界"的 LIO）：世界 = 初始 body 系（IMU 斜装就斜）
    return ('tilted', 'sensor', 'ground')


class _LevelTfParam(Substitution):
    """`odom_level_tf` 的一个参数值（`input_world` / `input_z` / `output_z`）。"""

    def __init__(self, which):
        super().__init__()
        self.__which = which

    def perform(self, context):
        iw, iz, oz = _level_tf_geometry(context)
        if self.__which == 'input_world':
            return iw
        if self.__which == 'input_z':
            return iz
        if self.__which == 'output_z':
            return oz
        raise RuntimeError('[launch] _LevelTfParam(which=%r) 未知' % self.__which)

    def describe(self):
        return '%s(%s)' % (type(self).__name__, self.__which)


def _level_tf_receipt(context):
    """`gravity:=tf` 的 t=0 收据（一行，把"谁发哪条边、各帧是哪来的"写死）。"""
    lio = _Nav2ParamsForSlot._cfg(context, 'lio') or 'fastlio'
    iw, iz, oz = _level_tf_geometry(context)
    return ('[odom_level] gravity=tf ⇒ 帧树 = map→odom→odom_level→base_link；'
            '静态边 odom→odom_level 的**唯一发布者** = odom_level_tf（latched，值由 URDF 的 '
            'gravity_align_rpy + gravity_align_h 算出）；lio=%s；'
            'input_world=%s input_z=%s output_z=%s；adapter 父帧=odom_level、'
            'local_costmap.global_frame=odom_level；换档 = gravity:=base|lio|raw'
            % (lio, iw, iz, oz))


class _LevelTfReceipt(Substitution):
    """`LogInfo` 的消息体（惰性求值 ⇒ `--show-args` 不执行、不读参数）。"""

    def perform(self, context):
        return _level_tf_receipt(context)

    def describe(self):
        return '%s()' % type(self).__name__


#: ★ 2026-10-20：E1 重力对齐的档位（**实验臂已收口**：只有 `gravity:=lio` 会用 hybrid）。
#: 这些值只作为旧参数 `gravity_align_mode` 的 choices（硬报错别名）保留。
_GRAVITY_ALIGN_MODES = ('off', 'urdf', 'imu', 'hybrid', 'auto')


def _effective_gravity_align_mode(context):
    """`gravity` ⇒ E1 的**有效档**（`off | hybrid`）—— **唯一的解析点**。

    · `tf | base | raw` ⇒ `off`（tf 的重力对齐由静态边 `odom→odom_level` 承担；base/raw 不做）；
    · `lio` ⇒ `hybrid` —— **只对 `lio:=small_point_lio`**（E1 补丁只存在于那个包；其它 LIO
      硬报错，与旧 §4.10 的"显式 hybrid + 非 SPL ⇒ t=0 停"同一语义）。

    ⚠️ 有效档只给**下游**（condition / 节点参数 / 收据）用；旧 `gravity_align_mode` 参数
    不再参与任何解析（传非默认值 ⇒ 硬报错，见 `_check_gravity_contract`）。
    """
    if _gravity(context) != 'lio':
        return 'off'
    lio = (LaunchConfiguration('lio').perform(context) or '').strip()
    if lio != 'small_point_lio':
        raise RuntimeError(
            "[launch] gravity:=lio 只对 lio:=small_point_lio 生效（E1 初始化对齐的补丁在 "
            "small_point_lio 包里；fastlio/pointlio/cartographer 没有 gravity_align_mode / "
            "gravity_align_rpy 这些参数，传了也不会生效）⇒ 当前 lio:=%s：请改成 "
            "lio:=small_point_lio，或换 gravity:=tf|base|raw" % (lio or '(空)'))
    return 'hybrid'


class _GravityAlignEffectiveMode(Substitution):
    """把 E1 的有效档喂给下游（condition / 节点参数）。

    惰性求值（照抄 `_GravityAlignRpy` / `_PackageShareFile` 的原则：不读这个槽位的 launch 组合
    零成本）。返回值永远是 `off|hybrid` —— 旧 `auto/urdf/imu` 不再存在。
    """

    def perform(self, context):
        return _effective_gravity_align_mode(context)

    def describe(self):
        return '%s()' % type(self).__name__


def _gravity_receipt(context):
    """`gravity` 的 t=0 收据（一行；把 4 个值各自的 odom/帧/E1/z/障碍层写死）。"""
    g = _gravity(context)
    lio = (LaunchConfiguration('lio').perform(context) or '').strip() or '(空)'
    eff = _effective_gravity_align_mode(context)
    level = _level_frame(context)
    obstacle = _effective_local_obstacle(context)
    z_origin = {'tf': 'ground(urdf)', 'base': 'n/a', 'lio': 'ground', 'raw': 'ground'}[g]
    odom = 'level(E1 hybrid)' if g == 'lio' else 'raw(IMU)'
    return ('[gravity] gravity=%s ⇒ odom=%s、局部代价图/静态边帧=%s、E1=%s、z 原点=%s、'
            '局部障碍层=%s（lio=%s）%s'
            % (g, odom, level, eff, z_origin, obstacle, lio,
               '' if level == 'odom_level' else
               '；**没有 odom_level 这个帧**（odom_level_tf 不启动）'))


class _GravityReceipt(Substitution):
    """`LogInfo` 的消息体（惰性求值 ⇒ `--show-args` 不执行、不读参数）。"""

    def perform(self, context):
        return _gravity_receipt(context)

    def describe(self):
        return '%s()' % type(self).__name__


#: 旧参数 = **硬报错别名**：`(name, 旧默认值, 替代说明)`。
#: 传的值 != 旧默认值 ⇒ t=0 停（消息指向 gravity）。显式传回旧默认值无法与"没传"区分
#: （launch 不保留来源），按默认处理 —— 这是本条规则的已知边界（§4.14 诚实清单）。
_LEGACY_GRAVITY_ALIASES = (
    ('gravity_align_mode', 'auto',
     'gravity:=tf|base|lio|raw（lio ⇒ E1 hybrid；tf/base/raw ⇒ E1 off）'),
    ('gravity_align_z_origin', 'ground',
     'gravity:=tf（ground/urdf 固定）；gravity:=lio（E1b ground 固定）'),
    ('level_frame', 'odom_level',
     'gravity:=tf ⇒ odom_level；gravity:=base|lio|raw ⇒ odom'),
    ('z_origin_source', 'urdf',
     'gravity:=tf（z 原点来源固定 = URDF 的 h，确定、可跨跑比较）'),
    ('lio_init_settle_s', '1.0',
     '无参数：初始化**不再等落定**（17e468d 起出生即落定；门已删除）'),
    ('lio_init_map_extrinsic', 'True',
     '无参数：初始化地图**一律**用 R_IL·p + t_IL（与逐点更新同口径）'),
)


def _check_mode_contract(context):
    """★ 2026-12-23：`mode` 是必填（mapping | slam_nav | nav），默认 '' 会让所有条件分支静默不成立。

    本文件里大量节点 condition 是 `mode == 'nav'` / `'mapping'` / `'slam_nav'`；留空 ⇒
    既不建图也不导航（看起来"起了但什么都没动"）。其中一处还用
    `_Nav2ParamsForSlot._cfg(context, 'mode') or 'mapping'` 兜底，更掩盖问题。
    这里在 t=0 明确报错（run_sim.sh / bringup_zlio 会传场景 mode；bringup_mode 的 preset 不是场景 mode）。
    """
    mode = str(context.launch_configurations.get('mode', '')).strip()
    if mode not in ('mapping', 'slam_nav', 'nav'):
        raise RuntimeError(
            "[launch] mode 必须显式给出且为 mapping | slam_nav | nav（当前 %r）\n"
            "  · nav      = 先建图后导航（还要指定 localization:=amcl|...；zlio 链除外）\n"
            "  · mapping  = 纯建图（不起导航）\n"
            "  · slam_nav = 边建图边导航\n"
            "  例：ros2 launch rm_nav_bringup bringup_sim.launch.py mode:=nav "
            "lio:=fastlio localization:=amcl" % mode)
    if mode == 'nav':
        # ★ 2026-12-23：nav 档必须有 2D 先验图；默认路径 map/<map_name 或 world>.yaml，
        #   而 RMUL2027 / RMUL2024 / RMUC2024 目前**没有**地图 ⇒ 在这里就报清楚，
        #   否则 map_server 起不来、costmap 报 Invalid frame ID "map"，要到日志里找半天。
        map_yaml = LaunchConfiguration('map_yaml').perform(context)
        if not map_yaml or not os.path.exists(map_yaml):
            raise RuntimeError(
                "[launch] mode:=nav 需要 2D 先验图，但 %r 不存在。\n"
                "  默认路径是 map/<map_name 或 world>.yaml —— RMUL2027/RMUL2024/RMUC2024 "
                "目前没有地图；\n"
                "  · 用 map_yaml:=/abs/xxx.yaml 指定已有地图，或\n"
                "  · 先用 mode:=mapping 建图。" % map_yaml)
    return []



def _check_gravity_contract(context):
    """★ 2026-10-21（§4.14）：`gravity` 的**组合检查 + t=0 收据**（OpaqueFunction）。

    1. 旧参数硬报错别名（传非默认值 ⇒ 停，消息指向 gravity）；
    2. `gravity:=lio` 只对 `lio:=small_point_lio`（在 `_effective_gravity_align_mode` 里抛）；
    3. `gravity:=base` 的局部障碍层强制逐点（显式 `local_obstacle:=scan` ⇒ 停）；
    4. `gravity:=tf` + `localization:=''` 的全局/局部帧不一致 WARN（§4.11 的既有告警）。
    """
    bad = []
    for name, default, hint in _LEGACY_GRAVITY_ALIASES:
        raw = context.launch_configurations.get(name)
        if raw is None:
            continue
        if str(raw).strip() != default:
            bad.append('  · %s:=%s（旧默认值 = %s）⇒ 改用 %s'
                       % (name, str(raw).strip(), default, hint))
    if bad:
        raise RuntimeError(
            "[launch] 旧参数已删除（硬报错别名）—— 重力/水平帧只有**一个**用户开关："
            "gravity:=tf|base|lio|raw\n%s\n"
            "  契约 §4.14 / measurements §33；`ros2 launch … --show-args` 可看 gravity 的完整语义"
            % '\n'.join(bad))

    actions = []
    # 3) base 档的障碍层：先求值（非法组合在这里就抛），再打 WARN（静默降级不允许）
    eff_obstacle = _effective_local_obstacle(context)
    if _gravity(context) == 'base':
        raw_obstacle = (context.launch_configurations.get('local_obstacle', 'scan')
                        or 'scan').strip() or 'scan'
        if eff_obstacle != raw_obstacle:
            msg = ('[launch][WARN] gravity=base ⇒ 局部障碍层 local_obstacle:=%s 被强制成 %s'
                   '（2D /scan 在斜的 odom 里没有逐点高度；§25 实测 in-band 43.7%% = 半盲）'
                   % (raw_obstacle, eff_obstacle))
            print(msg, flush=True)
            actions.append(LogInfo(msg=msg))

    # 4) tf 档 + LIO 当绝对定位（localization:=''）的回退告警（§4.11 的既有语义）
    if _level_frame(context) == 'odom_level':
        mode = _Nav2ParamsForSlot._cfg(context, 'mode') or 'mapping'
        loc = _Nav2ParamsForSlot._cfg(context, 'localization')
        lio = _Nav2ParamsForSlot._cfg(context, 'lio') or 'fastlio'
        if mode in ('nav', 'slam_nav') and loc == '' and lio in (
                'fastlio', 'pointlio', 'small_point_lio'):
            msg = ('[launch][WARN] gravity=tf + localization=\'\'（LIO 当绝对定位）：'
                   '静态桥把 map≡odom 钉成恒等，而 odom 是 %s 的**原始**世界（可能斜装）⇒ '
                   '全局代价图（map）不会跟着摆正，只有局部（odom_level）是正的。'
                   '正式用法：给一个重定位槽（localization:=gicp|amcl|slam_toolbox|…）；'
                   '或换 gravity:=base|lio|raw' % lio)
            print(msg, flush=True)
            actions.append(LogInfo(msg=msg))

    # 1/2 的 t=0 收据（也负责触发 lio 组合的硬报错：_gravity_receipt 里会解析有效档）
    actions.insert(0, LogInfo(msg=[_GravityReceipt()]))
    if _level_frame(context) == 'odom_level':
        actions.append(LogInfo(msg=[_LevelTfReceipt()]))
    elif _effective_gravity_align_mode(context) != 'off':
        # gravity:=lio 的 E1 收据：把"用哪个先验、h 多少、谁发 TF"写死（与旧 §4.10 的收据同义）
        rpy = _urdf_livox_mount_rpy_deg(context)
        h = _gravity_align_h(context)
        actions.append(LogInfo(msg=(
            '[gravity_align] gravity=lio ⇒ E1 hybrid（统一输出契约）：LIO publish_tf:=false + '
            'odom_convention:=sensor、lio_tf_adapter 成为 odom→base_link 的唯一发布者；'
            'gravity_align_rpy（来源=%s）=[%.6f, %.6f, %.6f]°；z_origin=ground gravity_align_h='
            '%.6f m（odom 的 z=0 = 初始化时刻的地面）'
            % (_mount_source_label(context), rpy[0], rpy[1], rpy[2], h))))

    # ★ 2026-10-27（契约 §4.12.5）：LIO 外参**键名**收据。放在 t=0、与 gravity 收据同一批：
    #   把"这个后端读哪两个键、期望值、谁做运行期断言"写死；`--show-args` 不执行。
    lio_sel = _Nav2ParamsForSlot._cfg(context, 'lio') or 'fastlio'
    if lio_sel in _LIO_EXTRINSIC_KEYS:
        actions.append(LogInfo(msg=[_LioExtrinsicReceipt()]))
    return actions


def _urdf_livox_mount_rpy_deg(context):
    """`base_link→livox_frame` 的 rpy（度）—— **从这次真的要 spawn 的 xacro 里解析出来的**。

    这就是 E1 的先验 `gravity_align_rpy`（"车体水平时雷达在世界里的姿态"）。**唯一事实来源是
    URDF**：`_parsed_livox_mount()` 用与 `robot_description` **同一份** xacro 参数展开模型，
    再沿 fixed 关节链合成 T(base_link←livox_frame) ⇒ 改 URDF（或加机器人）launch 自动跟着变。

    旧规则表（`_urdf_livox_mount_table()`）**仍然保留**，但只做两件事：
      ① 与解析值交叉校验：差 >0.05°/轴（或 >1 mm/xyz）⇒ 响亮 WARN，**保留解析值**（它才是真模型）；
      ② 已知模型解析失败时回退 + WARN（坏 parser 不许挡住所有 launch）。
    未知模型仍然**硬报错**（`_known_robot`），不回退、不猜。

    ⚠️ 这里**只**回答"URDF 说雷达相对车体是什么姿态"，不回答"URDF 与实物是否一致"——
    后者是 `gravity_align_mode:=hybrid` 的 Δ 互检（≥5° ⇒ ERROR + 改用 IMU）负责的事。
    """
    parsed = _parsed_livox_mount(context)
    if parsed is not None and parsed.get('gravity_rpy_deg') is not None:
        return parsed['gravity_rpy_deg']
    if parsed is not None:
        # IMU 链缺失（没有 imu_link??）⇒ 退回 livox rpy 并**响亮报**：重力先验会错
        print('[bringup_sim][WARN] 解析器没拿到 base_link→imu_link（%s）⇒ gravity_align_rpy 退回 '
              'base_link→livox_frame 的 rpy=%s°（按实车约定那一条现在是 0，重力先验会错！）'
              % (parsed.get('imu_error'), _fmt_vec(parsed['rpy_deg'])), flush=True)
        return parsed['rpy_deg']
    return _urdf_livox_mount_table(context)['rpy_deg']


def _mount_source_label(context):
    """banner 用：这次 rpy/xyz/h 到底来自**解析**（哪个 source）还是**旧表回退**。"""
    parsed = _parsed_livox_mount(context)
    if parsed is not None:
        return 'URDF-%s' % parsed['source']
    return 'table-fallback'


class _GravityAlignRpy(Substitution):
    """`gravity_align_rpy` 参数：**YAML 列表字符串**（launch_ros 会 yaml.safe_load 成 double 数组）。

    取值来自 `_urdf_livox_mount_rpy_deg()`（= URDF），不是这里写的常数 —— 这一层只是把
    "URDF 里的安装关节"翻译成 small_point_lio 的参数格式，**不含任何手填数值**。
    """

    def perform(self, context):
        v = _urdf_livox_mount_rpy_deg(context)
        return '[%s]' % ', '.join(repr(float(x)) for x in v)

    def describe(self):
        return '%s()' % type(self).__name__


#: 各模型 **base_link 原点离地高度**（m）—— E1b `gravity_align_h` 里**唯一不是 URDF 能直接给**的量。
#: 轮子/车体几何都在 URDF 里，但"URDF 摆到 Gazebo 地面上时 base_link 原点离地多高"= 轮半径 +
#: 轮心高度（以及轮胎下沉，见下）⇒ 保留一张**小的、逐台有证据**的表，作为先验。
#: `_gravity_align_h()` = 本表 + **解析出的 livox_z**（后者随 URDF 自动变，不再是手填常数）。
#: 证据（全部来自本仓文件）：
#:   · robot11 0.102499：`urdf/sentry_robot_robot11_sim.xacro` 的「地面平面（body 系）
#:     z = -0.102499」（轮 r=0.058、轮心 z=-0.044502 ⇒ 0.044502+0.058=0.102502，与 -0.102499
#:     差 3 µm = mesh 离散误差）；`robot11_weld_chassis.py` 合成刚体自检同样报“最低点 -0.10250 m”。
#:   · hzmirm 0.0：`base_to_wheel_*` 的 origin z=0.08、轮 cylinder 半径=0.08 ⇒ 轮底 = base_link z=0。
#:   · 默认模型 0.06：`radius_wheel=0.06`、`base_to_wheel*` origin z=0 ⇒ 轮底 z=-0.06。
#: ⚠️ 与实物/Gazebo 的差（轮胎下沉）不在这张表里：默认模型 linefit 的 0.226 vs 0.235 就是 ~9 mm
#:    下沉；robot11 的 0.2595 与几何 0.259527 差 0.03 mm（几乎无下沉）。运行时由节点初始化时的
#:    **地面拟合互检**负责（|h_meas−h_urdf| ≥0.03/0.05 m ⇒ WARN/ERROR，见契约 v3 §4.3 与
#:    `small_point_lio/src/gravity_align_ground.cpp`）；本 launch 只提供先验，不重复那段逻辑。
_HZMI_BASE_LINK_HEIGHT_M = {'robot11': 0.102499, 'hzmirm': 0.0, '': 0.06, 'chassis': 0.098}

#: 出生高度在"落定高度"之上再加的余量（m）。为什么不是 0：`spawn_entity.py` 把模型按**几何**
#: 摆到 `base_link_height + margin`，留 1 mm 让接触在第一个物理步里就解出来，而不是一出生就
#: 穿透地面（穿透会弹一下，等于又制造了一个小下落）。为什么不是 0.2（原值）：见 `_SpawnZForRobot`。
_HZMI_SPAWN_Z_MARGIN_M = 0.001

#: `floor z == 0` 的标定世界（`docs/worlds.md` §3：底板顶面 z=-1.6413436 m == world z 0）。
#: 只有这些 world 才把 spawn_z 改成"落定高度"；别处（RMUC/RMUL 2024 等）保持 world 配置的 z。
#: ⚠️ `get_world_config()` 的 z **不动**：它是 `map_asset_guard.WORLD_SPAWN` 的镜像源，也是既有
#: 存档 sidecar 的 `spawn_pose.z` 比对基准 ⇒ 改它会让既有 RMUL2026/RMUC2026 存档全部 `refused_spawn`。
_HZMI_SPAWN_AT_SETTLED_WORLDS = ('RMUC2026', 'RMUL2026', 'RMUC2027', 'RMUL2027')

#: 各 world **出生点脚下**的地面高度（world 系, m）。2026 两个 world 的出生点在 z=0 的地板上；
#: 2027 两个的出生候选落在**局部抬高**的地面上（`docs/worlds_2027.md` §6.2 / §9.4 的落板实测）：
#:   · RMUC2027 (5.90, 2.72)：地面 **+0.030 m**（0.2 m 方块落到底面 +0.0299）
#:   · RMUL2027 (−0.85, +0.05)：地面 **+0.010 m**（10 mm 中央垫高层）
#: 不含这一项 ⇒ spawn_z 会把车**埋进**这 1–3 cm 的地面里（1992.6 的物理步会把它弹出来 = 又制造
#: 了一次小下落，正是 `_SpawnZForRobot` 要消掉的东西）。默认值表里没有的 world ⇒ 0.0（= 旧行为）。
_HZMI_SPAWN_GROUND_Z = {'RMUC2026': 0.0, 'RMUL2026': 0.0, 'RMUC2027': 0.030, 'RMUL2027': 0.010}

#: **每个 world 的 mapper 参数槽**（2026-10-29，meas §45.2 / §46.3）。
#: 为什么需要它：`slam_toolbox` 的 `minimum_travel_distance=0.2` 是为 2026 场地调出来的
#: （`docs/slam_toolbox_tuning.md`），但 2027 的**格栅围栏**（2 m 立柱 + 3 根 5 cm 横杆）在
#: "上次修正 + 里程计"先验下**沿栅栏方向没有约束**：karto 只在 ±0.5 m/±20° 的窗口里匹配最近
#: ~10 个节点（4 Hz ⇒ 0.5–0.8 m 基线），0.2 m 的节点间距让基线短到贴着同一段栅栏 ⇒
#: 每帧允许的 0.1–0.2 m 滑动被下一帧继承，`map→base` 最终跑掉 2.19 m/28.4°（§45.2c 的 A 档）。
#: §46.3 先把节点间距放到 0.6 m/0.5 rad（G 档），位置误差回到 0.047 m 中位（0.158 max）。
#:
#: ★ 2026-10-30（meas §48）：用户要求"改参数试一试"**弱回环** ⇒ 以同一条 bag / 同一个节点做
#:   确定性 A/B（B1 = §46.3 的 0.6/0.5 现状 vs C2 = candidate）。**C2 赢**（10 项，见下）：
#:   0.6/0.5 → 0.5/0.3 节点密度 + 回环搜索窗 3→15 m、链 10→5、回环细匹配 0.45→0.60、
#:   顺序细匹配 0.1→0.3、scan_buffer 10→20、correlation 窗 0.5→0.3、loop 搜索窗 8→5 m、
#:   map_update_interval 5.0→1.5。实测：POS p90 0.156→0.141、max 0.158→0.143、刚性
#:   0.085→0.069 m、YAW max 5.11→4.68°；2D 图占用格 371→457、GT 墙召回 19.3→23.5%、
#:   STL 边沿覆盖 11.1→14.0%（POS 中位 0.046→0.051 m 是唯一变差项，+5 mm）。
#: ★ 任务书里的 `loop_search_space_resolution: 0.1` **没有采纳**：karto 2.6.10 要求
#:   smear_deviation ∈ [0.5·resolution, 10·resolution]，0.1 + 0.03 会在节点构造时 throw
#:   "Smear deviation too small" 直接 abort（§48 的 C1 档）。补 0.06 可跑（C3 档），但与 0.05
#:   逐字节同结果 ⇒ 保留参数文件的 0.05（不引入第 11 个改动）。
#: ★ 默认**只对 2027 生效**；2026 不在表里 ⇒ 不传任何覆盖 ⇒ 参数文件 + 节点构造**逐字节不变**。
#: ★ 仍**不**采用 §45.2c H 档的 `odom_frame:=odom_level`：那会让 slam_toolbox 发 map→odom_level，
#:   与静态边 odom→odom_level 冲突（两个父节点，§45.7#2）。
_MAPPER_2027_SLOT = {
    # 节点密度（§46.3 的 0.6/0.5 → candidate 的 0.5/0.3）
    'minimum_travel_distance': 0.5,
    'minimum_travel_heading': 0.3,
    # 回环：搜索半径 / 链长 / 细匹配门（§48 实测：本 bag 无真回环 ⇒ 未触发，只验证了不崩）
    'loop_search_maximum_distance': 15.0,
    'loop_match_minimum_chain_size': 5,
    'loop_match_minimum_response_fine': 0.6,
    'loop_search_space_dimension': 5.0,
    # 顺序匹配：缓冲区 / 细匹配门 / 相关搜索窗（§48 的实测差别主要来自这三项 + 节点密度）
    'scan_buffer_size': 20,
    'link_match_minimum_response_fine': 0.3,
    'correlation_search_space_dimension': 0.3,
    # 图刷新（5.0 → 1.5 s；CPU 无 measurable 变化，见 §48）
    'map_update_interval': 1.5,
    # ★ 2026-10-30（§49 实测）：**纯 LIO odom 模式（use_scan_matching/do_loop_closing=false）
    #   会累积 LIO 漂移**（绕大圈地图整体漂），已**恢复**扫描匹配 + 回环（= 参数文件默认 true，
    #   所以这里不再写这两键）。回环三件套的调参仍是 §48 的 A/B 赢家。
}
_MAPPER_PARAMS_BY_WORLD = {
    'RMUC2027': dict(_MAPPER_2027_SLOT),
    'RMUL2027': dict(_MAPPER_2027_SLOT),
}


class _SpawnZForRobot(Substitution):
    """`rm_simulation.launch.py` 的 `spawn_z`：**该模型落定时的 base_link 高度 + 1 mm**。

    ★ 2026-10-21 新增（契约 §4.13.5 / measurements §32）。动机：
      `rm_simulation.launch.py::get_world_config()` 的 `z=0.2` 对所有模型/所有 world 都是同一个
      常数，而三个模型的落定高度各不相同（robot11 0.1025 / hzmirm 0.0 / 默认 0.06）⇒ 车一出生
      就自由落体（robot11 9.75 cm，约 1.8 s），而 LIO 的初始化**不看车停没停**：
        · `pointlio` 在首帧后 **0.5 s** 就 `Set_init`（车还在下沉）⇒ odom 的 z 锚点低 6.5 cm；
        · `small_point_lio` 的 200 帧 IMU 门在 2.0 s（车 1.7 s 落定），但它的初始化地图会吞进
          整段下沉过程的点云 ⇒ 靠 §30 的落定门 + 初始化地图口径才兜住。
      直接从**出生高度**上消掉这个下落 ⇒ 两个 LIO 都在静止的车上初始化，锚点确定性 = URDF。
    ⚠️ 未知 robot / 未标定 world ⇒ 返回 ''（= 回落到 world 配置的 z，逐字节回到改造前）。
    """

    def perform(self, context):
        world = (LaunchConfiguration('world').perform(context) or '').strip()
        if world not in _HZMI_SPAWN_AT_SETTLED_WORLDS:
            return ''
        robot = (LaunchConfiguration('robot').perform(context) or '').strip()
        off = _HZMI_BASE_LINK_HEIGHT_M.get(robot)
        if off is None:
            return ''
        ground = _HZMI_SPAWN_GROUND_Z.get(world, 0.0)
        return '%.6f' % (ground + off + _HZMI_SPAWN_Z_MARGIN_M)

    def describe(self):
        return '%s(settled_worlds=%s, margin=%.3f)' % (
            type(self).__name__, ','.join(_HZMI_SPAWN_AT_SETTLED_WORLDS), _HZMI_SPAWN_Z_MARGIN_M)


def _gravity_align_h_table(context):
    """**旧表**推出的 h（解析失败时的回退；数值与 1b5db4b 的 `_gravity_align_h` 逐位相同）。"""
    robot = _known_robot(context)
    off = _HZMI_BASE_LINK_HEIGHT_M.get(robot)
    if off is None:
        raise RuntimeError(
            "[launch] gravity_align_h 缺 robot:=%r 的**地面偏移**（base_link 原点离地）：请把该模型"
            "加进 _HZMI_BASE_LINK_HEIGHT_M（用轮半径+轮心高度从它的 URDF 推，**不要**手填一个凑数的值）"
            % robot)
    return round(off + _urdf_livox_mount_table(context)['livox_z'], 9)


def _gravity_align_h(context):
    """传感器（`livox_frame` 原点）离地高度 h（米）—— E1b `gravity_align_h` 的先验。

    h = **base_link 原点离地高度**（`_HZMI_BASE_LINK_HEIGHT_M`：URDF 给不了的那一个量，逐台有证据）
      + **livox_frame 原点在 base_link 里的 z**（**解析**出来的 T(base_link←livox_frame)，随 URDF 变）

    逐模型（默认姿态）：
      · `robot:=robot11`：0.102499 + 0.15702816968305 = **0.259527 m**
        （与 linefit 的 `sensor_height: 0.2595` 交叉一致；`sensor` 档点云真的在传感器系）
      · `robot:=hzmirm`（云台 pitch=0）：0.0 + (0.3+0.3+0.2·cos(pitch)) = **0.800000 m**
        （= linefit 的 0.80；解析器会自己走 base→turret→head→lidar→livox 的关节链）
      · 默认模型（`robot:=''`）：0.06 + 0.175 = **0.235000 m**
        （linefit 的 `sensor_height: 0.226` 是 Gazebo 实测值 = 轮胎下沉 ~9 mm；URDF 几何值是 0.235）

    ⚠️ 这里只回答"URDF 说雷达在哪"，**不是**实测值。`livox_raise_m` 已在 2026-10-21 从 launch
    删除（冻结 0；xacro 仍保留同名 arg，默认 0 ⇒ 默认生成的 URDF 逐字节不变）。若要复现 B 方案，
    只能改 scratch 生成器/xacro；同时 linefit 的 `sensor_height` 必须手工同步（本 launch 不替改）。
    """
    robot = _known_robot(context)
    off = _HZMI_BASE_LINK_HEIGHT_M.get(robot)
    if off is None:
        raise RuntimeError(
            "[launch] gravity_align_h 缺 robot:=%r 的**地面偏移**（base_link 原点离地）：请把该模型"
            "加进 _HZMI_BASE_LINK_HEIGHT_M（用轮半径+轮心高度从它的 URDF 推，**不要**手填一个凑数的值）"
            % robot)
    parsed = _parsed_livox_mount(context)
    if parsed is not None:
        return round(off + parsed['livox_z'], 9)
    return _gravity_align_h_table(context)


class _GravityAlignH(Substitution):
    """`gravity_align_h` 参数：标量（米）= 地面偏移表 + **解析出的 livox_z**（不是常数）。"""

    def perform(self, context):
        return repr(float(_gravity_align_h(context)))

    def describe(self):
        return '%s()' % type(self).__name__


class _MountExtrinsic(Substitution):
    """LIO 的 `extrinsic_T` / `extrinsic_R`（= T(imu←livox)），**从这次 spawn 的 URDF 解析**。

    为什么要由 launch 传（契约 §4.12）：按实车约定，`base_link→livox_frame` 的 rpy = 0，
    倾角只存在于 `livox_frame→imu_link` 上 ⇒ 点云是**水平**的、IMU 系是**斜**的，
    两者之间那 30° 必须由 LIO 的外参吸收（`p_imu = extrinsic_R·p_lidar + extrinsic_T`）。
    三份 LIO 配置里的 `extrinsic_R: identity` 现在是**非 robot11 槽位的默认值**；
    robot11 由这里覆盖成 `Rx(+30°)`（= 倾角逆矩阵，行主序 9 个数），`extrinsic_T` 仍是
    `[0,0,0.05]`（两个系共同的 z 方向偏 5 cm，与改动前逐位相同）。

    ⚠️ 与 `_LioAdapterExtrinsic` 的区别：那个是 **T(imu←base_link)**（adapter 用来把
    LIO 的 body 位姿换成 base_link 位姿）；这个是 **T(imu←livox_frame)**（喂给估计器）。
    """

    def __init__(self, which):
        super().__init__()
        self.__which = which

    def perform(self, context):
        parsed = _parsed_livox_mount(context)
        if parsed is not None and parsed.get('extrinsic_R') is not None:
            xyz, rot9 = parsed['extrinsic_xyz'], parsed['extrinsic_R']
        else:
            # 解析失败（已知模型）⇒ 退回"无旋转 + (0,0,0.05)"并 WARN（= 改动前那份配置的值）
            print('[bringup_sim][WARN] 解析器没拿到 T(imu←livox)（%s）⇒ LIO 外参退回 '
                  'extrinsic_T=[0,0,0.05]、extrinsic_R=I（robot11 会少 30° 补偿！）'
                  % (parsed or {}).get('imu_error'), flush=True)
            xyz, rot9 = [0.0, 0.0, 0.05], [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
        v = xyz if self.__which == 'xyz' else rot9
        return '[%s]' % ', '.join(repr(float(x)) for x in v)

    def describe(self):
        return '%s(%s)' % (type(self).__name__, self.__which)


# =============================================================================
# ★ 2026-10-27（契约 §4.12.5）：**每个 LIO 后端真正读取的外参键名**（唯一一张表）
# -----------------------------------------------------------------------------
#   槽位              键名                                        读取处（file:line）
#   fast_lio          `mapping.extrinsic_T` / `mapping.extrinsic_R`
#                     src/rm_localization/rm_localization/FAST_LIO/src/laserMapping.cpp:834–835（declare）、
#                     870–871（get）
#   point_lio         `mapping.extrinsic_T` / `mapping.extrinsic_R`
#                     src/rm_localization/rm_localization/point_lio/src/parameters.cpp:179–183
#   small_point_lio   `extrinsic_T` / `extrinsic_R`（**顶层**）
#                     src/rm_localization/rm_localization/small_point_lio/src/small_point_lio/parameters.cpp:110–116
#
# 为什么要有这张表：2026-10-27 之前 launch 给三个槽位**都**传顶层 `extrinsic_T/R` ——
# SPL 读顶层（对），fastlio/pointlio 读 `mapping.*`（**死键**）⇒ robot11 的 +30° 静默丢失，
# 运行期 pointlio `mapping.extrinsic_R = I`（measurements §34.3#4 实测）。
# 现在：① 参数字典（`_lio_extrinsic_params`）与 ② 运行期断言
# （`_lio_extrinsic_check_params` → `rm_utils/lio_extrinsic_receipt.py`）**都从这张表派生**
# ⇒ 键名只有一处可改，不会再出现"launch 传了键、节点不读"。
_LIO_EXTRINSIC_KEYS = {
    'fastlio': ('mapping.extrinsic_T', 'mapping.extrinsic_R'),
    'pointlio': ('mapping.extrinsic_T', 'mapping.extrinsic_R'),
    'small_point_lio': ('extrinsic_T', 'extrinsic_R'),
}

#: LIO 节点名（launch 的 `name=` / 源码里的 `Node("...")`）—— 断言节点按名字找参数服务。
_LIO_NODE_NAMES = {
    'fastlio': '/laser_mapping',        # FAST_LIO laserMapping.cpp：`Node("laser_mapping", ...)`
    'pointlio': '/laserMapping',        # 本 launch 给 point_lio 的 `name='laserMapping'`
    'small_point_lio': '/small_point_lio',
}


def _extrinsic_namespace(key):
    """参数键 → 命名空间（`mapping.extrinsic_R` → `mapping`；`extrinsic_R` → ``）。"""
    return key.rsplit('.', 1)[0] if '.' in key else ''


def _lio_extrinsic_params(lio):
    """该槽位的外参参数字典：键名来自 `_LIO_EXTRINSIC_KEYS`，值来自 URDF 解析。

    值本身是 Substitution（惰性求值）⇒ 只有这个槽位真的被选时才展开 xacro。
    """
    key_T, key_R = _LIO_EXTRINSIC_KEYS[lio]
    return {key_T: [_MountExtrinsic('xyz')], key_R: [_MountExtrinsic('rot')]}


def _lio_extrinsic_check_params(lio):
    """该槽位的运行期断言参数（交给 `rm_utils/lio_extrinsic_receipt.py`）。

    `target_node` / `param_prefix` 与 `_lio_extrinsic_params` **同源** ⇒ 断言检查的就是
    launch 写进节点的那两个键；`expected_*` 也是同一份 URDF 解析结果。
    """
    key_T, _ = _LIO_EXTRINSIC_KEYS[lio]
    return {
        'target_node': _LIO_NODE_NAMES[lio],
        'param_prefix': _extrinsic_namespace(key_T),
        'expected_T': [_MountExtrinsic('xyz')],
        'expected_R': [_MountExtrinsic('rot')],
        'timeout_s': 90.0,
        'tol': 1e-9,
        'strict': True,
    }


def _lio_extrinsic_receipt(context):
    """`[lio_extrinsic]` t=0 收据：把"这个 LIO 读哪两个键、期望值、谁断言"写死（一行）。"""
    lio = _Nav2ParamsForSlot._cfg(context, 'lio') or 'fastlio'
    if lio not in _LIO_EXTRINSIC_KEYS:
        return None
    key_T, key_R = _LIO_EXTRINSIC_KEYS[lio]
    parsed = _parsed_livox_mount(context)
    if parsed is not None and parsed.get('extrinsic_R') is not None:
        xyz, rot9 = parsed['extrinsic_xyz'], parsed['extrinsic_R']
        src = parsed.get('source', '?')
    else:
        xyz, rot9 = [0.0, 0.0, 0.05], [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
        src = '**FALLBACK**（URDF 解析失败，见上面的 WARN）'
    return ('[lio_extrinsic] lio=%s ⇒ 该后端只读 `%s` / `%s`；expected（来源 = %s）'
            'T=[%s]、R=[%s]（行主序）；运行期断言 = rm_utils/lio_extrinsic_receipt.py '
            '（node=%s，读回**生效值**；不一致/死键 ⇒ ERROR + exit 1；契约 §4.12.5）'
            % (lio, key_T, key_R, src,
               ', '.join('%.9f' % float(x) for x in xyz),
               ', '.join('%.9f' % float(x) for x in rot9),
               _LIO_NODE_NAMES[lio]))


class _LioExtrinsicReceipt(Substitution):
    """`LogInfo` 的消息体（惰性求值 ⇒ `--show-args` 不执行、不读参数）。"""

    def perform(self, context):
        return _lio_extrinsic_receipt(context)

    def describe(self):
        return '%s()' % type(self).__name__


class _LioAdapterExtrinsic(Substitution):
    """`lio_tf_adapter` 的 `xyz`/`rpy` = **T(imu_link ← base_link)**，**从这次 spawn 的 xacro 解析**。

    为什么是 imu_link 而不是 livox_frame：三份 LIO 配置的 `extrinsic_T=[0,0,0.05]` 把 livox 原点
    搬到 IMU 系，估计器状态是 **odom←IMU body**；适配器的语义 `t_out = t_lio + q_lio·t_offset`
    要求 t_offset 就是"base_link 原点在 body(=imu_link) 系里的位置" ⇒ 含那 0.05 m。

    ★ 2026-10-21：不再按"三个槽位各一条规则"手写。`_parsed_livox_mount()` 沿
      `base_link → livox_frame → imu_link` 的 **fixed 关节链**合成 T(base←imu)，再取逆得到
      T(imu←base)（xyz = −Rᵀ·p，rpy = Rᵀ 的 rpy）⇒ 云台转动/URDF 改几何都会自动流到这里。
      旧规则表（`_adapter_table`）只在解析失败时回退（已打 WARN）；两边数值在 1b5db4b 的所有
      槽位/挂法上逐位一致（见 docs/frame_contract_v3_measurements.md §10）。
    """

    def __init__(self, which):
        super().__init__()
        self.__which = which

    def perform(self, context):
        robot = _known_robot(context)   # robot 未登记 ⇒ 硬报错（与 _urdf_livox_mount_rpy_deg 同一条）
        parsed = _parsed_livox_mount(context)
        if parsed is not None and parsed.get('adapter_xyz') is not None:
            xyz, rpy = parsed['adapter_xyz'], parsed['adapter_rpy']
        else:
            xyz, rpy = _adapter_table(context)      # 解析失败/imu_link 不在链上 ⇒ 旧表 + WARN 已打过
        _assert_radians('lio_tf_adapter 的 rpy 参数（T(imu<-base_link)）', rpy,
                        'robot=%r which=%s' % (robot, self.__which))
        v = xyz if self.__which == 'xyz' else rpy
        return '[%s]' % ', '.join(repr(float(x)) for x in v)

    def describe(self):
        return '%s(%s)' % (type(self).__name__, self.__which)


class _LioAdapterRobot11(Substitution):
    """把 robot11 的杆臂算成一段 **YAML 列表字符串**（launch_ros 会对 Substitution 的求值结果
    做 yaml.safe_load ⇒ 正好还原成 double 数组；见 launch_ros/utilities/evaluate_parameters.py）。

    ★ 2026-10-21：数值来自 `_parsed_livox_mount()`（展开这次真 spawn 的 xacro → fixed 关节链），
    不再来自倾斜轴规则表（倾角 = 上游 URDF 烘进生成物 xacro 的值）；旧表（`_adapter_table`）
    只在解析失败时回退 + WARN。

    惰性：只有 `robot:=robot11` 且 LIO 不是 none/cartographer/small_point_lio 时才会被求值。
    """

    def __init__(self, which):
        super().__init__()
        self.__which = which

    def perform(self, context):
        parsed = _parsed_livox_mount(context)
        if parsed is not None and parsed.get('adapter_xyz') is not None:
            xyz, rpy = parsed['adapter_xyz'], parsed['adapter_rpy']
        else:
            xyz, rpy = _adapter_table(context)
        _assert_radians('lio_tf_adapter 的 rpy 参数（T(imu<-base_link)）', rpy,
                        'robot=robot11 which=%s' % self.__which)
        v = xyz if self.__which == 'xyz' else rpy
        return '[%s]' % ', '.join(repr(float(x)) for x in v)

    def describe(self):
        return '%s(%s)' % (type(self).__name__, self.__which)


class _Nav2ParamsForSlot(Substitution):
    """nav2 的**公共段**参数文件：按槽位把覆盖层**深合并**进公共段。

    为什么用"运行时合并"而不是多加一份参数文件：`bringup_rm_navigation.py` 只认三个槽
    （params_file / planner / controller），三份都被占满了；而 `src/rm_nav/rm_navigation/**/params`
    是别的任务的目录（本主题禁改）。⇒ 在**我们自己的 launch** 里把覆盖层深合并到公共段之上，
    写成一份临时 YAML 再传下去。

    覆盖层（**全部 opt-in，逐个带命中条件**；一个都不命中 ⇒ 原样返回公共段路径、不写临时文件
    ⇒ 行为与以前逐字节一致）：
      · `robot:=robot11`        → config/nav2_params_sim_robot11_costmap.yaml（代价图几何）
      · `global_obstacle:=scan` → config/nav2_params_sim_global_scan_obstacle.yaml
                                  （全局 2D scan 层的 min_obstacle_height；根因见
                                   docs/frame_contract_v3_measurements.md §15）
      · `scan_band_min != 0.0` + local 2D scan 源
                                → config/nav2_params_sim_local_scan_band.yaml
                                  （**局部** 2D scan 层高度带下界的小负余量；§26。默认 −0.05，
                                   回滚 = `scan_band_min:=0.0` ⇒ 本层不命中，逐字节回到改动前）
    合并是**深**的（只覆盖叶子键）⇒ 公共段里其它一切保持不变；临时文件落在 `$ROS_LOG_DIR`。

    ★ 2026-10-20：覆盖层条目可以是 3 元组 `(tag, path, predicate)`，也可以是 4 元组
      `(tag, path, predicate, bindings)`。`bindings` = `((点分叶子键, Substitution), ...)`：
      在合并之前把该覆盖层里的这个叶子键的值**替换成 launch 参数求值后的数**（YAML 解析，
      不是字符串）⇒ 同一份覆盖文件可以被一个 launch 参数驱动（`scan_band_min`），
      且 `0.0` 时由 predicate 整个跳过（= 逐字节回滚，不留下显式的 0.0 键）。
    """

    def __init__(self, base_path, layers=()):
        """@param layers ((tag, override_path, predicate(context)->bool[, bindings]), ...)；按顺序合并。"""
        super().__init__()
        self.__base = base_path
        norm = []
        for layer in layers:
            if len(layer) == 4:
                tag, path, pred, bindings = layer
            else:
                tag, path, pred = layer
                bindings = ()
            norm.append((tag, path, pred, tuple(bindings)))
        self.__layers = tuple(norm)

    @staticmethod
    def _cfg(context, name, default=''):
        """读 launch 配置（**容错**）：还没声明/取不到 ⇒ 返回 default（不抛 SubstitutionFailure）。"""
        try:
            return str(context.launch_configurations.get(name, default)).strip()
        except Exception:                                             # noqa: BLE001
            return default

    def perform(self, context):
        import tempfile

        import yaml as _yaml
        active = []
        for tag, path, pred, bindings in self.__layers:
            if not pred(context):
                continue
            if not os.path.isfile(path):
                raise RuntimeError('[launch] %s 的 nav2 覆盖层不在：%s' % (tag, path))
            active.append((tag, path, bindings))
        if not active:
            return self.__base
        with open(self.__base) as f:
            base = _yaml.safe_load(f)

        def deep_merge(dst, src):
            for k, v in src.items():
                if isinstance(v, dict) and isinstance(dst.get(k), dict):
                    deep_merge(dst[k], v)
                else:
                    dst[k] = v

        def bind(overlay, dotted, value):
            """把覆盖层里的点分叶子键设成 value（覆盖文件只提供**形状/默认值**的兜底）。"""
            node = overlay
            parts = dotted.split('.')
            for p in parts[:-1]:
                node = node.setdefault(p, {})
            node[parts[-1]] = value

        for _tag, path, bindings in active:
            with open(path) as f:
                overlay = _yaml.safe_load(f)
            for dotted, subst in bindings:
                # Substitution 求值后是**字符串**，safe_load 回数值（-0.05 ⇒ float，不是 str）
                bind(overlay, dotted, _yaml.safe_load(subst.perform(context)))
            deep_merge(base, overlay)
        out_dir = os.environ.get('ROS_LOG_DIR') or tempfile.gettempdir()
        out = os.path.join(out_dir, 'nav2_params_sim_%s_merged.yaml' %
                           '_'.join(tag for tag, _p, _b in active))
        with open(out, 'w') as f:
            _yaml.safe_dump(base, f, allow_unicode=True, sort_keys=False)
        return out

    def describe(self):
        return '%s(base=%s, layers=%s)' % (
            type(self).__name__, self.__base, [t for t, _p, _f, _b in self.__layers])


# ★ 2026-10-20：局部 2D scan 高度带下界的默认余量 / 合法域（§26，缺陷 "b"）。
#   默认 −0.05 m：§25 的 hybrid 最低波束端点 +0.007 m，距下界只有 7 mm，而 LIO 的 z 漂移是
#   −0.065…−0.077 m ⇒ 余量放到 57 mm。**只允许下调**（[−1.0, 0.0]）：正数会把下界抬高，
#   让更多波束被判出带（正是本修法要防的静默失效）⇒ 直接硬报错，不静默夹紧。
_SCAN_BAND_MIN_DEFAULT = '-0.05'
_SCAN_BAND_MIN_RANGE = (-1.0, 0.0)


def _scan_band_min_value(context):
    """求值 `scan_band_min`（float，米）；非法值**硬报错**（不静默回退）。"""
    raw = _Nav2ParamsForSlot._cfg(context, 'scan_band_min', _SCAN_BAND_MIN_DEFAULT)
    try:
        value = float(raw)
    except (TypeError, ValueError):
        raise RuntimeError(
            "[launch] scan_band_min:=%r 不是数（局部 2D scan 高度带下界，单位米；"
            "默认 %s，回滚 scan_band_min:=0.0）" % (raw, _SCAN_BAND_MIN_DEFAULT))
    if not (_SCAN_BAND_MIN_RANGE[0] <= value <= _SCAN_BAND_MIN_RANGE[1]):
        raise RuntimeError(
            "[launch] scan_band_min:=%r 越界：只允许 [%s, %s]（**只许下调**；正数会把下界抬高、"
            "让更多波束出带 ⇒ 拒绝）。回滚 = scan_band_min:=0.0"
            % (raw, _SCAN_BAND_MIN_RANGE[0], _SCAN_BAND_MIN_RANGE[1]))
    return value


def _scan_band_layer_active(context):
    """覆盖层命中条件：**局部 2D scan 源在用** 且 `scan_band_min != 0.0`。

    · `local_obstacle` 的取值表（navigation_launch.py 的 LOCAL_OBSTACLE_LAYER_TABLE）：
      `scan` / `both` / `stvl_both` 才启用 `obstacle_layer`（2D `/scan`）⇒ 只有这三档命中；
      `cloud` / `stvl` 不用 2D scan 源 ⇒ 不命中（合参文件与改动前逐字节相同）。
    · `0.0` = 显式回滚 ⇒ 不命中 ⇒ 覆盖层根本不参与合并（不是"合并一个 0.0"，是**逐字节**回到
      改动前：文件名/内容都与 §25 的 `nav2_params_sim_robot11_merged.yaml` 一致）。
    """
    if _scan_band_min_value(context) == 0.0:
        return False
    return _effective_local_obstacle(context) in ('scan', 'both', 'stvl_both')


class _SlotSpinSpeedDefault(Substitution):
    """`spin_speed` 的**按槽位**默认值：只有真车 robot11 ⇒ 5.0（有云台补偿），其余 ⇒ 0.0。

    ★ 2026-11-04：原来 `robot11 ⇒ 0.0，其余 ⇒ 5.0`，于是 **chassis / hzmirm 这些仿真底盘
    默认就带 5.0 rad/s 的小陀螺**（≈286°/s）—— 用户实跑时"RViz 里转得飞快"就是这个：
    `fake_vel_transform` 只要看到非零角速度就把底盘钉在 5 rad/s 自转，
    在 gz 里就是原地猛转、看起来像"没动"。仿真空地没有云台，必须直通（0.0）。

    为什么不用裸 PythonExpression：它的求值时机是"声明这条 launch 参数时"，而 `robot` 这条
    参数如果声明得更晚（或来自命令行），那个时刻可能还不在 context 里 ⇒ PythonExpression 会抛
    `SubstitutionFailure`（实测：**整条 launch 起不来**，连默认模型都受影响）。
    这里显式容错：
      · `robot` 已在 context 里（= 声明顺序在前，或命令行给了）⇒ 按槽位给值；
      · 还没有 ⇒ 退回旧默认 5.0（不抛异常；用户仍可显式 `spin_speed:=0.0`）。
    另外 launch 里已把 `robot` 的声明**挪到 spin_speed 之前**，所以正常情况下走第一条分支。
    """

    def perform(self, context):
        try:
            slot = context.launch_configurations.get('robot', '')
        except Exception:                                             # noqa: BLE001
            slot = ''
        # 只有真车 robot11（带云台）需要 5.0 的小陀螺补偿；仿真底盘一律 0.0（角速度直通）
        return '5.0' if str(slot).strip() == 'robot11' else '0.0'

    def describe(self):
        return '%s()' % (type(self).__name__)


def _robot_slot_error(value):
    return RuntimeError(
        "[launch] robot:=%r 不是可用的机器人模型槽位。\n"
        '  可用取值：\n%s\n'
        '  · 留空（默认）＝ 本仓现行模型，行为与以前完全一致；\n'
        '  · robot:=hzmirm  ＝ 用户给的哨兵 URDF 变体（详见 docs/robot_models.md §1–§8）；\n'
        '  · robot:=robot11 ＝ 用户的哨兵 robot11（真 mesh + 真 inertial；§9–§10）。'
        % (value, '\n'.join('      robot:=%-8s → %s' % (k or "''", v[1])
                            for k, v in sorted(_ROBOT_SLOTS.items()))))


class _RobotSlot(Substitution):
    """把 robot 槽位值解析成 urdf/ 下的 xacro 文件名（惰性，选错值给可操作报错）。"""

    def __init__(self, urdf_dir):
        super().__init__()
        self.__urdf_dir = urdf_dir

    def perform(self, context):
        slot = LaunchConfiguration('robot').perform(context).strip()
        if slot not in _ROBOT_SLOTS:
            raise _robot_slot_error(slot)
        return os.path.join(self.__urdf_dir, _ROBOT_SLOTS[slot][0])

    def describe(self):
        return '%s(urdf_dir=%s)' % (type(self).__name__, self.__urdf_dir)


class _RobotXacroCommand(Substitution):
    """拼出 `xacro <模型> xyz:=… rpy:=… [visual_decimated:=…]` 这条命令（惰性）。

    ★ 2026-10-21：参数列表现由 `_robot_xacro_args()` **唯一真源**生成 —— 与 URDF 解析器
    （`_robot_xacro_mappings`）共用同一份 ⇒ "解析的模型" 与 "spawn 的模型" 在参数上不会分叉。
    对 1b5db4b 的所有槽位/挂法/轴，渲染出的字符串**逐字节不变**（含 robot11 的引号规则）。

    ★ 2026-10-27（契约 §4.15）：hzmirm 不再追加 `turret_yaw_deg` / `turret_pitch_deg`
    （云台固定 0/0）、robot11 不再追加 `livox_mount`（只剩 xacro 默认的 `sensor`）⇒ 命令字符串
    各少一个/两个 token，但 xacro 取默认值 = 同一份输出（measurements §38 的 md5 表）。
    """

    def __init__(self, urdf_dir, xyz, rpy):
        super().__init__()
        self.__slot = _RobotSlot(urdf_dir)
        self.__xyz = xyz
        self.__rpy = rpy

    def perform(self, context):
        return _render_robot_xacro_command(context, self.__slot.perform(context),
                                           self.__xyz, self.__rpy)

    def describe(self):
        return '%s(%s)' % (type(self).__name__, self.__slot.describe())


class _RobotSlotFile(Substitution):
    """按 robot 槽位选一个"包 share 下的参数文件"（惰性；缺包/缺文件给可操作报错）。

    与 _PackageShareFile 的区别只有一个：文件名随 robot 槽位变。
    默认槽位返回的路径与改造前**逐字节相同** ⇒ 默认模型读的还是同一份 YAML。
    """

    def __init__(self, package_name, default_rel, alt_rel=None, slot='hzmirm',
                 error_hint='', slot_map=None):
        super().__init__()
        self.__package_name = package_name
        self.__default_rel = tuple(default_rel)
        #: 槽位 → 该槽位要用的文件（`alt_rel`/`slot` 是单槽位的旧用法，保留不动）
        self.__slot_map = {k: tuple(v) for k, v in (slot_map or {}).items()}
        if alt_rel is not None:
            self.__slot_map[slot] = tuple(alt_rel)
        self.__error_hint = error_hint

    def perform(self, context):
        rel = self.__slot_map.get(
            LaunchConfiguration('robot').perform(context).strip(), self.__default_rel)
        try:
            share_dir = get_package_share_directory(self.__package_name)
        except PackageNotFoundError:
            raise RuntimeError("[launch] robot 槽位需要 ROS 包 '%s'，但当前 AMENT_PREFIX_PATH 里没有"
                               '（没构建过，或构建后没有重新 source install/setup.bash）。%s'
                               % (self.__package_name, ('\n  · ' + self.__error_hint)
                                  if self.__error_hint else ''))
        path = os.path.join(share_dir, *rel)
        if not os.path.isfile(path):
            raise RuntimeError('[launch] robot 槽位要的参数文件不在：%s%s'
                               % (path, ('\n  · ' + self.__error_hint) if self.__error_hint else ''))
        return path

    def describe(self):
        return '%s(package=%s, default=%s, slots=%s)' % (
            type(self).__name__, self.__package_name,
            os.path.join(*self.__default_rel),
            {k: os.path.join(*v) for k, v in self.__slot_map.items()})


class _YamlKeysReadout(Substitution):
    """把"参数文件路径"的 substitution 求值后，读出若干键的**生效值**打成一个字符串。

    ★ 2026-10-07 Phase 4（缺陷 ③ 的修法）：上一轮的横幅写死了"linefit 参数**没有**跟着切"，
    而代码里其实**已经切了**（`_RobotSlotFile` 的 slot_map）⇒ 横幅在骗人，用户照它排查就查错方向。
    根因是"横幅说的是**意图**，不是**生效值**"。这里改成：**运行时**把真正要递给节点的那份
    YAML 读出来、把键值打进日志 ⇒ 横幅与"节点实际读到的文件"不可能再分叉
    （真正的节点侧运行期证据仍是 `ros2 param get /ground_segmentation sensor_height`）。
    """

    def __init__(self, path_sub, keys):
        super().__init__()
        self.__sub = path_sub
        self.__keys = tuple(keys)

    def perform(self, context):
        path = self.__sub.perform(context)
        vals = {}
        for line in open(path, encoding='utf-8'):
            line = line.split('#')[0].rstrip()
            if ':' not in line:
                continue
            k, v = line.split(':', 1)
            k, v = k.strip(), v.strip()
            if k in self.__keys:
                vals[k] = v or '""'
        got = ', '.join('%s=%s' % (k, vals.get(k, '?')) for k in self.__keys)
        return '%s  ← %s' % (got, path)

    def describe(self):
        return '%s(keys=%s)' % (type(self).__name__, list(self.__keys))


class _MountReadout(Substitution):
    """robot:=robot11 的**安装方式**在横幅里的收据（静态文本；参数已删除）。

    ★ 2026-10-08：横幅不能写死"livox_frame 的 rpy=0" —— 当时 `robot11_mount:=urdf` 时它是斜的。
    ★ 2026-10-27（契约 §4.15）：`robot11_mount` **已删除**，安装方式只剩一种（= 2026-10-21 起的
    `sensor` 语义，已烘进 xacro 默认值）⇒ 这里不再按参数分支，只把**当前唯一**的语义如实打出来。
    """

    def perform(self, context):
        return ('  · 雷达安装方式 = **实车约定（2026-10-29 起拆成"物理 + 数据帧"两层）**（契约 §4.12.3）：'
                '`base_link→livox_physical` **rpy = −30°**（物理安装姿态，mesh 挂这里 ⇒ **画出来是斜的**），'
                '射线传感器也挂 `livox_physical` ⇒ 插件发 `/livox/lidar_raw`（点表达在**斜**的物理系）；'
                '`livox_cloud_extrinsic` 复刻驱动器 `extrinsic_parameter`：Rx(+30°) 旋正 → `/livox/lidar` '
                '（`frame_id=livox_frame`，`base_link→livox_frame` **rpy=0**，与实车 TF 一致）；'
                '`livox_frame→imu_link` 仍是倾角（IMU 物理上真的斜 30°）+ LIO `extrinsic_R` 由本 launch '
                '从 URDF 解析成 Rx(+30°)（水平点云 → 斜 IMU 系）、`extrinsic_T` = [0,0,0.05]；'
                '⇒ 下游看到的仍是**水平**点云（地面法向 ≈ +z）⇒ linefit 用槽位那份 '
                '（`sensor_height: 0.2595`、`gravity_aligned_frame: ""`）、p2l 用 `target_frame: base_link`。'
                '`base_link→livox_frame` **rpy=0**（与实车 TF 一致，只有平移 0.204443 m）+ 倾角在 '
                '`livox_frame→imu_link`（IMU 物理上真的斜 30°，加速度计感受得到）+ 插件 '
                '`<tilt_rpy>` 把**射线**旋斜、并把**点**旋进**水平**的 `livox_frame`（= 实车驱动器 '
                '`extrinsic_parameter` 只旋点云的语义）+ LIO 的 `extrinsic_R` 由本 launch 从 URDF '
                '解析成 Rx(+30°)（水平点云 → 斜的 IMU 系）、`extrinsic_T` 仍是 [0,0,0.05]。'
                '⇒ 点云在 `livox_frame` 里**水平**（地面法向 ≈ +z）⇒ linefit 用槽位那份 '
                '（`sensor_height: 0.2595`、`gravity_aligned_frame: ""`）、p2l 用 '
                '`target_frame: base_link`（`/scan` 仍在 base_link）。'
                '⚠️ `odom` 仍是 **IMU 系的原始世界**（`fix_gravity_direction` + 初始 R=I）⇒ '
                '`odom→base_link` 仍是 ~+30°；重力对齐由静态边 `odom→odom_level` 负责（契约 §4.11）')

    def describe(self):
        return '%s()' % type(self).__name__


class _SelfMaskReadout(Substitution):
    """自击掩膜参数文件的**生效值**：`enable` + 盒子个数（同一份文件，节点读的就是它）。"""

    def __init__(self, path_sub):
        super().__init__()
        self.__sub = path_sub

    def perform(self, context):
        path = self.__sub.perform(context)
        enable, boxes, radius, zmin = '?', 0, 0.0, None
        acc = None                 # 点表可能跨多行（生成器按 ~98 列折行）⇒ 攒到 ']' 为止
        for raw in open(path, encoding='utf-8'):
            line = raw.split('#')[0]
            if acc is None:
                s = line.strip()
                if s.startswith('self_mask_enable:'):
                    enable = s.split(':', 1)[1].strip()
                elif s.startswith('self_mask_radius_m:'):
                    radius = float(s.split(':', 1)[1])
                elif s.startswith('self_mask_z_min_m:'):
                    zmin = float(s.split(':', 1)[1])
                elif s.startswith('self_mask_boxes:'):
                    acc = s.split(':', 1)[1]
            else:
                acc += ' ' + line.strip()
            if acc is not None and ']' in acc:
                boxes = len([x for x in acc.strip().strip('[]').split(',') if x.strip()])
                acc = None
        return ('self_mask_enable=%s, 近场死区 r<=%.4f m%s, %d 个 collision AABB  ← %s'
                % (enable, radius,
                   ('（z>=%.4f）' % zmin) if zmin is not None else '',
                   int(boxes / 6), path))

    def describe(self):
        return '%s()' % type(self).__name__


# =============================================================================
# `model://` 的本地解析根（2026-10-08 新增）—— 让 `robot:=robot11` **不再需要手工前缀环境变量**
# -----------------------------------------------------------------------------
# 现象（用户 2026-10-07）：「gazebo加载不出来吗，rviz倒是挺好的看着」。
# 机理（取证见 docs/gazebo_gui_troubleshooting.md §3）：
#   ① URDF 里 12 个 `<visual>` 写的是 `package://robot11/meshes/decimated/<link>.stl`；
#   ② sdformat 做 URDF→SDF 时把它**改写成** `model://robot11/meshes/decimated/<link>.stl`；
#   ③ gazebo 的 `model://` 解析根 = `$HOME/.gazebo/models` + `GAZEBO_MODEL_PATH`
#      （后者由 gazebo_ros 的 gzserver/gzclient launch 扫描各包 package.xml 的
#       `<export><gazebo_ros gazebo_model_path=…/></export>` 拼出来）；
#   ④ 本地解析不到 ⇒ `SystemPaths::FindFileURI()` **无条件**回落到在线模型库
#      `ModelDatabase::GetModelPath(uri, /*forceDownload=*/true)` ⇒ `GetModels()` 抢不到后台
#      抓取线程的锁 ⇒ 打印 `Waiting for model database update to complete...` 并**同步阻塞**
#      （实测 stall 48.03 / 76.34 / 99.67 s，三次都是被人打断的，**不设上限**）；
#   ⑤ 网络那一路最后也失败 ⇒ `Visual.cc:2956 No mesh specified` ×24 ⇒ **车在 Gazebo 里没有视觉**
#      （RViz 不受影响：它走 `package://` + ament 索引，根本不经过 gazebo 的 `model://` 解析）。
#
# 修法（本段 = 「启动侧」，与 `package.xml` 的 `<export>` 互为兜底；两条都做，都是纯增量）：
#   把「本次 slot 真的用到的、带 mesh 的包」的 share **父目录**追加进 `GAZEBO_MODEL_PATH`
#   ——因为 `model://<pkg>/meshes/x.stl` 要求某个解析根 R 满足 `R/<pkg>/meshes/x.stl` 存在，
#   而文件在 `<install>/<pkg>/share/<pkg>/meshes/x.stl` ⇒ R = `<install>/<pkg>/share`
#   = `os.path.dirname(get_package_share_directory('<pkg>'))`。
#
# 为什么这样写（每一条都对应一个"不许弄坏别的路径"的约束）：
#   · **惰性**：查包只在 OpaqueFunction 里做（launch 运行期），不选这个槽位就永不执行
#     ⇒ 没构建过 `robot11` 也不会挡住别的槽位，`--show-args` 同样不受影响（与文件顶部
#     `_PackageShareFile` 的"描述构建期陷阱"同一原则）；
#   · **只在该加的时候加**：`_GAZEBO_MODEL_PATH_PKGS` 只登记「`<visual>` 里真有 `package://`
#     mesh」的槽位（默认模型与 hzmirm 全是 box/cylinder ⇒ 0 个，见文档 §3.2）
#     ⇒ 默认模型 / 其它 world 的 `GAZEBO_MODEL_PATH`、日志、时序**一个字节都不动**；
#   · **追加，不覆盖**：用 `AppendEnvironmentVariable`（`os.pathsep` 分隔），用户自己 export 的
#     值原样保留；用户若已经手工 export 过同一个目录（= 文档里那条 workaround），
#     这里认出来就不再重复追加（幂等）；
#   · **落在 gzserver/gzclient 上**：`AppendEnvironmentVariable` 改的是 launch 进程的 `os.environ`，
#     而 gazebo_ros 的 `gzserver.launch.py`/`gzclient.launch.py` 在**被执行时**读
#     `os.environ['GAZEBO_MODEL_PATH']` 并把它拼进 `ExecuteProcess` 的 `additional_env`
#     （`launch/descriptions/executable.py` 用 `copy.deepcopy(context.environment)` 建子进程环境）
#     ⇒ 只要本 Action **排在** include gzserver/gzclient 之前就一定生效（见 ld.add_action 的顺序）。
#   ⚠️ 顺带必须知道：`--show-args` 不执行 Action ⇒ 加了本段后 `--show-args` 的行为与以前逐字相同。
# =============================================================================

#: robot 槽位 → 该槽位需要在 `GAZEBO_MODEL_PATH` 上补解析根的 ROS 包名（只登记真有 mesh 的）。
#: 默认槽位与 hzmirm 都**不在表里** ⇒ 它们的 env 与改造前逐字节相同。
#: hzmi_rm_simulation（world / obstacle 的 `model://…`）**不在表里**：它自己的 package.xml
#: 早就 export 了 `${prefix}/meshes`（改造前就有，本次没动），本来就解析得到。
_GAZEBO_MODEL_PATH_PKGS = {
    'robot11': ('robot11',),        # 12 个 <visual> mesh + 2 个 package:// 引用（文档 §3.2）
}


def _pkg_model_path_exports(share_dir):
    """读出「这个包的**已安装** package.xml 里声明了哪些 gazebo_model_path」（只用于日志）。

    与 gazebo_ros 的 `gazebo_ros_paths.py` 走同一套代码/同一份文件（`catkin_pkg.parse_package`
    + `export.tagname == 'gazebo_ros'` + `${prefix}` 替换），所以日志里说的就是 gzserver/gzclient
    真正会拿到的东西。解析不了就返回 `[]`（= 不声称有）。
    """
    try:
        from catkin_pkg.package import parse_package
        package = parse_package(os.path.join(share_dir, 'package.xml'))
    except Exception:                                             # noqa: BLE001
        return []
    out = []
    for export in package.exports:
        if export.tagname == 'gazebo_ros' and 'gazebo_model_path' in export.attributes:
            out.append(export.attributes['gazebo_model_path'].replace('${prefix}', share_dir))
    return out


def _gazebo_model_path_setup(context):
    """按 `robot` 槽位把 `model://` 的本地解析根**追加**进 `GAZEBO_MODEL_PATH`（纯增量、惰性）。

    返回 launch Action 列表（OpaqueFunction 的约定）；不需要时返回 `[]`（= 什么都不做）。
    失败一律"降级为警告"，绝不 raise —— 解析根缺失只会让 mesh 加载退回旧行为（卡 + 没视觉），
    不该让整条 launch 起不来。

    ⚠️ 为什么**不**因为"包自己 export 了"就跳过追加（两条腿都要）：本函数跑在 gzserver/gzclient
       被 include **之前**，此刻 `os.environ` 里还**没有** gazebo_ros 扫出来的那些 export 项
       （那是 gzserver.launch.py 执行时才现算的）⇒ "包 export 在不在"这件事此刻无法从 env 判定，
       只能自己解析那份 package.xml；一旦那份 manifest 是旧的/解析不了，跳过就等于没修。
       所以默认**无条件追加**（只对"用户自己已经 export 过同一个目录"做幂等），
       包 export 那条只作为**其它 gazebo 入口**（裸 gzserver/gzclient、gz sim）的兜底。
    """
    slot = context.perform_substitution(LaunchConfiguration('robot')).strip()
    pkgs = _GAZEBO_MODEL_PATH_PKGS.get(slot, ())
    if not pkgs:
        return []                       # 其它槽位：env / 日志 / 时序都不动（逐字节不变）

    cur = os.environ.get('GAZEBO_MODEL_PATH', '')
    cur_items = [p for p in cur.split(os.pathsep) if p]
    added, covered, notes, broken = [], [], [], []
    for pkg in pkgs:
        try:
            share = get_package_share_directory(pkg)
        except PackageNotFoundError:
            broken.append('%s（当前 AMENT_PREFIX_PATH 里没有这个包：没构建过，'
                          '或构建后没重新 source install/setup.bash）' % pkg)
            continue
        share = os.path.abspath(share)
        root = os.path.dirname(share)
        exports = _pkg_model_path_exports(share)
        if exports:
            notes.append('%s 自己的 package.xml 也 export 了 %s（裸 gzserver/gzclient 入口靠它）'
                         % (pkg, '、'.join(exports)))
        # 幂等：用户手工 export 过同一个目录（文档里那条 workaround 的各种写法）、
        # 或上一次同槽位 launch 追加过 ⇒ 不重复追加。
        if any(os.path.realpath(p) == os.path.realpath(root) for p in cur_items):
            covered.append('%s（已在 GAZEBO_MODEL_PATH 里）' % root)
        elif not os.path.isdir(os.path.join(root, pkg)):
            broken.append('%s（%s/ 不存在 ⇒ install/ 不完整，请 colcon build 后重试）'
                          % (root, pkg))
        else:
            added.append(root)

    actions = []
    for why in broken:
        actions.append(LogInfo(msg='[gzmodel] ⚠️ 无法为 robot:=%s 补 model:// 解析根：%s；'
                                   '本次会退回旧行为（gzclient 可能卡在"等在线模型库"、'
                                   '车在 Gazebo 里没有 mesh）。' % (slot, why)))
    if added:
        actions.append(LogInfo(msg='[gzmodel] robot:=%s 需要 %s 的本地解析根：GAZEBO_MODEL_PATH '
                                   '追加 %s（追加，不覆盖原值：%s；有此根后 '
                                   'model://%s/meshes/… 不再回落在线模型库、不再 No mesh specified%s）'
                                   % (slot, '/'.join(pkgs), os.pathsep.join(added),
                                      (cur or '<空>'), pkgs[0],
                                      ('；' + '；'.join(notes)) if notes else '')))
        for root in added:
            actions.append(AppendEnvironmentVariable('GAZEBO_MODEL_PATH', root))
    if covered:
        actions.append(LogInfo(msg='[gzmodel] robot:=%s 的 model:// 解析根已存在（无需追加）：%s%s'
                                   % (slot, '；'.join(covered),
                                      ('；' + '；'.join(notes)) if notes else '')))
    return actions


# =============================================================================
# 「在上次基础上继续建图」= 存档（posegraph / PCD）+ 场地隔离守卫
# -----------------------------------------------------------------------------
# 用户需求原话：「能不能就是我在上次基础上继续建，手动指定一个地图名字去覆盖之类的」
#              「以后换地图换场地会不会有干扰」
#
# ① 续建机制（slam_toolbox 原生能力，我们只是把它接上）：
#      · 存档 = `<map_dir>/<name>.posegraph` + `.data`（`/slam_toolbox/serialize_map` 写出，
#        见 slam_toolbox/include/slam_toolbox/serialization.hpp:44-45）；
#      · 续建 = 给 slam_toolbox 传 `map_file_name=<base>`：节点起来时
#        `loadPoseGraphByParams()`（slam_toolbox_common.cpp:313）会反序列化同一对文件并**接着建**
#        （`map_file_name` 为空 ⇒ 什么都不加载 = 从零建，源码 349 行 `if (!filename.empty())`）；
#      · `map_start_pose` 只在"要反序列化"时有意义：它告诉 slam_toolbox
#        「机器人现在在**这张旧图**的哪个位姿」（START_AT_GIVEN_POSE ⇒ PROCESS_NEAR_REGION）。
#        本工程约定 `map` 系 = 出生点相对系 ⇒ 机器人每次都在出生点重生 ⇒ `[0,0,0]` 对任何 world 都对。
#
# ② 场地隔离（用户的第二个问题，也是最容易"静默毁图"的地方）：
#      存档旁边必须有一份 sidecar `<name>.meta.yaml`（记录 world / spawn / resolution / 写它的版本）。
#      续建前由 `map_asset_guard.py` 核对：world 不同、spawn 不同、或 sidecar 缺失（旧版存档）
#      ⇒ **默认拒绝并终止 launch**，除非显式 `map_allow_world_mismatch:=True`。
#
# ③ 判定放在哪、为什么放这里（"最简可靠"的取舍）：
#      放在 **launch 期**（OpaqueFunction，t=0 执行），而不是"另起一个守卫节点"：
#        · 守卫节点只能"打印/退出"，slam_toolbox 照样会把错的图 load 进来 ⇒ 拦不住；
#        · launch 期判定可以在**构造节点参数之前**决定"传不传 map_file_name"，并且能直接
#          `raise` ⇒ launch 收尾、退出码 1、错误信息完整（与文件顶部 `_PackageShareFile` 同一机制）；
#        · OpaqueFunction 是 Action，`ros2 launch ... --show-args` **不执行** Action
#          ⇒ 存档缺失/不匹配时 `--show-args` 依然正常（这一点已实测，见 docs/continue_mapping.md）。
#      副作用（有意的）：判定与"续建/从零"横幅在 t=0 就打印，而不是等 4 s 后 slam_toolbox 起来；
#      节点本身仍在 4 s 起（TimerAction 由 OpaqueFunction 内部返回，时序与原来逐字节一致）。
# =============================================================================

# 惰性加载守卫模块（模块本体已移到 rm_utils：share/rm_utils/scripts/map_asset_guard.py，
# 与 cloud_accumulator、tools/scripts/mapping/map_archive.sh 共用同一份判定）
_MAP_GUARD_CACHE = {}


def _find_source_pkg_dir(share_dir):
    """从 `share/<pkg>/<sub>/` 里挑一个指向别处的软链，反推**仓库源码里的包目录**。

    为什么需要：`colcon build --symlink-install` 下 share 里的每个文件是**单独**的软链
    （目录本身是真的）⇒ 运行期新建的 `map/<name>.posegraph` 不会自动出现在 share 里。
    这里只用它做**兜底**：从 rm_nav_bringup 的 share 反推 src/，再找同级的 rm_utils
    （与 map_asset_guard.canonical_asset_dir() 同一套判断，忘了重编 rm_utils 也能找到）。
    """
    for sub in ('map', 'PCD', 'launch'):
        d = os.path.join(share_dir, sub)
        try:
            for entry in sorted(os.listdir(d)):
                p = os.path.join(d, entry)
                if os.path.islink(p):
                    real = os.path.realpath(p)
                    # …/src/<pkg>/<sub>/<file> → 上溯两级 = …/src/<pkg>
                    cand = os.path.dirname(os.path.dirname(real))
                    if os.path.isfile(os.path.join(cand, 'package.xml')):
                        return cand
        except OSError:
            continue
    return None


def _load_map_asset_guard():
    if 'mod' in _MAP_GUARD_CACHE:
        return _MAP_GUARD_CACHE['mod']
    cands = []
    try:
        cands.append(os.path.join(get_package_share_directory('rm_utils'),
                                  'scripts', 'map_asset_guard.py'))
    except PackageNotFoundError:
        pass
    try:
        from ament_index_python.packages import get_package_prefix
        cands.append(os.path.join(get_package_prefix('rm_utils'), 'lib', 'rm_utils',
                                  'map_asset_guard.py'))
    except Exception:                                          # noqa: BLE001 - 只是候选路径
        pass
    # 源码树兜底：rm_nav_bringup 的 share 反推 src/ ⇒ 同级 rm_utils
    try:
        src_pkg = _find_source_pkg_dir(get_package_share_directory('rm_nav_bringup'))
        if src_pkg:
            cands.append(os.path.join(os.path.dirname(src_pkg), 'rm_utils', 'rm_utils',
                                      'map_asset_guard.py'))
    except Exception:                                          # noqa: BLE001
        pass
    path = next((p for p in cands if os.path.isfile(p)), None)
    if path is None:
        raise RuntimeError(
            "[launch] 找不到地图存档守卫模块 map_asset_guard.py（试过：%s）\n"
            '  它现在是 rm_utils 包的一部分，安装方式：\n'
            '      colcon build --symlink-install --packages-select rm_utils\n'
            '      source install/setup.bash\n'
            '  （续建 + 场地隔离都靠它，缺了它宁可不起栈，也不要在没有隔离检查的情况下续建。）'
            % ' / '.join(cands))
    import importlib.util
    spec = importlib.util.spec_from_file_location('rm_map_asset_guard', path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    _MAP_GUARD_CACHE['mod'] = mod
    _MAP_GUARD_CACHE['path'] = path
    return mod


def _as_bool(text, what):
    t = str(text).strip().lower()
    if t in ('true', '1', 'yes', 'on'):
        return True
    if t in ('false', '0', 'no', 'off', ''):
        return False
    raise RuntimeError('[launch] 参数 %s 需要 True/False，收到 %r' % (what, text))


def _as_pose3(text, what):
    """把 `map_start_pose`（启动参数是字符串）解析成 [x, y, theta]。"""
    try:
        if isinstance(text, (list, tuple)):
            vals = [float(v) for v in text]
        else:
            import ast
            vals = [float(v) for v in ast.literal_eval(str(text).strip())]
    except Exception as e:
        raise RuntimeError('[launch] 参数 %s 解析失败（要形如 "[0.0, 0.0, 0.0]"）：%s' % (what, e))
    if len(vals) != 3:
        raise RuntimeError('[launch] 参数 %s 需要 3 个数 [x, y, theta]，收到 %r' % (what, text))
    return vals


def _as_float(text, what, default=None):
    """启动参数（字符串）→ float；空串 ⇒ default。"""
    t = str(text).strip()
    if t == '' and default is not None:
        return float(default)
    try:
        return float(t)
    except Exception as e:
        raise RuntimeError('[launch] 参数 %s 需要数字，收到 %r（%s）' % (what, text, e))


def _mapper_resolution(params_yaml, default=0.05):
    """读 slam_toolbox 参数文件里的 resolution（用于与存档 sidecar 比对，只报警不拦）。"""
    try:
        with open(params_yaml, 'r') as f:
            d = yaml.safe_load(f) or {}
        return float(d.get('slam_toolbox', {}).get('ros__parameters', {}).get('resolution', default))
    except Exception:
        return default


def _write_session_state(map_dir_path, payload):
    """把本次会话"存档落在哪、叫什么名字"写到 `<map_dir>/.session.yaml`。

    为什么需要这个文件：`map_archive.sh save` 在**另一个终端**里跑，它必须知道
    「这次 launch 到底用的是什么 map_name / world」。只靠 `ros2 param get` 是不够的：
    从零建图时 slam_toolbox 的 `map_file_name` 是空的（只有续建才有值），默认名
    （map_name 留空 ⇒ 取 world）在运行期完全不可见 ⇒ 会存到错名字上。
    写失败只警告（绝不因为一个记账文件挡住建图）。

    ⚠️ 2026-10-06 事故（存档被写到别人那套会话的名字上）的根因就是**这个文件是可变的**：
    任何后启动的 launch 都会覆盖它，而旧的 `save` 只做了一次 `kill -0 <pid>` 就照用。
    现在的分工是：
      · 本文件 = **次级**证据（还要配"活 launch 进程命令行 / slam_toolbox 的 map_file_name /
        记录的 pid+cmdline+起始时刻"里的至少一条证明，见 map_asset_guard.py::resolve_session）；
      · **活会话的第一手证据 = ROS 图上的播报器**（下面的 `map_session_announcer.py`，
        latched 话题 /map_session/info + 服务 /map_session/query）——
        它由本次 launch 起、随栈一起死，谁也覆盖不了。
    因此这里额外记 `session_id`（与播报器同一份）与 `launch_cmdline`（与活进程 argv 逐项可比）。
    """
    try:
        os.makedirs(map_dir_path, exist_ok=True)
        with open(os.path.join(map_dir_path, '.session.yaml'), 'w') as f:
            yaml.safe_dump(payload, f, allow_unicode=True, sort_keys=False)
        return True
    except Exception as e:                                        # pragma: no cover
        print('[map_archive] ⚠️ 写会话状态失败（不影响建图，但 map_archive.sh save 需要 --name）：%s' % e)
        return False




def _perception_param_subs(rm_nav_bringup_dir):
    """按 robot 槽位选感知参数文件（唯一真源）：linefit/patchwork、可通行性判据、自击掩膜、近地剔除。

    返回 `(segmentation_params, traversability_params_list, self_mask_params, near_ground_params)`；
    元素都是惰性 Substitution 或路径列表，可在 launch 描述构建期安全调用。
    给 bringup_sim 的 robot 收据 LogInfo 与 perception.launch.py 的节点 params 共用。
    """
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
    traversability_params = os.path.join(rm_nav_bringup_dir, 'config', 'traversability_criteria.yaml')
    if os.path.isfile(traversability_params):
        traversability_params_list = [traversability_params]
    else:
        print('[bringup_sim] ⚠ 找不到 %s ⇒ 地面分割节点用内置默认判据（同值）。'
              '请 `colcon build --symlink-install --packages-select rm_nav_bringup` 后重试。'
              % traversability_params)
        traversability_params_list = []
    self_mask_params = _RobotSlotFile(
        'rm_nav_bringup',
        ('config', 'traversability_self_mask.yaml'),
        error_hint='该文件属于 Phase 4 的自击掩膜：'
                   '`colcon build --symlink-install --packages-select rm_nav_bringup` 后重试；'
                   '或删掉 launch 里这一路参数（回到"没有掩膜"的行为）',
        slot_map={'robot11': ('config', 'traversability_self_mask_robot11.yaml'),
                  'chassis': ('config', 'traversability_self_mask_chassis.yaml')})
    near_ground_params = _RobotSlotFile(
        'rm_nav_bringup',
        ('config', 'traversability_near_ground.yaml'),
        error_hint='该文件属于 2026-10-09 的近地剔除：'
                   '`colcon build --symlink-install --packages-select rm_nav_bringup` 后重试；'
                   '或删掉 launch 里这一路参数（回到"没有这一级"的行为）',
        slot_map={'robot11': ('config', 'traversability_near_ground_robot11.yaml')})
    return segmentation_params, traversability_params_list, self_mask_params, near_ground_params


def _lio_param_files(rm_nav_bringup_dir):
    """LIO 槽位的参数文件与 RViz 配置（唯一真源）。

    给 bringup_sim 的 LIO group 与 localization.launch.py 共用。`small_point_lio`
    走 `_PackageShareFile`（惰性 → 没装该包时不选这个槽位也能启动）。
    """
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

    return (fastlio_mid360_params, fastlio_rviz_cfg_dir, pointlio_mid360_params,
            pointlio_rviz_cfg_dir, small_point_lio_params, small_point_lio_rviz_cfg_dir)


def _nav2_param_subs(rm_nav_bringup_dir):
    """nav2 公共段/槽位参数与 map 路径（唯一真源）。

    返回 `(nav2_map_dir, empty_map_dir, nav2_params_dir, nav2_params_file_dir,
    nav2_base_params_for_slot, nav2_params_launch_args)`。
    """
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

    return (nav2_map_dir, empty_map_dir, nav2_params_dir, nav2_params_file_dir,
            nav2_base_params_for_slot, nav2_params_launch_args)


def _slam_toolbox_dirs(rm_nav_bringup_dir):
    """slam_toolbox 的地图名/定位参数文件/建图参数文件（唯一真源）。"""
    world = LaunchConfiguration('world')
    slam_toolbox_map_dir = PathJoinSubstitution([rm_nav_bringup_dir, 'map', world])
    # slam_toolbox 已源码化，参数回归其自身 config/（R1）
    slam_toolbox_localization_file_dir = os.path.join(get_package_share_directory('slam_toolbox'), 'config', 'mapper_params_localization_sim.yaml')
    slam_toolbox_mapping_file_dir = os.path.join(get_package_share_directory('slam_toolbox'), 'config', 'mapper_params_online_async_sim.yaml')

    return slam_toolbox_map_dir, slam_toolbox_localization_file_dir, slam_toolbox_mapping_file_dir


def _localization_param_files(rm_nav_bringup_dir, nav2_params_dir):
    """定位槽位（AMCL/Beluga/Cartographer/ICP 族/scan_context）的资产与参数文件。

    返回 `(beluga_params_file_dir, amcl_init_x, amcl_init_y, carto_pbstream_dir,
    icp_pcd_dir, fastlio_pcd_out, icp_registration_params_dir,
    gicp_registration_params_dir, sc_relocalizer_params)`。
    """
    world = LaunchConfiguration('world')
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

    return (beluga_params_file_dir, amcl_init_x, amcl_init_y, carto_pbstream_dir,
            icp_pcd_dir, fastlio_pcd_out, icp_registration_params_dir,
            gicp_registration_params_dir, sc_relocalizer_params)


def _declare_default_args(defaults):
    """返回一个 OpaqueFunction：只在上下文**尚未**有这些名字时补 `DeclareLaunchArgument`。

    子 launch 的默认值不写成顶层 DeclareLaunchArgument，是为了让 bringup_sim 的
    `ros2 launch ... --show-args` 仍然只列出它自己的参数（单一 arg owner）；单独运行子 launch 时
    这个 OpaqueFunction 会补默认值，从父 launch include 过来时父的参数原样生效。
    """
    def _fn(context):
        return [DeclareLaunchArgument(k, default_value=v)
                for k, v in defaults.items() if k not in context.launch_configurations]
    return OpaqueFunction(function=_fn)
