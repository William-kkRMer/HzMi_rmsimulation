#!/usr/bin/env python3
"""guards.launch.py —— t=0 参数/配置校验（从 bringup_sim.launch.py 拆出，2026-12-23）。

包含：
  · 已删除参数的硬报错（robot11_mount / turret_yaw_deg / turret_pitch_deg）；
  · gravity 契约（6 个旧参数别名、gravity:=lio 的 lio 限制、base 档障碍层强制逐点）；
  · mode/地图契约（mode 必填、nav 档的地图文件必须存在）。

这些校验必须在所有 LaunchArgument 声明之后、任何节点/ Gazebo 之前运行；父 launch 把
它们放在声明区末尾 include 本文件。校验只读上下文里的 launch 参数，不需要自己的声明。
"""
import os
import sys

from launch import LaunchDescription
from launch.actions import OpaqueFunction

_support_dir = os.path.dirname(os.path.abspath(__file__))
if _support_dir not in sys.path:
    sys.path.insert(0, _support_dir)
from launch_support import (  # noqa: E402
    _check_gravity_contract,
    _check_mode_contract,
    _check_removed_launch_args,
)


def generate_launch_description():
    return LaunchDescription([
        OpaqueFunction(function=_check_removed_launch_args),
        OpaqueFunction(function=_check_gravity_contract),
        OpaqueFunction(function=_check_mode_contract),
    ])
