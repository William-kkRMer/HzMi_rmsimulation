#!/usr/bin/env python3
"""启动兜底：等定位就绪后，把 nav2 里没起来的 lifecycle 节点补成 active。

为什么需要它（2026-11-11 实测）：
    仿真启动瞬间 CPU 被 gzserver + zlio + RViz 抢满，
    lifecycle_manager 调 `/smoother_server/change_state` 会超时
    （`failed to send response ... (timeout)`），bringup 就此中断，
    后面的 planner_server 压根没被 configure ⇒
        · /opt_path 一直没有 ⇒ L1 全局 FAILED
        · RViz 里点目标毫无反应（bt_navigator 拿不到 planning action）
    这不是配置错误，是启动竞态。本节点只做「事后补齐」，
    不改任何 nav2 参数，也绝不主动去停别人的节点。

策略：
    1. 等 /localization/odometry 连续有数据 2 s（定位活着）
    2. 每 3 s 查一次**状态**（`/<node>/get_state`）：
       · ACTIVE → 跳过（不再对 active 节点发 configure/activate）
       · UNCONFIGURED → configure → activate
       · INACTIVE → activate
    3. 全部 active 或超过 90 s 后退出（不留后台负担）

★ 2026-12-23：**修一块死掉的功能**。原来 `_try_activate()` 在 timer 回调里调用
  `rclpy.spin_until_future_complete(self, fut)`（嵌套 spin）⇒ 在同一次 `rclpy.spin(node)`
  里根本收不到服务响应 ⇒ `fut.result()` 恒为 None ⇒ 每个节点每 3 s 被重发一次
  configure/activate、却**从来没成功**（日志里只有启动一行，没有 "→ active ✅"），
  并且反复给已 active 的节点发 configure ⇒ 43 条
  `[rcl_lifecycle]: No transition matching configure found for current state active`。
  现在改成纯异步：call_async + 在下一次 tick 里 poll future，且先查 get_state 再决定发什么。
"""

import rclpy
from lifecycle_msgs.msg import State, Transition
from lifecycle_msgs.srv import ChangeState, GetState
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node

# 依赖顺序：后面的节点要求前面的已激活（只决定遍历顺序，实际以查到的状态为准）
NODES = [
    "map_server",
    "controller_server",
    "smoother_server",
    "planner_server",
    "behavior_server",
    "bt_navigator",
    "waypoint_follower",
    "velocity_smoother",
]

GIVE_UP_AFTER_S = 90.0
CALL_TIMEOUT_S = 6.0      # 单个服务调用等这么久还没回来就放弃，下轮重试


class NavLifecycleGuard(Node):
    def __init__(self):
        super().__init__("nav_lifecycle_guard")
        self.declare_parameter("odom_topic", "/localization/odometry")
        self.declare_parameter("settle_s", 2.0)
        self.declare_parameter("first_delay_s", 8.0)
        self.declare_parameter("repair_interval_s", 3.0)
        self.declare_parameter("give_up_after_s", GIVE_UP_AFTER_S)

        odom_topic = self.get_parameter("odom_topic").value
        self.settle_s = float(self.get_parameter("settle_s").value)
        self.first_delay_s = float(self.get_parameter("first_delay_s").value)
        self.repair_interval_s = float(self.get_parameter("repair_interval_s").value)
        self.give_up_after_s = float(self.get_parameter("give_up_after_s").value)

        # ⚠️ 不能叫 _clients：rclpy 的 Node 内部有同名 list，覆盖它会让 create_client 崩
        self._nodes: dict[str, dict[str, object]] = {}
        for name in NODES:
            self._nodes[name] = {
                "get_state": self.create_client(GetState, f"/{name}/get_state"),
                "change": [self.create_client(ChangeState, f"/{name}/change_state")
                           for _ in range(2)],
                "done": False, "last_try": 0.0,
                "busy": False, "since": 0.0, "step": None, "future": None,
            }

        self._odom_ok_since = None
        self._last_odom = None
        self.create_subscription(Odometry, odom_topic, self._on_odom, 10)

        self._t0 = self.get_clock().now()
        self._reported = False
        self.create_timer(0.5, self._tick)
        self.get_logger().info(
            f"[nav_guard] 已启动：等 {odom_topic} 稳定 {self.settle_s:.0f}s 后，"
            f"补齐未激活的 nav2 节点（{self.first_delay_s:.0f}s 后才开始，"
            f"最多等 {self.give_up_after_s:.0f}s）")

    # ---- 定位就绪判定 ----
    def _on_odom(self, _msg):
        now = self.get_clock().now()
        if self._last_odom is None or (now - self._last_odom).nanoseconds > 1_000_000_000:
            self._odom_ok_since = now
        self._last_odom = now

    def _odom_ready(self):
        if self._odom_ok_since is None:
            return False
        age = (self.get_clock().now() - self._odom_ok_since).nanoseconds / 1e9
        return age >= self.settle_s

    def _elapsed(self):
        return (self.get_clock().now() - self._t0).nanoseconds / 1e9

    # ---- 主循环 ----
    def _tick(self):
        elapsed = self._elapsed()
        if not self._odom_ready() or elapsed < self.first_delay_s:
            if elapsed > self.give_up_after_s:
                self.get_logger().warn(
                    "[nav_guard] 定位一直没就绪，放弃补齐（请查 zlio 那一段）")
                raise SystemExit(0)
            return

        pending = [(n, i) for n, i in self._nodes.items() if not i["done"]]
        if not pending:
            if not self._reported:
                self.get_logger().info("[nav_guard] 全部节点已 active ✅")
                self._reported = True
            raise SystemExit(0)

        for name, info in pending:
            self._advance(name, info, elapsed)

        if elapsed > self.give_up_after_s:
            left = [n for n, i in self._nodes.items() if not i["done"]]
            self.get_logger().error(f"[nav_guard] 放弃，仍未激活: {left}")
            raise SystemExit(0)

    def _advance(self, name, info, elapsed):
        if info["busy"]:
            fut = info["future"]
            if fut is not None and fut.done():
                self._handle_result(name, info, fut, elapsed)
            elif elapsed - info["since"] > CALL_TIMEOUT_S:
                self.get_logger().warn(
                    f"[nav_guard] {name} 的 {info['step']} 调用超时（{CALL_TIMEOUT_S:.0f}s），下轮重试")
                info["busy"] = False
                info["future"] = None
                info["step"] = None
            return
        if elapsed - info["last_try"] < self.repair_interval_s:
            return
        info["last_try"] = elapsed
        cli = info["get_state"]
        if not cli.service_is_ready():
            return
        info["busy"] = True
        info["since"] = elapsed
        info["step"] = "get_state"
        info["future"] = cli.call_async(GetState.Request())

    def _handle_result(self, name, info, fut, elapsed):
        step = info["step"]
        result = fut.result()
        info["busy"] = False
        info["future"] = None
        info["step"] = None
        if result is None:
            return
        if step == "get_state":
            state_id = result.current_state.id
            if state_id == State.PRIMARY_STATE_ACTIVE:
                info["done"] = True
                self.get_logger().info(f"[nav_guard] {name} 已经是 active")
            elif state_id == State.PRIMARY_STATE_UNCONFIGURED:
                self._call_change(name, info, 0, elapsed)
            else:  # INACTIVE / 其它过渡态 ⇒ 先试 activate
                self._call_change(name, info, 1, elapsed)
        elif step == "configure":
            self._call_change(name, info, 1, elapsed)
        elif step == "activate":
            if bool(getattr(result, "success", False)):
                info["done"] = True
                self.get_logger().info(f"[nav_guard] {name} → active ✅")
            else:
                self.get_logger().debug(
                    f"[nav_guard] {name} activate 返回失败，下一轮重新查状态")

    def _call_change(self, name, info, idx, elapsed):
        cli = info["change"][idx]
        if not cli.service_is_ready():
            return
        tr = Transition()
        tr.id = (Transition.TRANSITION_CONFIGURE if idx == 0
                 else Transition.TRANSITION_ACTIVATE)
        tr.label = "configure" if idx == 0 else "activate"
        req = ChangeState.Request()
        req.transition = tr
        info["busy"] = True
        info["since"] = elapsed
        info["step"] = "configure" if idx == 0 else "activate"
        info["future"] = cli.call_async(req)


def main():
    rclpy.init()
    node = NavLifecycleGuard()
    try:
        rclpy.spin(node)
    except (SystemExit, KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
