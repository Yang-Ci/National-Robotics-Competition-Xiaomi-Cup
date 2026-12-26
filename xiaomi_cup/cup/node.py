"""ROS 2 action server with one mission owner and independent sensor callbacks."""

from threading import Event, Lock
from time import monotonic

import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from std_srvs.srv import Trigger

from xiaomi_interfaces.action import RunMission

from .config import load_config
from .controller import Controller
from .hardware import Hardware
from .interaction import StartGate
from .sim import Plant


class MissionNode(Node):
    def __init__(self):
        super().__init__("xiaomi_mission")

        def param(key, default):
            return self.declare_parameter(key, default).value

        self.config = load_config(param("config", ""))
        self.hardware = None
        self.lock = Lock()
        self.halt = Event()
        self.busy = self.waiting = self.confirmed = False
        group = ReentrantCallbackGroup()
        if param("hardware", False):
            self.hardware = Hardware(
                self,
                self.config,
                param("ocr", False),
                param("touch_code", 3),
                param("lane_camera", ""),
            )
        else:
            self.scenario = (param("sim_a", 1), param("sim_b", 2), param("sim_arrow", "left"))
            self.create_service(Trigger, "/xiaomi/confirm", self.confirm, callback_group=group)
            self.get_logger().info("模拟模式，无硬件输出")
        self.server = ActionServer(
            self,
            RunMission,
            "/xiaomi/run",
            self.execute,
            goal_callback=self.accept,
            cancel_callback=lambda goal: CancelResponse.ACCEPT,
            callback_group=group,
        )
        self.create_service(Trigger, "/xiaomi/stop", self.stop, callback_group=group)

    def accept(self, goal):
        with self.lock:
            if self.busy or self.halt.is_set():
                return GoalResponse.REJECT
            self.busy = True
            return GoalResponse.ACCEPT

    def confirm(self, request, response):
        with self.lock:
            response.success = self.waiting and not self.confirmed and not self.halt.is_set()
            if response.success:
                self.confirmed = True
            response.message = "已确认" if response.success else "当前没有待确认操作"
        return response

    def stop(self, request, response):
        with self.lock:
            self.halt.set()
            if self.hardware:
                self.hardware.stop()
        response.success = True
        response.message = "已锁定停止，检查现场后重启节点"
        return response

    def active(self, goal):
        return rclpy.ok() and not self.halt.is_set() and not goal.is_cancel_requested

    def _arm(self, goal):
        gate = StartGate(monotonic())
        report = -1.0
        while self.active(goal):
            now, power, ready = self.hardware.preflight()
            start = gate.check(now, power, ready)
            if start is not None:
                return start
            if now - report >= 0.5:
                stage = "已就绪，等待拔线" if gate.armed else "等待有线充电及传感器就绪"
                goal.publish_feedback(RunMission.Feedback(stage=stage))
                report = now
            self.halt.wait(0.04)
        return None

    def _run(self, goal):
        start = self._arm(goal) if self.hardware else monotonic()
        if start is None:
            return "任务停止"
        machine = Controller(self.config, monotonic())
        machine.start = start
        if self.hardware:
            machine.navigator_factory = self.hardware.navigator
        plant = None if self.hardware else Plant(*self.scenario)
        last_report, last_step = start - 1.0, None
        while self.active(goal):
            if self.hardware:
                sample = self.hardware.sample(machine)
            else:
                with self.lock:
                    confirmed = self.confirmed
                    self.confirmed = False
                    if confirmed:
                        self.waiting = False
                sample = plant.sample(monotonic(), machine, confirmed)
            now = monotonic()
            dt = now - machine.previous
            cmd = machine.tick(now, sample)
            if machine.done:
                return machine.error
            with self.lock:
                if not self.active(goal):
                    return "任务停止"
                if self.hardware:
                    self.hardware.send(cmd)
                else:
                    plant.advance(cmd, dt)
                    self.waiting = machine.step.kind == "wait"
            if cmd.speech:
                self.get_logger().info(cmd.speech)
            if machine.step is not last_step or now - last_report >= 0.5:
                goal.publish_feedback(
                    RunMission.Feedback(
                        stage=machine.step.name,
                        elapsed=now - start,
                        awaiting_confirmation=machine.step.kind == "wait",
                    )
                )
                last_report, last_step = now, machine.step
            self.halt.wait(max(0.0, 0.04 - (monotonic() - now)))
        return "任务停止"

    def execute(self, goal):
        try:
            try:
                reason = self._run(goal)
            finally:
                if self.hardware:
                    self.hardware.finish()
        except Exception as exc:
            reason = str(exc) or type(exc).__name__
            self.get_logger().error(reason)
        finally:
            with self.lock:
                self.busy = self.waiting = self.confirmed = False
        if goal.is_cancel_requested:
            goal.canceled()
            reason = "任务取消"
        elif reason:
            goal.abort()
        else:
            goal.succeed()
        return RunMission.Result(completed=not reason, detail=reason or "充电中")


def main(args=None):
    rclpy.init(args=args)
    node = MissionNode()
    executor = MultiThreadedExecutor(num_threads=5)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.halt.set()
        if node.hardware:
            node.hardware.close()
        executor.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
