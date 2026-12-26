"""Requires sourced ROS 2 and the generated interface. Uses simulation only."""

from threading import Thread
from time import monotonic, sleep

import pytest


def wait(future):
    start = monotonic()
    while not future.done():
        assert monotonic() - start < 8.0
        sleep(0.02)
    return future.result()


def test_action_cancel_and_stop():
    rclpy = pytest.importorskip("rclpy")
    from action_msgs.msg import GoalStatus
    from rclpy.action import ActionClient
    from rclpy.executors import MultiThreadedExecutor
    from std_srvs.srv import Trigger

    from cup.node import MissionNode
    from xiaomi_interfaces.action import RunMission

    rclpy.init(args=[])
    server = MissionNode()
    client = rclpy.create_node("mission_test")
    action = ActionClient(client, RunMission, "/xiaomi/run")
    stop = client.create_client(Trigger, "/xiaomi/stop")
    confirm = client.create_client(Trigger, "/xiaomi/confirm")
    executor = MultiThreadedExecutor(num_threads=5)
    executor.add_node(server)
    executor.add_node(client)
    thread = Thread(target=executor.spin, daemon=True)
    thread.start()
    try:
        assert action.wait_for_server(timeout_sec=8.0)
        assert stop.wait_for_service(timeout_sec=8.0) and confirm.wait_for_service(timeout_sec=8.0)
        assert not wait(confirm.call_async(Trigger.Request())).success
        reports = []
        goal = wait(action.send_goal_async(RunMission.Goal(), feedback_callback=reports.append))
        assert goal.accepted
        start = monotonic()
        while not reports:
            assert monotonic() - start < 5.0
            sleep(0.02)
        assert reports[0].feedback.stage
        assert not wait(action.send_goal_async(RunMission.Goal())).accepted
        assert wait(goal.cancel_goal_async()).goals_canceling
        result = wait(goal.get_result_async())
        assert result.status == GoalStatus.STATUS_CANCELED and not result.result.completed
        goal = wait(action.send_goal_async(RunMission.Goal()))
        assert goal.accepted
        assert wait(stop.call_async(Trigger.Request())).success
        assert wait(goal.get_result_async()).status == GoalStatus.STATUS_ABORTED
        assert not wait(action.send_goal_async(RunMission.Goal())).accepted
    finally:
        server.halt.set()
        executor.shutdown(timeout_sec=5.0)
        thread.join(timeout=5.0)
        client.destroy_node()
        server.destroy_node()
        rclpy.shutdown()
