"""Exercise the real two-stage plugin pipeline, localization and chassis sink."""
import argparse
import math
import os
from pathlib import Path
import signal
import subprocess
import tempfile
import time

import rclpy
from action_msgs.msg import GoalStatus, GoalStatusArray
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, Twist
from nav_msgs.msg import OccupancyGrid, Path as PathMsg
from rclpy.qos import DurabilityPolicy, QoSProfile


def run(args, directory):
    map_file = directory / "ramp.bin"
    subprocess.run([args.map_generator, str(map_file)], check=True)
    config = directory / "params.yaml"
    config.write_text(Path(args.config).read_text()
                      .replace("$(var map_file)", str(map_file))
                      .replace("$(var map_resolution)", "0.1"))
    log_file = directory / "demo.log"
    with log_file.open("w") as log:
        process = subprocess.Popen([args.executable, "--ros-args", "--params-file", str(config)],
                                   stdout=log, stderr=subprocess.STDOUT)
        rclpy.init()
        node = rclpy.create_node("ndt_mppi_navigation_test")
        paths, commands, costmaps, statuses = [], [], [], []
        subscriptions = [
            node.create_subscription(PathMsg, "/global_path", paths.append,
                                     QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL)),
            node.create_subscription(Twist, "/cmd_vel", commands.append, 100),
            node.create_subscription(OccupancyGrid, "/local_mppi_costmap", costmaps.append, 10),
            node.create_subscription(GoalStatusArray, "/finenav_demo/navigate_to_pose/_action/status",
                                     statuses.append,
                                     QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL)),
        ]
        goals = node.create_publisher(PoseStamped, "/goal_pose", 10)
        localization = node.create_publisher(PoseWithCovarianceStamped, "/localization_pose", 10)
        position = [0.05, 0.05, 1.0125]

        def spin_until(condition, timeout=15.0, publish_pose=True):
            deadline = time.monotonic() + timeout
            while time.monotonic() < deadline:
                assert process.poll() is None, "Demo exited early"
                if publish_pose:
                    pose = PoseWithCovarianceStamped()
                    pose.header.frame_id = "map"
                    pose.header.stamp = node.get_clock().now().to_msg()
                    pose.pose.pose.position.x, pose.pose.pose.position.y, pose.pose.pose.position.z = position
                    pose.pose.pose.orientation.w = 1.0
                    localization.publish(pose)
                rclpy.spin_once(node, timeout_sec=0.02)
                if condition():
                    return True
            return False

        def send_goal(x, y, z):
            goal = PoseStamped()
            goal.header.frame_id = "map"
            goal.header.stamp = node.get_clock().now().to_msg()
            goal.pose.position.x, goal.pose.position.y, goal.pose.position.z = x, y, z
            goal.pose.orientation.w = 1.0
            goals.publish(goal)

        def nonzero(command):
            values = [command.linear.x, command.linear.y, command.linear.z,
                      command.angular.x, command.angular.y, command.angular.z]
            assert all(math.isfinite(v) for v in values), values
            return any(abs(v) > 1e-6 for v in values)

        def request_count(status):
            return len({bytes(entry.goal_info.goal_id.uuid)
                        for message in statuses for entry in message.status_list
                        if entry.status == status})

        def check_path(x, y, z):
            path = next(p for p in reversed(paths) if p.poses)
            assert path.header.frame_id == "map"
            assert all(p.header.frame_id == "map" for p in path.poses)
            end = path.poses[-1].pose.position
            assert abs(end.x - x) <= 0.2 and abs(end.y - y) <= 0.2 and abs(end.z - z) <= 0.1, end
            heights = [p.pose.position.z for p in path.poses]
            assert max(heights) - min(heights) > 0.1, heights

        try:
            assert spin_until(lambda: goals.get_subscription_count() > 0 and
                              localization.get_subscription_count() > 0,
                              publish_pose=False), "Inputs not connected"
            send_goal(1.05, 0.05, 1.2625)
            spin_until(lambda: False, timeout=0.4, publish_pose=False)
            assert not any(p.poses for p in paths), "Planned without localization"
            assert spin_until(lambda: any(p.poses for p in paths) and costmaps and
                              any(nonzero(c) for c in commands)), "Missing path, costmap or moving cmd_vel"
            check_path(1.05, 0.05, 1.2625)
            grid = costmaps[-1]
            assert grid.header.frame_id == "map"
            assert abs(grid.info.resolution - 0.1) < 1e-6
            assert abs(grid.info.origin.position.z - position[2]) < 0.05
            assert grid.info.width * grid.info.height == len(grid.data)
            assert any(0 <= c < 100 for c in grid.data), "No traversable ground"
            assert request_count(GoalStatus.STATUS_SUCCEEDED) == 0, "Navigation ended before arrival"

            # Feed arrival localization to verify the actual IsGoalReached ->
            # StopChassisMotion path. This is not a robot dynamics simulator.
            before_arrival = len(commands)
            position[:] = [1.05, 0.05, 1.2625]
            assert spin_until(lambda: request_count(GoalStatus.STATUS_SUCCEEDED) == 1 and
                              len(commands) > before_arrival and not nonzero(commands[-1])), "No success/zero stop at first goal"
            spin_until(lambda: False, timeout=0.3)
            assert not nonzero(commands[-1]), "Motion continued after success"

            paths.clear()
            before_second = len(commands)
            send_goal(-1.05, 0.55, 0.7375)
            assert spin_until(lambda: any(p.poses for p in paths) and
                              any(nonzero(c) for c in commands[before_second:])), "Second goal did not restart tracking"
            check_path(-1.05, 0.55, 0.7375)
            position[:] = [-1.05, 0.55, 0.7375]
            before_arrival = len(commands)
            assert spin_until(lambda: request_count(GoalStatus.STATUS_SUCCEEDED) == 2 and
                              len(commands) > before_arrival and not nonzero(commands[-1])), "No stop at second goal"

            paths.clear()
            before_failure = len(commands)
            send_goal(100.0, 0.0, 1.0)
            assert spin_until(lambda: request_count(GoalStatus.STATUS_ABORTED) == 1), "Unreachable goal did not abort"
            assert not any(p.poses for p in paths), "Path produced for unreachable goal"
            assert spin_until(lambda: len(commands) > before_failure and not nonzero(commands[-1])), "No zero stop after failure"
            print("PASS: real plugins, localization wait, 3D global_path, local NDT costmap, MPPI cmd_vel, "
                  "two goals, zero stop on arrival, unreachable-goal recovery/stop")
        except BaseException:
            print(log_file.read_text())
            raise
        finally:
            for subscription in subscriptions:
                node.destroy_subscription(subscription)
            node.destroy_node()
            rclpy.shutdown()
            if process.poll() is None:
                process.send_signal(signal.SIGINT)
                try:
                    process.wait(timeout=5.0)
                except subprocess.TimeoutExpired:
                    process.kill()
                    process.wait()


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--executable", required=True)
    parser.add_argument("--map-generator", required=True)
    parser.add_argument("--config", required=True)
    arguments = parser.parse_args()
    os.environ["ROS_DOMAIN_ID"] = str(100 + os.getpid() % 80)
    os.environ["ROS_LOCALHOST_ONLY"] = "1"
    with tempfile.TemporaryDirectory(prefix="finenav_navigation_test_") as temporary:
        run(arguments, Path(temporary))
