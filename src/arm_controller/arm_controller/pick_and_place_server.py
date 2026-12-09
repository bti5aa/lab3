import math
import time

import rclpy
from rclpy.node import Node
from rclpy.action import ActionServer, GoalResponse, CancelResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor

from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from builtin_interfaces.msg import Duration

from pick_and_place_interfaces.action import PickAndPlace

from arm_controller.lab3_kinematics import (
    forward_kinematics,
    inverse_kinematics,
    position_error,
)


JOINT_NAMES = ["joint1", "joint2", "joint3", "joint4"]

MOVE_TIMEOUT = 10.0
POSITION_TOLERANCE = 0.01
TRAJECTORY_DURATION = 3.0


class PickAndPlaceServer(Node):

    def __init__(self):
        super().__init__("pick_and_place_server")

        self.callback_group = ReentrantCallbackGroup()
        self.current_joints = None

        self.joint_subscriber = self.create_subscription(
            JointState,
            "/joint_states",
            self.joint_state_callback,
            10,
            callback_group=self.callback_group
        )

        self.trajectory_publisher = self.create_publisher(
            JointTrajectory,
            "/arm_controller/joint_trajectory",
            10
        )

        self.action_server = ActionServer(
            self,
            PickAndPlace,
            "/pick_and_place",
            execute_callback=self.execute_callback,
            goal_callback=self.goal_callback,
            cancel_callback=self.cancel_callback,
            callback_group=self.callback_group
        )

        self.get_logger().info("Pick-and-Place action server is ready.")
        self.get_logger().info("Action name: /pick_and_place")

    def joint_state_callback(self, msg):
        positions = dict(zip(msg.name, msg.position))

        if all(name in positions for name in JOINT_NAMES):
            self.current_joints = tuple(
                positions[name] for name in JOINT_NAMES
            )

    def goal_callback(self, goal_request):
        try:
            pick = goal_request.pick_pose.position
            drop = goal_request.drop_pose.position

            inverse_kinematics(pick.x, pick.y, pick.z)
            inverse_kinematics(drop.x, drop.y, drop.z)

            self.get_logger().info(
                "Received a reachable pick-and-place goal."
            )
            return GoalResponse.ACCEPT

        except (ValueError, ArithmeticError) as error:
            self.get_logger().warning(f"Goal rejected: {error}")
            return GoalResponse.REJECT

    def cancel_callback(self, goal_handle):
        self.get_logger().info("Cancellation requested.")
        return CancelResponse.ACCEPT

    def publish_trajectory(self, target_joints):
        trajectory = JointTrajectory()
        trajectory.joint_names = JOINT_NAMES

        point = JointTrajectoryPoint()
        point.positions = list(target_joints)

        point.time_from_start = Duration(
            sec=int(TRAJECTORY_DURATION),
            nanosec=int(
                (TRAJECTORY_DURATION % 1) * 1_000_000_000
            )
        )

        trajectory.points.append(point)

        self.trajectory_publisher.publish(trajectory)

    def current_position(self):
        if self.current_joints is None:
            return None

        return forward_kinematics(self.current_joints)

    def move_to_target(self, goal_handle, target_xyz, status):
        target_joints = inverse_kinematics(*target_xyz)

        self.get_logger().info(f"Moving to XYZ: {target_xyz}")
        self.publish_trajectory(target_joints)

        start_time = time.monotonic()

        while time.monotonic() - start_time < MOVE_TIMEOUT:

            if goal_handle.is_cancel_requested:
                return False

            current_position = self.current_position()

            if current_position is not None:
                distance_m = position_error(
                    current_position,
                    target_xyz
                )

                feedback = PickAndPlace.Feedback()
                feedback.distance = int(round(distance_m * 1000.0))
                feedback.status = status
                goal_handle.publish_feedback(feedback)

                if distance_m <= POSITION_TOLERANCE:
                    self.get_logger().info(
                        f"Target reached. Error: {distance_m:.4f} m"
                    )
                    return True

            time.sleep(0.1)

        self.get_logger().error("Movement timed out.")
        return False

    def execute_callback(self, goal_handle):
        result = PickAndPlace.Result()

        # Wait for joint states
        start_time = time.monotonic()

        while self.current_joints is None:
            if goal_handle.is_cancel_requested:
                goal_handle.canceled()
                result.success = False
                return result

            if time.monotonic() - start_time > 5.0:
                self.get_logger().error("No joint states received.")
                goal_handle.abort()
                result.success = False
                return result

            time.sleep(0.1)

        pick = goal_handle.request.pick_pose.position
        drop = goal_handle.request.drop_pose.position

        pick_xyz = (pick.x, pick.y, pick.z)
        drop_xyz = (drop.x, drop.y, drop.z)

        # Status 0: Move to pick position
        reached_pick = self.move_to_target(
            goal_handle, pick_xyz, 0
        )

        if goal_handle.is_cancel_requested:
            goal_handle.canceled()
            result.success = False
            return result

        if not reached_pick:
            goal_handle.abort()
            result.success = False
            return result

        # Status 1: Gripping placeholder
        feedback = PickAndPlace.Feedback()
        feedback.distance = 0
        feedback.status = 1
        goal_handle.publish_feedback(feedback)

        self.get_logger().info(
            "Gripping placeholder: no actuated gripper installed."
        )

        time.sleep(1.0)

        if goal_handle.is_cancel_requested:
            goal_handle.canceled()
            result.success = False
            return result

        # Status 2: Move to drop position
        reached_drop = self.move_to_target(
            goal_handle, drop_xyz, 2
        )

        if goal_handle.is_cancel_requested:
            goal_handle.canceled()
            result.success = False
            return result

        if not reached_drop:
            goal_handle.abort()
            result.success = False
            return result

        # Status 3: Dropping placeholder
        feedback = PickAndPlace.Feedback()
        feedback.distance = 0
        feedback.status = 3
        goal_handle.publish_feedback(feedback)

        self.get_logger().info(
            "Dropping placeholder: no actuated gripper installed."
        )

        time.sleep(1.0)

        goal_handle.succeed()
        result.success = True

        self.get_logger().info("Pick-and-place sequence completed.")
        return result


def main(args=None):
    rclpy.init(args=args)

    node = PickAndPlaceServer()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)

    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        executor.shutdown()
        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
