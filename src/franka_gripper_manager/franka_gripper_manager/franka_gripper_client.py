import rclpy
import time
from rclpy.node import Node
from rclpy.action import ActionClient

from franka_msgs.action import Move, Grasp, Homing
from franka_msgs.msg import GraspEpsilon
from sensor_msgs.msg import JointState
from std_msgs.msg import Float32


DEFAULT_MOVE_ACTION_TOPIC = "franka_gripper_wrapper/move"
DEFAULT_HOMING_ACTION_TOPIC = "franka_gripper_wrapper/homing"
DEFAULT_GRASPING_ACTION_TOPIC = "franka_gripper_wrapper/grasp"
DEFAULT_JOINT_STATES_TOPIC = "franka_gripper_wrapper/joint_states"
DEFAULT_GRIPPER_COMMAND_TOPIC = "gripper/gripper_client/target_gripper_width_percent"


class GripperClient(Node):
    def __init__(self):
        super().__init__("franka_gripper_client")

        # ------------------------
        # Declare parameters
        # ------------------------
        self.declare_parameter("move_action_topic", DEFAULT_MOVE_ACTION_TOPIC)
        self.declare_parameter("homing_action_topic", DEFAULT_HOMING_ACTION_TOPIC)
        self.declare_parameter("gripper_command_topic", DEFAULT_GRIPPER_COMMAND_TOPIC)
        self.declare_parameter("joint_states_topic", DEFAULT_JOINT_STATES_TOPIC)
        self.declare_parameter("grasping_action_topic", DEFAULT_GRASPING_ACTION_TOPIC)

        move_action_topic = self.get_parameter("move_action_topic").value
        homing_action_topic = self.get_parameter("homing_action_topic").value
        gripper_command_topic = self.get_parameter("gripper_command_topic").value
        joint_states_topic = self.get_parameter("joint_states_topic").value
        grasping_action_topic = self.get_parameter("grasping_action_topic").value

        # State
        self._ACTION_SERVER_TIMEOUT = 10.0
        self._max_width = 0.0
        self._last_gripper_command = 0.0
        self._gripper_command_transmitted = True

        self.get_logger().info("Initializing gripper client...")

        # ------------------------
        # HOMING
        # ------------------------
        self._home_gripper(homing_action_topic)

        # ------------------------
        # Read max width
        # ------------------------
        self._get_max_gripper_width(joint_states_topic)

        # ------------------------
        # Create Action Clients
        # ------------------------
        self.move_client = ActionClient(self, Move, move_action_topic)
        self.grasp_client = ActionClient(self, Grasp, grasping_action_topic)

        self.get_logger().info("Waiting for Move action server...")
        if not self.move_client.wait_for_server(self._ACTION_SERVER_TIMEOUT):
            raise RuntimeError("Move action server unavailable!")

        self.get_logger().info("Waiting for Grasp action server...")
        if not self.grasp_client.wait_for_server(self._ACTION_SERVER_TIMEOUT):
            raise RuntimeError("Grasp action server unavailable!")

        # ------------------------
        # Command subscription
        # ------------------------
        self.create_subscription(
            Float32, gripper_command_topic, self._gripper_command_callback, 10
        )

        self.get_logger().info("Gripper client initialized!")

    # ================================================================
    # HOMING
    # ================================================================
    def _home_gripper(self, topic):
        self.get_logger().info("Starting gripper homing...")
        client = ActionClient(self, Homing, topic)

        self.get_logger().info(f"Waiting for Homing server on {topic}...")
        if not client.wait_for_server(self._ACTION_SERVER_TIMEOUT):
            raise RuntimeError("Homing action server unavailable!")

        goal = Homing.Goal()
        future = client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, future)
        goal_handle = future.result()

        result_future = goal_handle.get_result_async()
        rclpy.spin_until_future_complete(self, result_future)

        if result_future.result().result.success:
            self.get_logger().info("Homing successful!")
        else:
            raise RuntimeError("Homing failed!")

        time.sleep(1.0)

    # ================================================================
    # Read maximum width from joint_states
    # ================================================================
    def _get_max_gripper_width(self, topic):
        self.get_logger().info(f"Reading max gripper width from {topic}...")
        future = rclpy.task.Future()

        def cb(msg: JointState):
            self._max_width = msg.position[0] * 2.0
            self.get_logger().info(f"Max width = {self._max_width:.5f}")
            future.set_result(True)

        sub = self.create_subscription(JointState, topic, cb, 10)
        rclpy.spin_until_future_complete(self, future)
        self.destroy_subscription(sub)

    # ================================================================
    # Float32 Command Callback
    # ================================================================
    def _gripper_command_callback(self, msg: Float32):
        percent = msg.data
        target_width = self._max_width * 0 if percent < 0.5 else self._max_width * 1

        if abs(target_width - self._last_gripper_command) < 0.002:
            return

        if target_width < self._last_gripper_command:
            self._send_grasp(target_width)
        else:
            self._send_move(target_width)

        self._last_gripper_command = target_width

    # ================================================================
    # MOVE ACTION
    # ================================================================
    def _send_move(self, width):
        goal = Move.Goal()
        goal.width = float(width)
        goal.speed = 0.5

        future = self.move_client.send_goal_async(goal)
        future.add_done_callback(self._move_goal_done)

    def _move_goal_done(self, future):
        goal_handle = future.result()
        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(self._move_result_cb)

    def _move_result_cb(self, future):
        result = future.result().result
        if result.success:
            self.get_logger().info(f"[MOVE] OK: {result.error}")
        else:
            self.get_logger().error(f"[MOVE] FAILED: {result.error}")

    # ================================================================
    # GRASP ACTION
    # ================================================================
    def _send_grasp(self, width, speed=1.0, force=70.0):
        goal = Grasp.Goal()
        goal.width = float(width)
        goal.speed = float(speed)
        goal.force = float(force)
        goal.epsilon = GraspEpsilon(inner=0.08, outer=0.08)

        future = self.grasp_client.send_goal_async(goal)
        future.add_done_callback(self._grasp_goal_done)

    def _grasp_goal_done(self, future):
        goal_handle = future.result()
        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(self._grasp_result_cb)

    def _grasp_result_cb(self, future):
        result = future.result().result
        if result.success:
            self.get_logger().info(f"[GRASP] OK: {result.error}")
        else:
            self.get_logger().error(f"[GRASP] FAILED: {result.error}")


def main(args=None):
    rclpy.init(args=args)
    node = GripperClient()
    rclpy.spin(node)
    rclpy.shutdown()


if __name__ == "__main__":
    main()
