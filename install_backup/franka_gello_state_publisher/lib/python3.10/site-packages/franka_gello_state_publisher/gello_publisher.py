import os
import sys
import glob
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from sensor_msgs.msg import JointState
from std_msgs.msg import Float32
from std_srvs.srv import SetBool       
from std_msgs.msg import Bool 
from ament_index_python.packages import get_package_prefix


class GelloPublisher(Node):
    def __init__(self):
        super().__init__("gello_publisher")

        default_com_port = self.determine_default_com_port()
        self.declare_parameter("com_port", default_com_port)
        self.declare_parameter("gello_name", default_com_port)
        self.declare_parameter("num_joints", 7)
        self.declare_parameter("joint_signs", [1] * 7)
        self.declare_parameter("gripper", True)
        self.declare_parameter("gripper_range_rad", (0.0, 0.0))
        self.declare_parameter("best_offsets", [0.0] * 7)
        self.declare_parameter("home_pos", [0.0] * 7)
        self.com_port = self.get_parameter("com_port").get_parameter_value().string_value
        self.gello_name = self.get_parameter("gello_name").get_parameter_value().string_value
        self.num_robot_joints = (
            self.get_parameter("num_joints").get_parameter_value().integer_value
        )
        self.joint_signs = (
            self.get_parameter("joint_signs").get_parameter_value().integer_array_value
        )
        self.gripper = self.get_parameter("gripper").get_parameter_value().bool_value
        self.gripper_range_rad = (
            self.get_parameter("gripper_range_rad").get_parameter_value().double_array_value
        )
        self.best_offsets = (
            self.get_parameter("best_offsets").get_parameter_value().double_array_value
        )
        self.home_pos = (
            self.get_parameter("home_pos").get_parameter_value().double_array_value
        )
        self.home_pos = [-0.06616484708418602, -0.06023259713774687, -0.02127205782529562,
                 -1.6310289239326434, -0.046223096841672584, 1.5313201727200767,
                 0.79746633649543]

        self.set_parameters([
            Parameter('home_pos', value=self.home_pos)
        ])
        print(f"home pos: {self.home_pos}")
        self.initialize_gello_driver()

        self.robot_joint_publisher = self.create_publisher(JointState, "gello/joint_states", 10)
        self.gripper_joint_publisher = self.create_publisher(
            Float32, "gripper/gripper_client/target_gripper_width_percent", 10
        )
        self.timer = self.create_timer(1 / 200, self.publish_joint_jog)

        self.joint_names = [
            "fr3_joint1",
            "fr3_joint2",
            "fr3_joint3",
            "fr3_joint4",
            "fr3_joint5",
            "fr3_joint6",
            "fr3_joint7",
        ]

        self.go_home = False
        self.go_home_srv = self.create_service(
            SetBool,
            "gello/go_home",
            self.handle_go_home_req,
        )
        self.go_home_sub = self.create_subscription(
            Bool,
            "gello/go_home",
            self.on_go_home_msg,
            10,
        )
        self.desired_steps = 300
        self.current_step = 0
        self.starting_joints = None
        self.prev_joints = None
        self.delta = [0.0] * 7

    def handle_go_home_req(self, request: SetBool.Request, response: SetBool.Response):
        self.go_home = bool(request.data)
        response.success = True
        response.message = f"set go_home = {self.go_home}"
        self.get_logger().info(response.message)
        return response

    # 话题回调：ros2 topic pub /gello/go_home std_msgs/Bool "data: true"
    def on_go_home_msg(self, msg: Bool):
        old_home = self.go_home
        self.go_home = bool(msg.data)
        if old_home and not self.go_home:
            current_joints = self.driver.get_joints()
            current_robot_joints = current_joints[: self.num_robot_joints]
            current_joints_corrected = (current_robot_joints - self.best_offsets) * self.joint_signs
            self.delta = [home - current for current, home in zip(current_joints_corrected, self.home_pos)]
        elif not old_home and self.go_home:
            self.delta = [0.0] * 7
            self.starting_joints = None
            self.current_step = 0
        self.get_logger().info(f"[topic] set go_home = {self.go_home}")


    def determine_default_com_port(self) -> str:
        matches = glob.glob("/dev/serial/by-id/usb-FTDI_USB__-__Serial_Converter*")
        if matches:
            self.get_logger().info(f"Auto-detected com_ports: {matches}")
            return matches[0]
        else:
            self.get_logger().warn("No com_ports detected. Please specify the com_port manually.")
            return "INVALID_COM_PORT"

    def initialize_gello_driver(self: str):
        joint_ids = list(range(3, 11))
        self.add_dynamixel_driver_path()
        from gello.dynamixel.driver import DynamixelDriver

        self.driver = DynamixelDriver(joint_ids, port=self.com_port, baudrate=57600)
        """The driver for the Dynamixel motors."""

    def __post_init__(self):
        assert len(self.joint_signs) == self.num_robot_joints
        for idx, j in enumerate(self.joint_signs):
            assert j == -1 or j == 1, f"Joint idx: {idx} should be -1 or 1, but got {j}."

    @property
    def num_joints(self) -> int:
        extra_joints = 1 if self.gripper else 0
        return self.num_robot_joints + extra_joints


    def publish_joint_jog(self):
        # 1) 每次循环都先读取一次硬件关节，确保后续夹爪读取有值
        current_joints = self.driver.get_joints()

        # 2) 分离出机械臂7关节并做符号/零偏修正
        #    强制转为 np.array，避免 list 做减法/乘法出问题
        import numpy as np
        robot_raw = np.array(current_joints[: self.num_robot_joints], dtype=float)
        best_offsets = np.array(self.best_offsets, dtype=float)
        joint_signs  = np.array(self.joint_signs,  dtype=float)
        current_robot_corrected = (robot_raw - best_offsets) * joint_signs

        # 3) 处理 go_home：从当前点线性插补到 home_pos
        if self.go_home:
            if self.starting_joints is None:
                # 第一次进入 go_home，记录起点
                self.starting_joints = current_robot_corrected.copy()
                self.current_step = 0

            if self.current_step < self.desired_steps:
                frac = (self.current_step + 1) / float(self.desired_steps)
                home = np.array(self.home_pos, dtype=float)
                current_robot_corrected = self.starting_joints + frac * (home - self.starting_joints)
                self.current_step += 1
            else:
                # 到家后保持在 home
                current_robot_corrected = np.array(self.home_pos, dtype=float)
        else:
            # 退出 go_home 时清理内部状态
            if self.starting_joints is not None:
                self.starting_joints = None
                self.current_step = 0
        current_robot_corrected = np.array([current+delta for current, delta in zip(current_robot_corrected, self.delta)])
        # 4) 发布关节状态
        robot_joint_states = JointState()
        robot_joint_states.header.stamp = self.get_clock().now().to_msg()
        robot_joint_states.header.frame_id = "fr3_link0"
        robot_joint_states.name = self.joint_names
        robot_joint_states.position = current_robot_corrected.astype(float).tolist()
        self.robot_joint_publisher.publish(robot_joint_states)

        # 5) 发布夹爪（始终使用本次循环一开始读到的 current_joints）
        gripper_msg = Float32()
        if self.gripper and len(current_joints) > self.num_robot_joints:
            gripper_position = float(current_joints[-1])
            gripper_msg.data = self.gripper_readout_to_percent(gripper_position)
        else:
            gripper_msg.data = 0.0
        self.gripper_joint_publisher.publish(gripper_msg)
    def gripper_readout_to_percent(self, gripper_position: float) -> float:
        gripper_percent = (gripper_position - self.gripper_range_rad[0]) / (
            self.gripper_range_rad[1] - self.gripper_range_rad[0]
        )
        return max(0.0, min(1.0, gripper_percent))

    def add_dynamixel_driver_path(self):
        gello_path = os.path.abspath(
            os.path.join(get_package_prefix("franka_gello_state_publisher"), "../../../")
        )
        sys.path.insert(0, gello_path)


def main(args=None):
    rclpy.init(args=args)
    gello_publisher = GelloPublisher()
    rclpy.spin(gello_publisher)
    gello_publisher.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
