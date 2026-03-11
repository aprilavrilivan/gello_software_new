from dataclasses import dataclass

import numpy as np
import tyro
from dm_control import composer, viewer

from gello.agents.gello_agent import DynamixelRobotConfig
from gello.dm_control_tasks.arms.ur5e import UR5e
from gello.dm_control_tasks.manipulation.arenas.floors import Floor
from gello.dm_control_tasks.manipulation.tasks.block_play import BlockPlay


@dataclass
class Args:
    use_gello: bool = False
    angle_range: str = "-pi:pi"
    """将从 GELLO 读取到的关节角 wrap 到指定范围：'-pi:pi' 或 '0:2pi'。"""


config = DynamixelRobotConfig(
    joint_ids=(1, 2, 3, 4, 5, 6),
    joint_offsets=(
        -np.pi / 2,
        1 * np.pi / 2 + np.pi,
        np.pi / 2 + 0 * np.pi,
        0 * np.pi + np.pi / 2,
        np.pi - 2 * np.pi / 2,
        -1 * np.pi / 2 + 2 * np.pi,
    ),
    joint_signs=(1, 1, -1, 1, 1, 1),
    gripper_config=(7, 20, -22),
)

def wrap_radians(x: np.ndarray, *, mode: str) -> np.ndarray:
    """Wrap radians to a canonical interval.

    - '-pi:pi' => (-pi, pi]
    - '0:2pi'  => [0, 2pi)
    """
    two_pi = 2.0 * np.pi
    if mode == "0:2pi":
        return np.mod(x, two_pi)
    if mode == "-pi:pi":
        return (x + np.pi) % two_pi - np.pi
    raise ValueError(f"Unknown angle_range={mode!r}. Use '-pi:pi' or '0:2pi'.")


def main(args: Args) -> None:
    reset_joints_left = np.deg2rad([90, -90, -90, -90, 90, 0, 0])
    robot = UR5e()
    task = BlockPlay(robot, Floor(), reset_joints=reset_joints_left[:-1])
    # task = BlockPlay(robot, Floor())
    env = composer.Environment(task=task)

    action_space = env.action_spec()
    if args.use_gello:
        gello = config.make_robot(
            port="/dev/cu.usbserial-FT7WBEIA", start_joints=reset_joints_left
        )

    def policy(timestep) -> np.ndarray:
        if args.use_gello:
            joint_command = gello.get_joint_state()
            joint_command = np.array(joint_command).copy()

            # 只 wrap 机械臂关节（夹爪通常不是弧度角）
            joint_command[:-1] = wrap_radians(
                joint_command[:-1].astype(float), mode=args.angle_range
            )
            joint_command[-1] = joint_command[-1] * 255
            return joint_command
        return np.random.uniform(action_space.minimum, action_space.maximum)

    viewer.launch(env, policy=policy)


if __name__ == "__main__":
    main(tyro.cli(Args))
