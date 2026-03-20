from isaacsim import SimulationApp

simulation_app = SimulationApp({"headless": False})

from pprint import pprint

import copy
import os
import numpy as np
from isaacsim.core.api import World
from isaacsim.core.api.objects import cuboid
from isaacsim.core.api.robots import Robot
from isaacsim.core.utils.prims import create_prim
from isaacsim.core.utils.stage import add_reference_to_stage
from isaacsim.robot_motion.motion_generation.articulation_motion_policy import (
    ArticulationMotionPolicy,
)
from isaacsim.robot_motion.motion_generation.interface_config_loader import (
    get_supported_robot_policy_pairs,
    load_supported_motion_policy_config,
)
from isaacsim.robot_motion.motion_generation.lula import RmpFlow


def apply_action(robot: Robot, dof_positions: dict):
    joint_names = []
    joint_indices = []
    joint_pos = []
    for k, v in dof_positions.items():
        joint_names.append(k)
        joint_indices.append(robot.get_dof_index(k))
        joint_pos.append(v)
    robot.set_joint_positions(joint_indices=joint_indices, positions=joint_pos)


def main():
    project_dir = os.path.abspath(os.path.join(__file__, "../../"))
    robot_name = "r1pro"
    r1pro_usd_path = os.path.join(project_dir, "object/r1pro/r1pro.usda")
    prim_path = "/my_robot"

    add_reference_to_stage(usd_path=r1pro_usd_path, prim_path=prim_path)

    light_prim = create_prim("/DistantLight", "DistantLight")
    light_prim.GetAttribute("inputs:intensity").Set(5000)

    my_world = World(stage_units_in_meters=1.0)
    my_world.scene.add_default_ground_plane()

    robot = my_world.scene.add(Robot(prim_path=prim_path, name=robot_name))
    dof_positions = {
        "steer_motor_joint1": 0.0,
        "steer_motor_joint2": 0.0,
        "steer_motor_joint3": 0.0,
        "torso_joint1": 0.250,
        "torso_joint2": -0.622,
        "torso_joint3": -0.532,
        "torso_joint4": 0.0,
        "left_arm_joint1": -0.13901277,
        "left_arm_joint2": 0.48248085,
        "left_arm_joint3": -0.0478383,
        "left_arm_joint4": -1.66591489,
        "left_arm_joint5": 0.90680851,
        "left_arm_joint6": -0.40558298,
        "left_arm_joint7": -0.73308511,
        "left_gripper_finger_joint1": 0.00,
        "left_gripper_finger_joint2": 0.00,
        "right_arm_joint1": -0.69229362,
        "right_arm_joint2": -0.99383404,
        "right_arm_joint3": 1.09085957,
        "right_arm_joint4": -1.74389787,
        "right_arm_joint5": -0.88277021,
        "right_arm_joint6": -0.59911489,
        "right_arm_joint7": 0.50699574,
        "right_gripper_finger_joint1": 0.00,
        "right_gripper_finger_joint2": 0.00,
    }

    my_world.reset()
    reset_needed = False
    event_index = 0
    wheel_joints = ["wheel_motor_joint1", "wheel_motor_joint2", "wheel_motor_joint3"]
    while simulation_app.is_running():
        my_world.step(render=True)

        if my_world.is_stopped() and not reset_needed:
            reset_needed = True
        if my_world.is_playing():
            if reset_needed:
                my_world.reset()
                reset_needed = False
            if event_index == 0:
                dof_positions["torso_joint1"] -= 0.001
                apply_action(robot, dof_positions)
                if dof_positions["torso_joint1"] < 0.0:
                    event_index += 1
            elif event_index == 1:
                dof_positions["torso_joint2"] += 0.001
                apply_action(robot, dof_positions)
                if dof_positions["torso_joint2"] > 0.0:
                    event_index += 1
            elif event_index == 2:
                dof_positions["torso_joint3"] += 0.001
                apply_action(robot, dof_positions)
                if dof_positions["torso_joint3"] > 0.0:
                    event_index += 1
            elif event_index == 3:
                dof_positions["torso_joint4"] += 0.001
                apply_action(robot, dof_positions)
                if dof_positions["torso_joint4"] > 1.0:
                    event_index += 1
            elif event_index == 4:
                dof_positions["left_arm_joint3"] += 0.001
                apply_action(robot, dof_positions)
                if dof_positions["left_arm_joint3"] > 0.0:
                    event_index += 1
            elif event_index == 5:
                dof_positions["left_arm_joint3"] -= 0.001
                apply_action(robot, dof_positions)
                if dof_positions["left_arm_joint3"] < -0.05:
                    event_index += 1
            elif event_index == 6:
                dof_positions["right_gripper_finger_joint1"] += 0.00005
                dof_positions["right_gripper_finger_joint2"] -= 0.00005
                apply_action(robot, dof_positions)
                if dof_positions["right_gripper_finger_joint1"] > 0.02:
                    event_index += 1
            else:
                apply_action(robot, dof_positions)
    simulation_app.close()


if __name__ == "__main__":
    main()
