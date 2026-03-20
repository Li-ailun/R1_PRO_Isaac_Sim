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

    # RMP configuration
    rmp_config = {
        "end_effector_frame_name": "right_gripper_link",
        "maximum_substep_size": 0.00334,
        "ignore_robot_state_updates": False,
        "robot_description_path": os.path.join(
            project_dir, "config/r1pro_rmpflow/r1pro_descriptor.yaml"
        ),
        "urdf_path": os.path.join(project_dir, "object/r1pro/r1_pro_with_gripper.urdf"),
        "rmpflow_config_path": os.path.join(
            project_dir, "config/r1pro_rmpflow/r1pro_rmpflow.yaml"
        ),
    }

    # Initialize an RmpFlow object
    rmpflow = RmpFlow(**rmp_config)

    physics_dt = 1 / 60.0
    articulation_rmpflow = ArticulationMotionPolicy(robot, rmpflow, physics_dt)

    articulation_controller = robot.get_articulation_controller()

    # Make a target to follow
    target_cube = cuboid.VisualCuboid(
        "/World/target",
        position=np.array([0.35, -0.35, 1.0]),
        color=np.array([1.0, 0, 0]),
        size=0.03,
    )

    # Make an obstacle to avoid
    obstacle = cuboid.VisualCuboid(
        "/World/obstacle",
        position=np.array([0.8, 0, 0.5]),
        color=np.array([0, 1.0, 0]),
        size=0.1,
    )
    rmpflow.add_obstacle(obstacle)

    my_world.reset()
    reset_needed = False
    target_rotation = np.array([0.5, 0.5, -0.5, -0.5])
    while simulation_app.is_running():
        my_world.step(render=True)

        if my_world.is_stopped() and not reset_needed:
            reset_needed = True
        if my_world.is_playing():
            if reset_needed:
                my_world.reset()
                reset_needed = False
            # Set rmpflow target to be the current position of the target cube.
            target_position, target_orientation = target_cube.get_world_pose()
            target_orientation = target_rotation

            rmpflow.set_end_effector_target(
                target_position=target_position, target_orientation=target_orientation
            )

            rmpflow.update_world()

            actions = articulation_rmpflow.get_next_articulation_action()
            articulation_controller.apply_action(actions)
    simulation_app.close()


if __name__ == "__main__":
    main()
