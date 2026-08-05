from pathlib import Path

import tyro
from xrobotoolkit_teleop.simulation.mujoco_teleop_controller import MujocoTeleopController


ASSET_PATH = Path(__file__).resolve().parents[2] / "assets"


def main(
    xml_path: str = str(ASSET_PATH / "lerobot" / "scene.xml"),
    robot_urdf_path: str = str(ASSET_PATH / "lerobot" / "so101_new_calib.urdf"),
    scale_factor: float = 0.8,
    visualize_placo: bool = True,
):
    config = {
        "right_arm": {
            "link_name": "gripper_link",
            "pose_source": "right_controller",
            "control_trigger": "right_grip",
            "control_mode": "pose",
            "vis_target": "right_target",
            "gripper_config": {
                "type": "parallel",
                "gripper_trigger": "right_trigger",
                "joint_names": ["gripper"],
                "open_pos": [1.745329],
                "close_pos": [-0.174533],
            },
        },
    }

    controller = MujocoTeleopController(
        xml_path=xml_path,
        robot_urdf_path=robot_urdf_path,
        manipulator_config=config,
        scale_factor=scale_factor,
        visualize_placo=visualize_placo,
    )

    joints_task = controller.solver.add_joints_task()
    joints_task.set_joints({joint: 0.0 for joint in controller.placo_robot.joint_names()})
    joints_task.configure("joints_regularization", "soft", 1e-4)

    controller.run()


if __name__ == "__main__":
    tyro.cli(main)
