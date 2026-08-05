import argparse
import math
import time
import webbrowser
from pathlib import Path

import meshcat.transformations as tf
import numpy as np
import placo
import zmq
from placo_utils.visualization import frame_viz, robot_frame_viz, robot_viz

from xrobotoolkit_teleop.common.xr_client import XrClient
from xrobotoolkit_teleop.utils.geometry import (
    R_HEADSET_TO_WORLD,
    apply_delta_pose,
    quat_diff_as_angle_axis,
)


ARM_JOINTS = [
    "shoulder_pan",
    "shoulder_lift",
    "elbow_flex",
    "wrist_flex",
    "wrist_roll",
]
GRIPPER_JOINT = "gripper"
DEFAULT_URDF_PATH = (
    Path(__file__).resolve().parents[2]
    / "assets"
    / "lerobot"
    / "so101_new_calib.urdf"
)


class LeRobotZmqClient:##ZMQ通信客户端
    def __init__(self, endpoint: str):
        self.context = zmq.Context()
        self.socket = self.context.socket(zmq.REQ)
        self.socket.connect(endpoint)

    def request(self, payload: dict) -> dict:
        self.socket.send_json(payload)
        reply = self.socket.recv_json()
        if reply.get("ok") is not True:
            raise RuntimeError(reply.get("error", f"Bad reply: {reply}"))
        return reply

    def get_state(self) -> dict[str, float]:
        return self.request({"type": "get_state"})["state"]

    def send_action(self, action: dict[str, float]) -> dict:
        return self.request({"type": "command", "action": action})

    def close(self):
        try:
            self.request({"type": "close"})
        finally:
            self.socket.close(linger=0)
            self.context.term()


class PicoRightHandSO101Teleop:
    def __init__(
        self,
        zmq_endpoint: str,
        urdf_path: str,
        ee_link_name: str,
        control_mode: str,
        rate_hz: float,
        scale_factor: float,
        max_joint_step_deg: float,
        visualize_placo: bool,
    ):
        self.rpc = LeRobotZmqClient(zmq_endpoint)#机械臂状态（ZMQ）
        self.xr_client = XrClient()#PICO手柄数据（XR Client）
        self.ee_link_name = ee_link_name#
        self.control_mode = control_mode
        self.dt = 1.0 / rate_hz
        self.scale_factor = scale_factor
        self.max_joint_step_deg = max_joint_step_deg

        self.robot = placo.RobotWrapper(urdf_path)#加载URDF
        self.solver = placo.KinematicsSolver(self.robot)#IK引擎
        self.solver.dt = self.dt#设置控制频率
        self.solver.mask_fbase(True)#固定base（不让底座动）
        self.solver.add_kinetic_energy_regularization_task(1e-6)

        self._move_robot_to_home()#移动真实机械臂到home的函数调用
        self.joint_offsets = {joint: self.robot.get_joint_offset(joint) for joint in ARM_JOINTS}#建立“关节名字 → 这个关节在 Placo 的 q 向量里对应下标”的映射表。
        self.gripper_offset = self.robot.get_joint_offset(GRIPPER_JOINT)
        self.robot.state.q[:7] = np.array([0, 0, 0, 0, 0, 0, 1])#初始化机器人xyz和四元数

        state = self.rpc.get_state()#同步真实机械臂状态
        self._write_lerobot_state_to_placo(state)#同步真实机械臂状态
        self.robot.update_kinematics()#真实机械臂 → IK模型

        current_ee = self.robot.get_T_world_frame(self.ee_link_name)
        if self.control_mode == "position":
            self.ee_task = self.solver.add_position_task(self.ee_link_name, current_ee[:3, 3])#创建IK任务（核心）
        else:
            self.ee_task = self.solver.add_frame_task(self.ee_link_name, current_ee)
        self.ee_task.configure("right_hand_target", "soft", 1.0)

        manipulability = self.solver.add_manipulability_task(self.ee_link_name, "both", 1.0)#加约束
        manipulability.configure("manipulability", "soft", 1e-2)

        self.ref_ee_xyz = None
        self.ref_ee_quat = None
        self.ref_controller_xyz = None
        self.ref_controller_quat = None
        self.last_action = self._state_to_action_degrees(state)

        self.visualize_placo = visualize_placo
        if self.visualize_placo:#Meshcat启动
            self.viz = robot_viz(self.robot)#创建可视化器
            meshcat_url = self.viz.viewer.url()
            print(f"Open Placo/Meshcat visualization at: {meshcat_url}")
            webbrowser.open(meshcat_url)
            robot_frame_viz(self.robot, self.ee_link_name)
            self._update_viz()


    def _move_robot_to_home(self):#移动真实机械臂到home的函数
        home_action = {
            "shoulder_pan.pos": 0.0,
            "shoulder_lift.pos": -55.0,
            "elbow_flex.pos": 85.0,
            "wrist_flex.pos": -35.0,
            "wrist_roll.pos": 0.0,
            "gripper.pos": 100.0,
        }

        tol_deg = 2.0
        print(f"Moving SO101 to home: {home_action}")

        while True:
            state = self.rpc.get_state()
            current_action = self._state_to_action_degrees(state)

            action = {}
            done = True

            for joint in ARM_JOINTS:
                key = f"{joint}.pos"
                current_deg = current_action[key]
                target_deg = home_action[key]

                if abs(target_deg - current_deg) > tol_deg:
                    done = False

                step = self.max_joint_step_deg
                action[key] = float(np.clip(target_deg, current_deg - step, current_deg + step))

            action["gripper.pos"] = home_action["gripper.pos"]
            self.rpc.send_action(action)

            if done:
                print("SO101 home reached.")
                break

            time.sleep(self.dt)


    def _write_lerobot_state_to_placo(self, state: dict[str, float]):
        for joint in ARM_JOINTS:
            key = f"{joint}.pos"
            if key in state:
                self.robot.state.q[self.joint_offsets[joint]] = math.radians(float(state[key]))

        gripper_key = f"{GRIPPER_JOINT}.pos"
        if gripper_key in state:
            # LeRobot SO101 gripper is 0..100. The URDF jaw joint is angular.
            # This is only for visualization; the IK end-effector does not depend on the moving jaw.
            pct = np.clip(float(state[gripper_key]) / 100.0, 0.0, 1.0)
            self.robot.state.q[self.gripper_offset] = -0.174533 + pct * (1.74533 + 0.174533)

    def _state_to_action_degrees(self, state: dict[str, float]) -> dict[str, float]:
        return {f"{joint}.pos": float(state[f"{joint}.pos"]) for joint in ARM_JOINTS if f"{joint}.pos" in state}
#从真实机械臂返回的 state 里面，提取出机械臂 5 个手臂关节的当前位置，整理成一个 action 字典。
    def _process_right_controller_pose(self):#PICO → 位姿变化
        xr_pose = self.xr_client.get_pose_by_name("right_controller")#读取PICO数据，xr_pose=[x,y,z,qw,qx,qy,qz]
        controller_xyz = np.array([xr_pose[0], xr_pose[1], xr_pose[2]], dtype=float)#转换坐标系
        controller_quat = np.array([xr_pose[6], xr_pose[3], xr_pose[4], xr_pose[5]], dtype=float)#四元数旋转转换

        controller_xyz = R_HEADSET_TO_WORLD @ controller_xyz#把手柄位置（在哪里）从头显坐标系转换到机械臂所在的世界坐标系

        R_transform = np.eye(4)#构建单位矩阵
        R_transform[:3, :3] = R_HEADSET_TO_WORLD#把左上角 3×3 替换成坐标转换旋转矩阵。
        R_quat = tf.quaternion_from_matrix(R_transform)#把坐标转换矩阵转成四元数
        controller_quat = tf.quaternion_multiply(
            tf.quaternion_multiply(R_quat, controller_quat),
            tf.quaternion_conjugate(R_quat),
        )#把手柄姿态（朝向）也从头显坐标系转换到世界坐标系

        if self.ref_controller_xyz is None:#记录“初始参考点”,记录“起始手的位置”
            self.ref_controller_xyz = controller_xyz.copy()
            self.ref_controller_quat = controller_quat.copy()
            return np.zeros(3), np.zeros(3)

        delta_xyz = (controller_xyz - self.ref_controller_xyz) * self.scale_factor#计算位移（核心）,手动移动多少 → 机械臂移动多少
        delta_rot = quat_diff_as_angle_axis(self.ref_controller_quat, controller_quat)#得到旋转轴 + 角度
        return delta_xyz, delta_rot

    def _make_target_action(self, current_action: dict[str, float], gripper_pos: float) -> dict[str, float]:
        action = {}#current_action是真实机械臂当前的关节角度，单位是度。夹爪目标开合程度，范围一般是 0~100。创建空字典，这个字典最后会变成发送给真实机械臂的控制命令
        for joint in ARM_JOINTS:#遍历五个机械臂关节
            target_deg = math.degrees(float(self.robot.state.q[self.joint_offsets[joint]]))#从 Placo 模型里读取 IK 算出来的目标关节角
            current_deg = current_action.get(f"{joint}.pos", target_deg)#获取真实机械臂当前关节角
            if self.max_joint_step_deg > 0:#限制每一帧最大移动角度
                target_deg = float(np.clip(target_deg, current_deg - self.max_joint_step_deg, current_deg + self.max_joint_step_deg))
            action[f"{joint}.pos"] = target_deg

        action[f"{GRIPPER_JOINT}.pos"] = float(np.clip(gripper_pos, 0.0, 100.0))
        return action
#把 Placo IK 算出来的目标关节角，转换成真实 LeRobot 可以执行的 action 指令，同时给每个关节加一个“单步最大变化限制”，防止机械臂突然猛动。
    def _set_task_to_current_ee(self):
        current_ee = self.robot.get_T_world_frame(self.ee_link_name)
        if self.control_mode == "position":
            self.ee_task.target_world = current_ee[:3, 3]
        else:
            self.ee_task.T_world_frame = current_ee

    def _update_viz(self):
        self.viz.display(self.robot.state.q)
        robot_frame_viz(self.robot, self.ee_link_name)
        if self.control_mode == "position":
            target = np.eye(4)
            target[:3, 3] = self.ee_task.target_world
            frame_viz("right_hand_target", target)
        else:
            frame_viz("right_hand_target", self.ee_task.T_world_frame)

    def run(self):#主循环
        print("PICO right controller teleop is running.")
        print("Hold right grip to move the arm. Use right trigger for the gripper. Press Ctrl+C to stop.")
        while True:#每一帧做什么
            start = time.perf_counter()
            state = self.rpc.get_state()#读取机械臂状态
            self._write_lerobot_state_to_placo(state)#更新IK模型
            self.robot.update_kinematics()#更新forward kinematics

            active = self.xr_client.get_key_value_by_name("right_grip") > 0.9#读取PICO按钮,如果按住 grip,进入遥操作模式如下if active
            trigger = self.xr_client.get_key_value_by_name("right_trigger")
            gripper_pos = trigger * 100.0

            if active:
                if self.ref_ee_xyz is None:#记录参考姿态，参考末端位置
                    current_ee = self.robot.get_T_world_frame(self.ee_link_name)#从 Placo 模型里获取末端执行器的当前位姿。是4*4位姿矩阵
                    self.ref_ee_xyz = current_ee[:3, 3].copy()#记录机械臂末端当前位置，从位姿矩阵中的x，y，z提取xyz位置部分
                    self.ref_ee_quat = tf.quaternion_from_matrix(current_ee)#把当前末端的旋转矩阵转换成四元数，虽然是position但是依然记录姿态保证pose模式使用。
                    self.ref_controller_xyz = None#清空手柄参考点
                    self.ref_controller_quat = None#清空手柄参考点
                    print("Right grip activated. Captured current robot/tool pose as the reference.")

                delta_xyz, delta_rot = self._process_right_controller_pose()#计算delta
                target_xyz, target_quat = apply_delta_pose(#IK目标生成,生成目标位姿
                    self.ref_ee_xyz,
                    self.ref_ee_quat,
                    delta_xyz,
                    delta_rot,
                )#初始末端位置 + 手柄变化

                if self.control_mode == "position":
                    self.ee_task.target_world = target_xyz
                else:
                    target_pose = tf.quaternion_matrix(target_quat)
                    target_pose[:3, 3] = target_xyz
                    self.ee_task.T_world_frame = target_pose

                try:
                    self.solver.solve(True)#IK求解（最关键），从末端位姿反推出每个关节转多少度，Placo 求完 IK 后，结果会写在self.robot.state.q
                except RuntimeError as exc:
                    print(f"IK failed, keeping the previous target: {exc}")#如果IK失败，不要让程序直接崩溃，而是打印错误，继续运行

                action = self._make_target_action(self._state_to_action_degrees(state), gripper_pos)#把IK结果变成机械臂命令
                self.last_action = action#保存上一帧动作
                self.rpc.send_action(action)#发送控制
            else:
                if self.ref_ee_xyz is not None:
                    print("Right grip released. Robot arm target is no longer updated.")
                    self.ref_ee_xyz = None
                    self.ref_ee_quat = None
                    self.ref_controller_xyz = None
                    self.ref_controller_quat = None
                self._set_task_to_current_ee()
                self.rpc.send_action({f"{GRIPPER_JOINT}.pos": gripper_pos})#发送控制

            if self.visualize_placo:
                self._update_viz()

            elapsed = time.perf_counter() - start
            if elapsed < self.dt:
                time.sleep(self.dt - elapsed)

    def close(self):
        self.rpc.close()
        self.xr_client.close()


def main():
    parser = argparse.ArgumentParser(description="Control one LeRobot SO101 follower with the PICO right controller via ZMQ.")
    parser.add_argument("--zmq-endpoint", default="tcp://127.0.0.1:5556")
    parser.add_argument("--urdf-path", default=str(DEFAULT_URDF_PATH))
    parser.add_argument("--ee-link-name", default="gripper_frame_link")
    parser.add_argument("--control-mode", choices=["position", "pose"], default="position")
    parser.add_argument("--rate-hz", type=float, default=30.0)
    parser.add_argument("--scale-factor", type=float, default=0.8)
    parser.add_argument("--max-joint-step-deg", type=float, default=2.0)
    parser.add_argument("--visualize-placo", action="store_true")
    args = parser.parse_args()

    controller = PicoRightHandSO101Teleop(
        zmq_endpoint=args.zmq_endpoint,
        urdf_path=args.urdf_path,
        ee_link_name=args.ee_link_name,
        control_mode=args.control_mode,
        rate_hz=args.rate_hz,
        scale_factor=args.scale_factor,
        max_joint_step_deg=args.max_joint_step_deg,
        visualize_placo=args.visualize_placo,
    )
    try:
        controller.run()
    except KeyboardInterrupt:
        print("Stopping PICO teleop.")
    finally:
        controller.close()


if __name__ == "__main__":
    main()
