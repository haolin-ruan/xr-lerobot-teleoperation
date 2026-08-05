import argparse
import logging
from typing import Any

import zmq

from lerobot.robots.so_follower.config_so_follower import SOFollowerRobotConfig
from lerobot.robots.so_follower.so_follower import SOFollower


JOINT_KEYS = [
    "shoulder_pan.pos",
    "shoulder_lift.pos",
    "elbow_flex.pos",
    "wrist_flex.pos",
    "wrist_roll.pos",
    "gripper.pos",
]
#从臂的6个关节名字

def keep_joint_state_only(observation: dict[str, Any]) -> dict[str, float]:
    return {key: float(observation[key]) for key in JOINT_KEYS if key in observation}
#把复杂 observation 过滤成“纯关节状态”预处理观测到的机械臂数据

def main():
    parser = argparse.ArgumentParser(description="Expose a LeRobot SO101 follower over a tiny ZMQ JSON protocol.")
    parser.add_argument("--bind", default="tcp://127.0.0.1:5556")#ZMQ服务器地址
    parser.add_argument("--port", required=True, help="Serial port for the SO101 follower, for example COM3.")#SO101机械臂串口
    parser.add_argument("--id", default="pico_so101_follower")#校准文件，确认校准文件需要什么姿态？？？
    parser.add_argument("--max-relative-target", type=float, default=2.0)#限制关节变化幅度（防抖/防暴走）
    parser.add_argument("--no-calibrate", action="store_true")#限制关节变化幅度（防抖/防暴走）
    args = parser.parse_args()

    logging.basicConfig(level=logging.INFO)

    config = SOFollowerRobotConfig(
        id=args.id,
        port=args.port,
        use_degrees=True,
        max_relative_target=args.max_relative_target,
        cameras={},
    )

    robot = SOFollower(config)#连接串口
    robot.connect(calibrate=not args.no_calibrate)#读取校准文件

    context = zmq.Context()
    socket = context.socket(zmq.REP)#ZMQ服务器（核心）
    socket.bind(args.bind)
    print(f"SO101 ZMQ robot server listening on {args.bind}")

    try:
        while True:
            request = socket.recv_json()#等待外部发送 JSON 指令，支持ping（测试连接），get_state（读取关节），command（发送控制指令），close（关闭服务器）
            req_type = request.get("type")

            try:
                if req_type == "ping":
                    socket.send_json({"ok": True, "message": "pong"})
                elif req_type == "get_state":
                    state = keep_joint_state_only(robot.get_observation())
                    socket.send_json({"ok": True, "state": state, "units": "degrees"})
                elif req_type == "command":
                    action = {key: float(value) for key, value in request.get("action", {}).items()}
                    sent_action = robot.send_action(action)
                    socket.send_json({"ok": True, "sent_action": sent_action, "units": "degrees"})
                elif req_type == "close":
                    socket.send_json({"ok": True})
                    break
                else:
                    socket.send_json({"ok": False, "error": f"Unknown request type: {req_type}"})
            except Exception as exc:
                socket.send_json({"ok": False, "error": repr(exc)})
    except KeyboardInterrupt:
        print("Stopping SO101 ZMQ robot server.")
    finally:
        robot.disconnect()
        socket.close(linger=0)
        context.term()
# 断开机械臂
# 关闭ZMQ
# 释放资源

if __name__ == "__main__":
    main()
