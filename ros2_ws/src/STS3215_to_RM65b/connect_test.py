#!/usr/bin/env python3
import argparse
from Robotic_Arm.rm_robot_interface import RoboticArm, rm_thread_mode_e


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--ip", default="192.168.1.18")
    parser.add_argument("--port", type=int, default=8080)
    args = parser.parse_args()

    robot = RoboticArm(rm_thread_mode_e.RM_TRIPLE_MODE_E)
    handle = robot.rm_create_robot_arm(args.ip, args.port)

    # 某些 SDK handle 可能不是 None 但内部失败，这里仅做最基本输出
    try:
        print("机械臂ID：", handle.id)
    except Exception:
        print("机械臂 handle 创建失败（无法读取 handle.id）")
        return

    code, info = robot.rm_get_arm_software_info()
    if code != 0:
        print(f"Failed to get arm software information, Error code: {code}")
        return

    print("\n================== Arm Software Information ==================")
    print("Arm Model: ", info.get("product_version"))
    algo = info.get("algorithm_info", {})
    ctrl = info.get("ctrl_info", {})
    dyn = info.get("dynamic_info", {})
    plan = info.get("plan_info", {})
    print("Algorithm Library Version: ", algo.get("version"))
    print("Control Layer Software Version: ", ctrl.get("version"))
    print("Dynamics Version: ", dyn.get("model_version"))
    print("Planning Layer Software Version: ", plan.get("version"))
    print("==============================================================\n")


if __name__ == "__main__":
    main()