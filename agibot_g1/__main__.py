"""只读检查入口，无运动指令。"""

import argparse
import ctypes
import importlib
import json
import sys
import time

from . import AgibotG1Interface
from .telemetry import DDS_TOPIC_TYPES, ROS_DISCOVERY_TYPES


def check_env():
    if sys.version_info[:2] != (3, 10):
        raise RuntimeError("GDK 需要 Python 3.10")
    from a2d_sdk.robot import CosineCamera, RobotDds
    from cosine_bus.agibotdds_py3 import agibotdds
    from rosidl_runtime_py.utilities import get_message
    from rclpy.type_support import check_for_type_support

    native = ctypes.CDLL(agibotdds._AGIBOTDDS.__file__)
    getattr(native, "_ZN6agibot5genie9agibotdds8ShutdownEv")
    for module, name in DDS_TOPIC_TYPES.values():
        getattr(importlib.import_module(module), name)
    for name in ROS_DISCOVERY_TYPES:
        check_for_type_support(get_message(name))
    print(f"{RobotDds.__name__} / {CosineCamera.__name__} / "
          f"{len(DDS_TOPIC_TYPES)} 路 DDS / {len(ROS_DISCOVERY_TYPES)} 类 ROS 2 消息依赖正常")


def check_robot(cameras, timeout):
    with AgibotG1Interface() as robot:
        robot.start_streams(cameras=cameras)
        deadline = time.monotonic() + timeout
        while True:
            snap = robot.read_snapshot()
            state = snap["state"]
            missing = [k for k in ("hand_force", "tactile_left", "tactile_right") if state[k] is None]
            for topic in ("arm_joint_state", "neck_state", "waist_state",
                          "left_ee_data", "right_ee_data", "whole_body_status"):
                if "/hal/" + topic not in snap["streams"]:
                    missing.append("/hal/" + topic)
            for side, start in (("left", 0), ("right", 6)):
                if not robot.valid_hand_feedback(state["hand_joints"][start:start + 6]):
                    missing.append("hand_" + side)
            missing.extend(key for key in cameras if key not in snap["images"])
            if not missing or time.monotonic() >= deadline:
                break
            time.sleep(0.05)
        report = {
            "missing": missing,
            "state": {k: state[k] for k in ("arm_joints", "head_joints", "waist_joints",
                                            "hand_joints", "hand_force")},
            "tactile_sizes": {s: list(map(len, state["tactile_" + s] or []))
                              for s in ("left", "right")},
            "images": {k: [v["metadata"]["image_width"], v["metadata"]["image_height"]]
                       for k, v in snap["images"].items()},
            "topics": sorted(snap["streams"]),
        }
        print(json.dumps(report, ensure_ascii=False, indent=2))
        if missing:
            raise RuntimeError("缺少反馈，检查 Copilot、ROS 转发、相机和网络")
        robot.wait_for_state(timeout_s=1, require_head=True, require_hands=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    mode = parser.add_mutually_exclusive_group(required=True)
    mode.add_argument("--check-env", action="store_true", help="只检查依赖，不连接设备")
    mode.add_argument("--check", action="store_true", help="连接机器人，只读检查反馈")
    parser.add_argument("--cameras", nargs="*", default=["head", "hand_left", "hand_right"])
    args = parser.parse_args()
    check_env()
    if args.check:
        check_robot(args.cameras, 10)


if __name__ == "__main__":
    try:
        main()
    except (ImportError, OSError, AttributeError, ValueError, RuntimeError) as error:
        sys.exit(str(error))
