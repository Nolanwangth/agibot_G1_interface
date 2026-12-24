"""智元 G1 传感器读取和机器人控制。"""

from __future__ import annotations

import ctypes
import inspect
import time

import numpy as np

from .streams import Streams, sensor_state

ARM_JOINT_NAMES = tuple(
    [f"idx{20 + i}_arm_l_joint{i}" for i in range(1, 8)]
    + [f"idx{60 + i}_arm_r_joint{i}" for i in range(1, 8)]
)
DEFAULT_TACTILE = ("/hal/left_ee_force", "/hal/right_ee_force")


# ROH 电机反馈范围，按 M1 到 M6 排列，单位为度。
_HAND_MIN_DEG = np.array([2.2, 100.2, 97.8, 101.4, 98.8, 1.0])
_HAND_MAX_DEG = np.array([36.75, 176.0, 173.8, 174.3, 172.6, 89.8])


class AgibotG1Interface:
    """构造时不连接；双臂顺序为左 7 + 右 7，单位 rad。"""

    def __init__(self, *, execute=False):
        self._execute = execute is True
        self._streams = None
        self._wheel_active = False
        self.robot = None
        self._shutdown = None

    def connect(self):
        """使用 scripts/env.sh 中的官方 DDS 网络配置。"""
        if self.robot is not None:
            raise RuntimeError("设备已连接")
        from a2d_sdk.robot import RobotDds
        from cosine_bus.agibotdds_py3 import agibotdds

        # cosine-bus 2.0 的 Python shutdown 持有 GIL 等待订阅线程，可能死锁。
        # CDLL 调用同一个官方 void Shutdown()，等待期间释放 GIL，让回调完成。
        native = ctypes.CDLL(agibotdds._AGIBOTDDS.__file__)
        self._shutdown = getattr(native, "_ZN6agibot5genie9agibotdds8ShutdownEv")
        self._shutdown.argtypes = []
        self._shutdown.restype = None
        self.robot = RobotDds()
        time.sleep(0.5)  # 官方示例的资源初始化等待；头腰反馈比双臂周期慢。

    def start_streams(self, *, cameras=None, tactile_topics=DEFAULT_TACTILE):
        """连接后开启 DDS、ROS 和相机。cameras=None 订阅全部，空序列关闭相机。"""
        if self.robot is None or self._streams is not None:
            raise RuntimeError("请先连接，只能启动一次订阅")
        topics = tuple(tactile_topics)
        if len(topics) != 2 or topics[0] == topics[1] or not all(topics):
            raise ValueError("需要两个不同的左右手触觉话题")
        self._tactile_topics = topics
        self._streams = Streams(self.robot, cameras, topics)
        self._streams.start()

    def stream_status(self):
        if self._streams is None:
            raise RuntimeError("请先调用 start_streams()")
        return self._streams.status()

    def read_snapshot(self, *, max_age_s=0.5, include_images=True):
        """读取关节、传感器和各路原始消息。各流独立采样，没有插值。"""
        if self._streams is None:
            raise RuntimeError("请先调用 start_streams()")
        out = self._streams.read(max_age_s, include_images)
        out["state"] = self.read_state()
        out["state"].update(sensor_state(out["streams"], self._tactile_topics))
        return out

    def _require_control(self):
        if self.robot is None or not self._execute:
            raise PermissionError("未连接或只读。下发需要 execute=True")

    def _read_posture_state(self, name):
        joints, timestamp = getattr(self.robot, f"{name}_joint_states")()
        buffer = getattr(self.robot, f"_{name}_buffer", None)
        if buffer is not None:
            # 当前 SDK 的头腰 getter 未拷贝消息 header；buffer 保存了源时间戳。
            buffered_joints, buffered_timestamp = buffer.read_latest()
            if buffered_joints is not None:
                joints = buffered_joints
            timestamp = (buffered_timestamp if buffered_joints is not None
                         and buffered_timestamp is not None else 0)
        return joints, timestamp

    def _optional_sdk_attr(self, name):
        # 只访问 SDK 实际提供的可选属性。
        try:
            inspect.getattr_static(self.robot, name)
        except AttributeError:
            return None
        return getattr(self.robot, name)

    @staticmethod
    def valid_hand_feedback(values_deg):
        """检查 ROH 六电机反馈，排除上电时的全零和不完整帧。"""
        try:
            joints = np.asarray(values_deg, dtype=float)
        except (TypeError, ValueError):
            return False
        return (joints.shape == (6,) and bool(np.isfinite(joints).all())
                and bool((joints >= np.maximum(0.5, _HAND_MIN_DEG - 2.0)).all())
                and bool((joints <= _HAND_MAX_DEG + 2.0).all()))

    def _read_hand_side(self, side):
        buffer = self._optional_sdk_attr(f"_{side}_ee_buffer")
        state = self._optional_sdk_attr(f"_{side}_ee_states")
        if buffer is not None:
            status = self._optional_sdk_attr(f"_{side}_end_status")
            hand_type = status if status in ("hand", "gripper") else "unknown"
            motors, timestamp = buffer.read_latest()
        else:
            type_code = getattr(state, "type", None) if state is not None else None
            hand_type = "hand" if type_code == 1 else "gripper" if type_code == 2 else "unknown"
            motors = getattr(state, "end_state", None) if state is not None else None
            stamp = getattr(getattr(state, "header", None), "stamp", None)
            try:
                timestamp = int(stamp.sec) * 1_000_000_000 + int(stamp.nanosec) if stamp is not None else 0
            except (TypeError, ValueError, AttributeError):
                timestamp = 0
        try:
            timestamp = int(timestamp) if timestamp is not None and motors is not None else 0
        except (TypeError, ValueError, OverflowError):
            timestamp = 0
        positions = [None] * 6
        if hand_type == "hand" and motors is not None and len(motors) == 6:
            positions = [getattr(motor, "position", None) for motor in motors]
        return positions, timestamp, hand_type

    def read_hand_state(self):
        """左右各六轴，保留角度值、两侧时间戳和设备类型。"""
        values = []
        timestamps, types = {}, {}
        for side in ("left", "right"):
            positions, timestamp, hand_type = self._read_hand_side(side)
            values.extend(positions)
            timestamps[side], types[side] = timestamp, hand_type
        return {"hand_joints": values, "hand_timestamps_ns": timestamps, "hand_types": types}

    def read_state(self):
        """保留 GDK 原始反馈，并提供按名称索引的关节位置。"""
        arm, arm_timestamp = self.robot.arm_joint_states()
        waist, waist_timestamp = self._read_posture_state("waist")
        head, head_timestamp = self._read_posture_state("head")
        arm, waist, head = list(arm), list(waist), list(head)
        joints = dict(zip(ARM_JOINT_NAMES, arm))
        if len(waist) == 2 and all(value is not None for value in waist):
            joints.update(idx02_body_joint2=float(waist[0]), idx01_body_joint1=float(waist[1]))
        if len(head) == 2 and all(value is not None for value in head):
            joints.update(idx11_head_joint1=float(np.deg2rad(head[0])),
                          idx12_head_joint2=float(np.deg2rad(head[1])))
        return {
            "arm_joints": arm,
            "arm_timestamp_ns": int(arm_timestamp),
            "waist_joints": waist,
            "waist_timestamp_ns": int(waist_timestamp),
            "head_joints": head,
            "head_timestamp_ns": int(head_timestamp),
            "joint_positions": joints,
            **self.read_hand_state(),
        }

    def wait_for_state(self, timeout_s=5.0, *, require_head=False, require_hands=False):
        """等待双臂、腰及可选头部/双手反馈；此过程不发送运动指令。"""
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            state = self.read_state()
            arm = np.asarray(state["arm_joints"], dtype=float)
            waist = np.asarray(state["waist_joints"], dtype=float)
            head = np.asarray(state["head_joints"], dtype=float) if require_head else None
            hands_ready = True
            if require_hands:
                hands = state.get("hand_joints", [])
                hands_ready = (len(hands) == 12 and all(
                    state.get("hand_types", {}).get(side) == "hand"
                    and state.get("hand_timestamps_ns", {}).get(side, 0) > 0
                    and self.valid_hand_feedback(hands[start:start + 6])
                    for side, start in (("left", 0), ("right", 6))
                ))
            if (arm.shape == (14,) and np.isfinite(arm).all() and state["arm_timestamp_ns"] > 0
                    and waist.shape == (2,) and np.isfinite(waist).all()
                    and (not require_head or (head.shape == (2,) and np.isfinite(head).all()
                                             and state["head_timestamp_ns"] > 0
                                             and state["waist_timestamp_ns"] > 0))
                    and hands_ready):
                return state
            time.sleep(0.02)
        required = "双臂/腰部/头部" if require_head else "双臂/腰部"
        if require_hands:
            required += "/双手"
        raise TimeoutError(f"未收到完整的{required}反馈，请确认已进入 Copilot 模式并加载硬件 env.sh。")

    def send_command(self, command):
        """14 维绝对关节位置，直接调用官方 move_arm。"""
        joints = np.asarray(command, dtype=float)
        if joints.shape != (14,) or not np.isfinite(joints).all():
            raise ValueError("双臂指令必须是 14 个有限弧度值。")
        self._require_control()
        self.robot.move_arm(joints.tolist())

    def send_posture_command(self, *, head=None, waist=None):
        """头部 [yaw, pitch] 使用 rad；腰部 [pitch, lift] 使用 rad、m。"""
        commands = {}
        for name, values in (("head", head), ("waist", waist)):
            if values is None:
                continue
            label = "头部" if name == "head" else "腰部"
            try:
                joints = np.asarray(values, dtype=float)
            except (TypeError, ValueError) as error:
                raise ValueError(f"{label}指令必须是 2 个有限数值。") from error
            if joints.shape != (2,) or not np.isfinite(joints).all():
                raise ValueError(f"{label}指令必须是 2 个有限数值。")
            commands[name] = joints.tolist()
        if not commands:
            return
        self._require_control()
        head_joints, waist_joints = commands.get("head"), commands.get("waist")
        if waist_joints is not None:
            waist_joints[1] *= 100.0  # 官方 BodyPose 服务的升降目标使用 cm。
            if not np.isfinite(waist_joints[1]):
                raise ValueError("腰部升降目标换算为 cm 后必须是有限数值。")
        if head_joints is not None and waist_joints is not None:
            self.robot.move_head_and_waist(head_joints, waist_joints)
        elif head_joints is not None:
            self.robot.move_head(head_joints)
        elif waist_joints is not None:
            self.robot.move_waist(waist_joints)

    def send_hand_command(self, *, left=None, right=None):
        """仅下发指定侧，M1 到 M6 的绝对角度，单位 rad。"""
        commands = {}
        for side, values in (("left", left), ("right", right)):
            if values is None:
                continue
            try:
                joints = np.asarray(values, dtype=float)
            except (TypeError, ValueError) as error:
                raise ValueError(f"{side} 手指令必须是 6 个有限弧度值。") from error
            if joints.shape != (6,) or not np.isfinite(joints).all():
                raise ValueError(f"{side} 手指令必须是 6 个有限弧度值。")
            commands[side] = joints.tolist()
        if not commands:
            return
        self._require_control()
        from sensor_msgs_pb.msg.JointState_pb2 import JointState

        messages = []
        for side, joints in commands.items():
            message = JointState()
            message.position.extend(joints)
            messages.append((getattr(self.robot, f"_{side}_ee_cmd_publisher"), message))
        for publisher, message in messages:
            publisher.publish(message)

    def send_wheel_command(self, linear, angular):
        """底盘线速度 m/s、角速度 rad/s。调用方负责持续控制并发零速停止。"""
        self._require_control()
        speed = np.asarray([linear, angular], dtype=float)
        if speed.shape != (2,) or not np.isfinite(speed).all():
            raise ValueError("底盘速度必须是两个有限标量")
        self.robot.move_wheel(*speed.tolist())
        self._wheel_active = bool(speed.any())

    def close(self):
        """先停底盘和订阅，再关 DDS。双臂、头腰、双手不自动回位。"""
        if self.robot is None:
            return
        try:
            if self._wheel_active:
                self.send_wheel_command(0.0, 0.0)
        finally:
            try:
                if self._streams:
                    self._streams.stop()
            finally:
                self._shutdown()
                self._streams = self.robot = self._shutdown = None

    def __enter__(self):
        self.connect()
        return self

    def __exit__(self, *_):
        self.close()
