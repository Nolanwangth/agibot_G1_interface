"""各话题只保留最新一帧。回调不解码图像，也不写磁盘。"""

import copy
import threading
import time

import numpy as np

from .camera_capture import CameraCapture
from .telemetry import RawTelemetryCollector


class Streams:
    def __init__(self, robot, cameras, tactile_topics):
        self._lock = threading.Lock()
        self._messages = {}
        self._images = {}
        self.telemetry = RawTelemetryCollector(robot, self, tactile_topics=tactile_topics)
        self.camera = CameraCapture(self, channels=cameras) if cameras is None or cameras else None

    def start(self):
        self.telemetry.start()
        if self.camera:
            self.camera.start()

    def stop(self):
        try:
            if self.camera:
                self.camera.stop()
        finally:
            self.telemetry.stop()

    def submit(self, event):
        if event["kind"] == "raw_feedback":
            with self._lock:
                self._messages[event["topic"]] = event
        return True

    def write_camera_frame(self, channel, payload, metadata):
        with self._lock:
            self._images[channel] = {"payload": payload, "metadata": metadata}
        return True

    def status(self):
        return {"telemetry": self.telemetry.status(),
                "camera": self.camera.status() if self.camera else None}

    def read(self, max_age_s, include_images):
        """过滤过旧的接收记录。源时钟彼此独立，不能用来计算本机延迟。"""
        if not np.isfinite(max_age_s) or max_age_s <= 0:
            raise ValueError("max_age_s 必须为正有限数")
        self.telemetry.raise_if_failed()
        if self.camera:
            self.camera.raise_if_failed()
        with self._lock:
            messages = self._messages.copy()
            images = self._images.copy() if include_images else {}
        now = time.monotonic_ns()
        cutoff = now - max_age_s * 1e9
        raw = {key: item for key, item in messages.items() if item["received_monotonic_ns"] >= cutoff}
        frames = {key: item for key, item in images.items()
                  if item["metadata"]["received_monotonic_ns"] >= cutoff}
        return {"received_monotonic_ns": now, "streams": copy.deepcopy(raw), "images": copy.deepcopy(frames)}


def decode_image(frame):
    """彩色图返回 RGB uint8，Z16 返回 H×W uint16 原始计数。"""
    import cv2

    data, meta = frame["payload"], frame["metadata"]
    h, w = meta["image_height"], meta["image_width"]
    if meta["payload_kind"] == "raw_depth":
        if len(data) != h * w * 2:
            raise ValueError("Z16 图像长度错误")
        dtype = "<u2" if meta["depth_byte_order"] == "little" else ">u2"
        return np.frombuffer(data, dtype=dtype).reshape(h, w)
    buf = np.frombuffer(data, np.uint8)
    if meta["payload_kind"] == "encoded_image":
        bgr = cv2.imdecode(buf, cv2.IMREAD_COLOR)
        if bgr is None or bgr.shape[:2] != (h, w):
            raise ValueError("图像解码失败或尺寸不符")
        return cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB)
    color = meta["color_format_name"]
    if color in ("RGB", "RGB8", "RS2_FORMAT_RGB8"):
        return buf.reshape(h, w, 3)
    if color in ("BGR", "BGR8", "RS2_FORMAT_BGR8"):
        return cv2.cvtColor(buf.reshape(h, w, 3), cv2.COLOR_BGR2RGB)
    raise ValueError(f"不支持的图像格式 {color}")


def sensor_state(streams, tactile_topics):
    """腕力和触觉分别来自 ArmState 和 EndForceState，缺失时保留 None。"""
    state = {}
    for side, topic in zip(("left", "right"), tactile_topics):
        arm = streams.get(f"/hal/{side}_arm_data", {}).get("data", {})
        hand = streams.get(f"/hal/{side}_ee_data", {}).get("data", {})
        force = streams.get(topic, {}).get("data", {}).get("force", [])
        wrench = arm.get("force_data", [])
        state["wrench_" + side] = wrench if len(wrench) == 6 else None
        state["force_coordinate_" + side] = arm.get("force_coordinate")
        state["arm_motors_" + side] = arm.get("motor_states")
        state["hand_motors_" + side] = hand.get("end_state")
        regions = [part.get("data", []) for part in force]
        sizes = tuple(map(len, regions))
        state["tactile_" + side] = regions if sizes == (35, 60, 60, 60, 32, 55) else None
    left, right = state["wrench_left"], state["wrench_right"]
    state["hand_force"] = left + right if left and right else None
    return state
