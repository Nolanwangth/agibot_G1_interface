"""Lossless feedback capture alongside an already connected GDK robot.

Construction imports no device SDK. ``start`` creates a separate DDS node, never
initializes or shuts down the process-wide DDS runtime, and leaves control-node
callbacks untouched. The sink's ``submit(dict) -> bool`` must be nonblocking.
"""

from __future__ import annotations

import base64
from collections.abc import Mapping, Sequence
import importlib
import math
import re
import sys
import threading
import time
import uuid

DDS_TOPIC_TYPES = {
    "/hal/arm_joint_state": ("sensor_msgs_pb.msg.JointState_pb2", "JointState"),
    "/hal/left_arm_data": ("genie_msgs_pb.msg.ArmState_pb2", "ArmState"),
    "/hal/right_arm_data": ("genie_msgs_pb.msg.ArmState_pb2", "ArmState"),
    "/hal/neck_state": ("genie_msgs_pb.msg.HeadState_pb2", "HeadState"),
    "/hal/waist_state": ("genie_msgs_pb.msg.WaistState_pb2", "WaistState"),
    "/hal/left_ee_data": ("genie_msgs_pb.msg.EndState_pb2", "EndState"),
    "/hal/right_ee_data": ("genie_msgs_pb.msg.EndState_pb2", "EndState"),
    "/hal/position": ("genie_msgs_pb.msg.Position_pb2", "Position"),
    "/hal/batt_state": ("genie_msgs_pb.msg.BatteryStatus_pb2", "BatteryStatus"),
    "/hal/whole_body_status": ("genie_msgs_pb.msg.WholeBodyStatus_pb2", "WholeBodyStatus"),
    "/wbc/motion_control_status": ("genie_msgs_pb.msg.MotionControlStatus_pb2", "MotionControlStatus"),
    "/hal/map": ("nav_msgs_pb.msg.OccupancyGrid_pb2", "OccupancyGrid"),
    "/hal/chassis_info": ("genie_msgs_pb.msg.AGVInfo_pb2", "AGVInfo"),
    "/wbc/arm_command": ("sensor_msgs_pb.msg.JointState_pb2", "JointState"),
    "/wbc/head_command": ("sensor_msgs_pb.msg.JointState_pb2", "JointState"),
    "/wbc/waist_command": ("sensor_msgs_pb.msg.JointState_pb2", "JointState"),
    "/wbc/left_ee_command": ("sensor_msgs_pb.msg.JointState_pb2", "JointState"),
    "/wbc/right_ee_command": ("sensor_msgs_pb.msg.JointState_pb2", "JointState"),
    "/mbc/wheel_command": ("geometry_msgs_pb.msg.TwistStamped_pb2", "TwistStamped"),
    "/wbc/model_predict": ("genie_msgs_pb.msg.TrajectoryTrackingControl_pb2", "TrajectoryTrackingControl"),
    "/wbc/retarget": ("genie_msgs_pb.msg.ReactiveControl_pb2", "ReactiveControl"),
}
TACTILE_ROS_TYPE = "genie_msgs/msg/EndForceState"
ROS_DISCOVERY_TYPES = (
    TACTILE_ROS_TYPE,
    "sensor_msgs/msg/CameraInfo",
    "sensor_msgs/msg/Imu",
    "nav_msgs/msg/Odometry",
)
DDS_TOPIC_UNITS = {
    "/hal/arm_joint_state": {"position": "rad", "velocity": "unknown", "effort": "unknown"},
    "/hal/left_arm_data": {
        "motor_states.position": "rad",
        "motor_states.velocity": "RPM",
        "motor_states.current": "mA",
        "motor_states.voltage": "V",
        "motor_states.temperature": "degC",
        "motor_states.effort": "unknown",
        "force_data": ["N", "N", "N", "N*m", "N*m", "N*m"],
    },
    "/hal/neck_state": {"motor_states.position": "rad", "other_motor_fields": "unknown"},
    "/hal/waist_state": {
        "motor_states.position[joint_body_pitch]": "rad",
        "motor_states.position[joint_lift_body]": "m",
        "other_motor_fields": "reserved/unknown",
    },
    "/hal/left_ee_data": {
        "end_state.position": "device-dependent; this robot ROH: deg",
        "other_motor_fields": "device-dependent/unknown",
    },
    "/hal/position": {
        "agv_pos_x/agv_pos_y/agv_pos_z/odom_x/odom_y/odom_z": "m",
        "agv_angle/odom_angle": "rad",
        "linear_speed": "m/s",
        "angular_speed": "rad/s",
        "acc_x/acc_y/acc_z/gyro_x/gyro_y/gyro_z/roll/pitch/yaw": "unknown",
    },
    "/hal/batt_state": {"energy": "%", "voltage": "V", "current": "A", "capacity": "Ah", "temperature": "degC"},
    "/hal/whole_body_status": {"error/status fields": "codes/flags; no physical unit"},
    "/wbc/motion_control_status": {"frame_poses.position": "m", "frame_poses.orientation": "unit quaternion"},
    "/hal/map": {"info.resolution": "m/cell", "info.origin.position": "m", "data": "occupancy code"},
    "/hal/chassis_info": {"max_linear_speed": "unknown", "max_angular_speed": "unknown",
                          "min_collision_distance": "unknown"},
    "/wbc/arm_command": {"position": "rad", "other_fields": "unknown"},
    "/wbc/head_command": {"position": "rad", "other_fields": "unknown"},
    "/wbc/waist_command": {"position": "unknown legacy-topic convention"},
    "/wbc/left_ee_command": {"position": "device-dependent/unknown"},
    "/mbc/wheel_command": {"twist.linear": "m/s", "twist.angular": "rad/s"},
    "/wbc/model_predict": {"control payload fields": "unknown; retain native schema conventions"},
    "/wbc/retarget": {"control payload fields": "unknown; retain native schema conventions"},
}
DDS_TOPIC_UNITS["/hal/right_arm_data"] = DDS_TOPIC_UNITS["/hal/left_arm_data"]
DDS_TOPIC_UNITS["/hal/right_ee_data"] = DDS_TOPIC_UNITS["/hal/left_ee_data"]
DDS_TOPIC_UNITS["/wbc/right_ee_command"] = DDS_TOPIC_UNITS["/wbc/left_ee_command"]
DDS_TOPIC_SOURCE_NOTES = {
    "/hal/arm_joint_state": "Raw sensor_msgs JointState; do not infer torque or current semantics from effort's name.",
    "/hal/left_arm_data": "Raw ArmState, preserving all motor and wrench fields. Effort unit/validity unverified; current is a separate field.",
    "/hal/neck_state": "Raw motor position is rad; the public GDK head getter converts it to deg. Other fields may be reserved.",
    "/hal/waist_state": "Use motor names to distinguish pitch and lift. Manufacturer marks other motor fields reserved; preserve without treating them as measurements.",
    "/hal/left_ee_data": "Interpret position using EndState.type and end model. This robot uses ROH degrees; gripper units require confirmation.",
    "/hal/position": "Installed Position schema has incomplete/inconsistent IMU unit comments; preserve values without assigning SI IMU units. Reserved fields may be unpopulated.",
    "/hal/batt_state": "BatteryStatus units follow the installed message schema; energy convention is marked TODO by the supplier.",
    "/hal/whole_body_status": "Raw hardware flags and error codes; a schema declaration does not confirm a topic is publishing.",
    "/wbc/motion_control_status": "Model-derived frames and self-collision pairs in the message header frame; not independent external pose sensing.",
    "/hal/map": "OccupancyGrid topic is used by the installed GDK Slam class; recording does not request mapping or navigation.",
    "/hal/chassis_info": "Published AGV configuration used by the installed GDK Slam getter. These are configured limits, not measured chassis motion; no RPC is sent.",
    "/wbc/arm_command": "Observed bus command, potentially from another client; not proof of actuator execution.",
    "/wbc/head_command": "Observed legacy bus command; the application normally controls head/waist through BodyPose RPC.",
    "/wbc/waist_command": "Legacy topic units unverified. Application BodyPose command boundaries are recorded separately in SI/rad and SDK cm.",
    "/wbc/left_ee_command": "Observed end command; units depend on tool and command path, not uniformly rad.",
    "/mbc/wheel_command": "Observed TwistStamped command; not measured chassis velocity.",
    "/wbc/model_predict": "Observed trajectory-tracking bus action used by installed MotionController; retain source fields without assuming units, acknowledgement, or execution.",
    "/wbc/retarget": "Observed reactive-control bus action used by installed MotionController; retain source fields without assuming units, acknowledgement, or execution.",
}
DDS_TOPIC_SOURCE_NOTES["/hal/right_arm_data"] = DDS_TOPIC_SOURCE_NOTES["/hal/left_arm_data"]
DDS_TOPIC_SOURCE_NOTES["/hal/right_ee_data"] = DDS_TOPIC_SOURCE_NOTES["/hal/left_ee_data"]
DDS_TOPIC_SOURCE_NOTES["/wbc/right_ee_command"] = DDS_TOPIC_SOURCE_NOTES["/wbc/left_ee_command"]


def _schema_id(topic, message_type, transport):
    return f"{transport}:{topic or 'discovery'}:{message_type}"


def _protobuf_to_dict(message):
    from google.protobuf.json_format import MessageToDict

    # These options exist in protobuf 3.12 as well as current releases. Do not
    # request default values: absent motor fields must remain absent.
    return MessageToDict(message, preserving_proto_field_name=True, use_integers_for_enums=True)


def _source_timestamp(data):
    stamp = data.get("header", {}).get("stamp", {})
    if not isinstance(stamp, Mapping) or not any(name in stamp for name in ("sec", "nanosec")):
        return None
    return int(stamp.get("sec", 0)) * 1_000_000_000 + int(stamp.get("nanosec", 0))


def _protobuf_schema(message_type):
    files = {}

    def visit(descriptor):
        if descriptor.name in files:
            return
        for dependency in descriptor.dependencies:
            visit(dependency)
        files[descriptor.name] = {
            "name": descriptor.name,
            "serialized_pb_base64": base64.b64encode(descriptor.serialized_pb).decode("ascii"),
        }

    visit(message_type.DESCRIPTOR.file)
    return {"format": "protobuf_file_descriptors", "files": list(files.values())}


def _ros_value(value):
    if hasattr(value, "get_fields_and_field_types"):
        return {name: _ros_value(getattr(value, name)) for name in value.get_fields_and_field_types()}
    if isinstance(value, Mapping):
        return {name: _ros_value(item) for name, item in value.items()}
    if isinstance(value, Sequence) and not isinstance(value, (str, bytes, bytearray)):
        return [_ros_value(item) for item in value]
    if hasattr(value, "tolist"):
        return _ros_value(value.tolist())
    return value


class RawTelemetryCollector:
    """Record every received message without polling, interpolation, or zero fill.

    ``robot`` is the connected ``AgibotG1Interface.robot``. Call ``stop`` before
    closing the robot; retain this collector (and its node) until that DDS shutdown
    completes. DDS subscriber destruction belongs to the node's normal lifetime.
    ``message_types`` maps topic names to protobuf classes for offline injection.
    """

    def __init__(
        self,
        robot,
        sink,
        *,
        node_factory=None,
        message_types=None,
        qos=None,
        tactile_topics=None,
        enable_ros_tactile=True,
        ros_factory=None,
        message_to_dict=None,
        raw_dds=True,
    ):
        self.robot = robot
        self.sink = sink
        self.node = None
        self._node_factory = node_factory
        self._message_types = message_types
        self._qos = qos
        self._message_to_dict = message_to_dict or _protobuf_to_dict
        self._raw_dds = bool(raw_dds)
        self._tactile_topics = tuple(tactile_topics or ())
        self._enable_ros_tactile = enable_ros_tactile
        self._ros_factory = ros_factory or _RosTactileCapture
        self._ros = None
        self._subscribers = []
        self._active = False
        self._started = False
        self._lock = threading.Lock()
        self._callback_condition = threading.Condition(self._lock)
        self._inflight_callbacks = 0
        self._callback_threads = {}
        self._topics = {}
        self._errors = []

    def _submit(self, event):
        return self.sink.submit(event)

    def _schema(self, topic, message_type, transport, schema):
        if transport == "ros2" and message_type == TACTILE_ROS_TYPE:
            units = {"force[].data[]": "mN; installed EndForceState.msg annotation"}
            notes = "Raw EndForceState arrays; taxel layout and calibration unknown. No reshaping or conversion to N."
        elif transport == "ros2" and message_type == "sensor_msgs/msg/CameraInfo":
            units = {
                "height/width": "pixels",
                "k": "camera intrinsic matrix, pixel coordinates",
                "d": "distortion-model dependent",
                "r": "dimensionless rotation matrix",
                "p": "projection matrix; preserve ROS CameraInfo convention",
            }
            notes = "Actual published CameraInfo only: calibration, distortion model, binning, ROI and all header fields are preserved. No reference-machine calibration is substituted."
        elif transport == "ros2" and message_type == "sensor_msgs/msg/Imu":
            units = {"orientation": "unit quaternion", "angular_velocity": "rad/s", "linear_acceleration": "m/s^2"}
            notes = "ROS sensor_msgs/Imu schema conventions; all covariance fields and source frame are preserved."
        elif transport == "ros2" and message_type == "nav_msgs/msg/Odometry":
            units = {"pose.pose.position": "m", "twist.twist.linear": "m/s", "twist.twist.angular": "rad/s"}
            notes = "Published ROS odometry, preserving parent/child frames and pose/twist covariances."
        else:
            units = DDS_TOPIC_UNITS.get(topic, {})
            notes = DDS_TOPIC_SOURCE_NOTES.get(topic, "Injected topic; units not specified.")
        self._submit(
            {
                "kind": "telemetry_schema",
                "topic": topic,
                "message_type": message_type,
                "transport": transport,
                "schema": schema,
                "schema_id": _schema_id(topic, message_type, transport),
                "units": units,
                "source_notes": notes,
                "received_monotonic_ns": time.monotonic_ns(),
                "received_unix_ns": time.time_ns(),
            }
        )

    def _register_topic(self, topic, message_type, transport):
        with self._lock:
            self._topics[topic] = {
                "message_type": message_type,
                "transport": transport,
                "state": "subscribed",
                "received": 0,
                "submitted": 0,
                "dropped": 0,
                "errors": 0,
            }

    def _error(self, topic, error):
        with self._lock:
            if topic in self._topics:
                self._topics[topic]["errors"] += 1
            self._errors.append({"topic": topic, "error": f"{type(error).__name__}: {error}"})

    def _callback(self, topic, message_type, *, transport="dds", serializer=None, raw_serializer=None,
                  raw_message_type=None):
        serialize = serializer or self._message_to_dict
        raw = raw_serializer or (lambda message: message.SerializeToString())

        def receive(message):
            thread_id = threading.get_ident()
            with self._callback_condition:
                if not self._active:
                    return
                self._inflight_callbacks += 1
                self._callback_threads[thread_id] = self._callback_threads.get(thread_id, 0) + 1
                self._topics[topic]["received"] += 1
            try:
                received_monotonic = time.monotonic_ns()
                received_unix = time.time_ns()
                # Both representations are detached from the mutable SDK message.
                if raw_message_type is not None:
                    # Retain the received wire bytes before protobuf canonicalizes
                    # field order or otherwise reserializes an equivalent message.
                    wire = bytes(message)
                    decoded = raw_message_type()
                    decoded.ParseFromString(wire)
                else:
                    wire = bytes(raw(message))
                    decoded = message
                data = serialize(decoded)
                source_timestamp = _source_timestamp(data)
                accepted = self._submit(
                    {
                        "kind": "raw_feedback",
                        "topic": topic,
                        "message_type": message_type,
                        "schema_id": _schema_id(topic, message_type, transport),
                        "transport": transport,
                        "source_timestamp_ns": source_timestamp,
                        "source_timestamp_valid": isinstance(source_timestamp, int) and source_timestamp > 0,
                        # DDS can also contain commands from external publishers;
                        # neither transport establishes the header's clock owner.
                        "source_clock_domain": "publisher_header_unaligned",
                        "received_monotonic_ns": received_monotonic,
                        "received_unix_ns": received_unix,
                        "data": data,
                        "raw_bytes": wire,
                    }
                )
                with self._lock:
                    self._topics[topic]["submitted" if accepted else "dropped"] += 1
            except Exception as error:
                # A recorder failure must not escape into native callback dispatch.
                self._error(topic, error)
            finally:
                with self._callback_condition:
                    self._inflight_callbacks -= 1
                    remaining = self._callback_threads[thread_id] - 1
                    if remaining:
                        self._callback_threads[thread_id] = remaining
                    else:
                        del self._callback_threads[thread_id]
                    self._callback_condition.notify_all()

        return receive

    def start(self):
        if self._started:
            raise RuntimeError("Telemetry collector can only be started once.")
        if self.robot is None or getattr(self.robot, "node_", None) is None:
            raise RuntimeError("Connect the GDK robot before starting telemetry.")
        self._started = True
        factory = self._node_factory
        if factory is None:
            from cosine_bus.agibotdds_py3 import agibotdds

            factory = agibotdds.Node
        self.node = factory(f"LiveLineRecorder_{uuid.uuid4().hex[:10]}")
        qos = self._qos if self._qos is not None else self.robot.qos
        types = self._message_types
        if types is None:
            types = {
                topic: getattr(importlib.import_module(module), name)
                for topic, (module, name) in DDS_TOPIC_TYPES.items()
            }
        self._active = True
        try:
            for topic, message_type in types.items():
                name = message_type.DESCRIPTOR.full_name
                self._register_topic(topic, name, "dds")
                self._schema(topic, name, "dds", _protobuf_schema(message_type))
                callback = self._callback(topic, name, raw_message_type=message_type if self._raw_dds else None)
                subscriber = self.node.create_subscriber(topic, message_type, qos, callback, raw=self._raw_dds)
                if subscriber is None:
                    raise RuntimeError(f"Could not subscribe to feedback topic {topic}.")
                self._subscribers.append(subscriber)
            if self._enable_ros_tactile:
                self._ros = self._ros_factory(self, self._tactile_topics)
                self._ros.start()
                self._report_ros_startup()
        except Exception:
            self.stop()
            raise
        return self

    def _report_ros_startup(self):
        """Report optional ROS readiness once, without waiting for publishers."""
        status = self._ros.status()
        types = status.get("types", {})
        states = "; ".join(
            f"{name.rsplit('/', 1)[-1]}={types.get(name, {}).get('state', status['state'])}"
            for name in ROS_DISCOVERY_TYPES
        )
        errors = list(dict.fromkeys(
            reason for reason in [status.get("error"), *(value.get("error") for value in types.values())]
            if reason
        ))
        message = f"[G1] ROS auxiliary capture: {states}."
        if errors:
            message += " Reason: " + "; ".join(errors)
        if any("No module named 'yaml'" in error for error in errors):
            message += " PyYAML is required for ROS schema discovery; rerun scripts/setup_gdk.sh."
        print(message, file=sys.stderr, flush=True)

    def stop(self, timeout_s=5.0):
        """Gate new callbacks and wait for admitted callbacks before sink closure.

        A timeout leaves capture gated and its native resources retained. The
        caller must keep the sink open and retry after callbacks have completed.
        Never call this method from one of the collector's callbacks.
        """
        if not math.isfinite(timeout_s) or timeout_s < 0:
            raise ValueError("Telemetry stop timeout must be finite and nonnegative.")
        deadline = time.monotonic() + timeout_s
        with self._callback_condition:
            if self._callback_threads.get(threading.get_ident(), 0):
                raise RuntimeError("Telemetry cannot stop from its own callback thread.")
            self._active = False
        if self._ros is not None:
            self._ros.stop()
        with self._callback_condition:
            while self._inflight_callbacks:
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    raise TimeoutError("Telemetry callbacks did not finish before the stop timeout; keep the sink open.")
                self._callback_condition.wait(remaining)

    close = stop

    def status(self):
        with self._lock:
            topics = {topic: dict(value) for topic, value in self._topics.items()}
            for value in topics.values():
                if value["state"] == "subscribed":
                    value["state"] = "received" if value["received"] else "not_received"
            result = {
                "active": self._active,
                "inflight_callbacks": self._inflight_callbacks,
                "topics": topics,
                "errors": [dict(error) for error in self._errors],
            }
        result["tactile"] = (
            self._ros.status()
            if self._ros is not None
            else {"state": "disabled" if not self._enable_ros_tactile else "not_started"}
        )
        return result

    def raise_if_failed(self):
        with self._lock:
            errors = list(self._errors)
        if self._ros is not None and self._ros.state == "failed" and self._ros.error:
            errors.append({"error": self._ros.error})
        if errors:
            raise RuntimeError(f"Telemetry capture failed: {errors[-1]['error']}")


class _RosTactileCapture:
    """ROS provides the real EndForceState schema when its protobuf is absent."""

    def __init__(self, collector, topics, *, ros_api=None):
        self.collector = collector
        self.requested_topics = tuple(topics)
        self.api = ros_api
        self.node = self.context = self.executor = self.thread = None
        self.subscriptions = {}
        self.topic_types = {}
        self.discovered_topics = {name: set() for name in ROS_DISCOVERY_TYPES}
        self.type_errors = {}
        self.error = None
        self.state = "not_started"
        self._stop = threading.Event()

    def start(self):
        try:
            if self.api is None:
                import rclpy
                from rclpy.context import Context
                from rclpy.executors import SingleThreadedExecutor
                from rclpy.qos import qos_profile_sensor_data
                from rclpy.serialization import serialize_message
                from rosidl_runtime_py.utilities import get_message
                from types import SimpleNamespace

                self.api = SimpleNamespace(
                    init=rclpy.init,
                    create_node=rclpy.create_node,
                    Context=Context,
                    Executor=SingleThreadedExecutor,
                    qos=qos_profile_sensor_data,
                    serialize_message=serialize_message,
                    get_message=get_message,
                )
            self.context = self.api.Context()
            self.api.init(context=self.context)
            self.node = self.api.create_node(
                f"g1_tactile_{uuid.uuid4().hex[:10]}", context=self.context, enable_rosout=False
            )
            self.executor = self.api.Executor(context=self.context)
            self.executor.add_node(self.node)
            self._discover()
            self.thread = threading.Thread(target=self._run, name="g1-tactile", daemon=True)
            self.thread.start()
        except (ImportError, RuntimeError, AttributeError, ValueError) as error:
            self.state = "unavailable"
            self.error = f"{type(error).__name__}: {error}"
            self.collector._schema(
                None,
                TACTILE_ROS_TYPE,
                "ros2",
                {
                    "state": self.state,
                    "error": self.error,
                    "requested_topics": list(self.requested_topics),
                },
            )
            self._cleanup()

    def _message_schema(self, message_type, type_name):
        types = {}

        def visit(name, cls):
            if name in types:
                return
            fields = dict(cls.get_fields_and_field_types())
            types[name] = fields
            for field_type in fields.values():
                for package, item in re.findall(r"\b(\w+)/(?:msg/)?(\w+)\b", field_type):
                    dependency = f"{package}/msg/{item}"
                    visit(dependency, self.api.get_message(dependency))

        visit(type_name, message_type)
        return {"format": "ros2_interface_fields", "serialization": "cdr", "types": types}

    def _discover(self):
        available = dict(self.node.get_topic_names_and_types())
        topics = {topic: TACTILE_ROS_TYPE for topic in self.requested_topics}
        for topic, types in available.items():
            for type_name in ROS_DISCOVERY_TYPES:
                if type_name in types:
                    self.discovered_topics[type_name].add(topic)
                    topics.setdefault(topic, type_name)
        for topic, type_name in sorted(topics.items()):
            if topic in self.subscriptions:
                continue
            if topic in available and type_name not in available[topic]:
                raise RuntimeError(f"Tactile topic {topic} has incompatible ROS types: {available[topic]}")
            try:
                message_type = self.api.get_message(type_name)
                schema = self._message_schema(message_type, type_name)
            except (ImportError, AttributeError, ValueError) as error:
                reason = f"{type(error).__name__}: {error}"
                if self.type_errors.get(type_name) != reason:
                    self.collector._schema(topic, type_name, "ros2", {"state": "unavailable", "error": reason})
                self.type_errors[type_name] = reason
                continue
            self.type_errors.pop(type_name, None)
            self.collector._register_topic(topic, type_name, "ros2")
            self.collector._schema(topic, type_name, "ros2", schema)
            callback = self.collector._callback(
                topic, type_name, transport="ros2", serializer=_ros_value, raw_serializer=self.api.serialize_message
            )
            self.subscriptions[topic] = self.node.create_subscription(message_type, topic, callback, self.api.qos)
            self.topic_types[topic] = type_name
        has_tactile = TACTILE_ROS_TYPE in self.topic_types.values()
        new_state = (
            "subscribed" if has_tactile else "unavailable" if TACTILE_ROS_TYPE in self.type_errors else "missing"
        )
        if self.state != new_state:
            self.state = new_state
            self.collector._schema(
                None,
                TACTILE_ROS_TYPE,
                "ros2",
                {
                    "state": self.state,
                    "requested_topics": list(self.requested_topics),
                    "discovery": "all supported ROS types; rescanned every second",
                    "supported_types": list(ROS_DISCOVERY_TYPES),
                },
            )

    def _run(self):
        next_discovery = time.monotonic() + 1.0
        try:
            while not self._stop.is_set():
                self.executor.spin_once(timeout_sec=0.1)
                if time.monotonic() >= next_discovery:
                    self._discover()
                    next_discovery = time.monotonic() + 1.0
        except Exception as error:
            if not self._stop.is_set():
                self.error = f"{type(error).__name__}: {error}"
                self.state = "failed"

    def _cleanup(self):
        if self.executor is not None:
            self.executor.shutdown(timeout_sec=1.0)
            self.executor = None
        if self.node is not None:
            self.node.destroy_node()
            self.node = None
        if self.context is not None:
            self.context.try_shutdown()
            self.context = None

    def stop(self):
        self._stop.set()
        if self.thread is not None:
            self.thread.join(timeout=2.0)
            if self.thread.is_alive():
                self.error = "ROS tactile executor did not stop within 2 seconds."
                self.state = "failed"
                raise TimeoutError(self.error)
            self.thread = None
        self._cleanup()

    def status(self):
        # Discovery runs on its executor thread; iterate detached dictionaries.
        topic_types = self.topic_types.copy()
        type_errors = self.type_errors.copy()
        subscriptions = self.subscriptions.copy()
        types = {}
        for type_name in ROS_DISCOVERY_TYPES:
            topics = sorted(topic for topic, name in topic_types.items() if name == type_name)
            error = type_errors.get(type_name)
            if error is None and self.state == "unavailable" and not topics:
                error = self.error
            types[type_name] = {
                "state": "subscribed" if topics else "unavailable" if error else "missing",
                "topics": topics,
                "discovered_topics": sorted(self.discovered_topics[type_name].copy()),
                "error": error,
            }
        return {
            "state": self.state,
            "topics": sorted(subscriptions),
            "error": self.error or type_errors.get(TACTILE_ROS_TYPE),
            "types": types,
        }
