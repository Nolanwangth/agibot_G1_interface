"""Background capture of original Cosine image packets, without decoding.

Importing or constructing this module opens no device. The default camera is
created in the worker, using every topic in the installed GDK camera_config.
The sink must implement write_camera_frame(channel, payload, metadata); its
I/O runs only in this worker. A False return reports a rejected/dropped frame.

CosineCamera exposes latest-packet polling, not a sequence-number queue drain.
Original payloads are preserved losslessly, but transport/polling can miss
source frames. Sequence gaps and sink rejections are reported separately.
"""

from __future__ import annotations

import hashlib
import math
import numbers
import sys
import threading
import time


# The no-SDK/injected-camera default matches the bundled camera_config. Real
# startup reads CAMERA_DDS_TOPIC again, so additional installed SDK channels
# are included too. Shapes always come from the actual packet, not this list.
DEFAULT_CAMERA_CHANNELS = (
    "head", "hand_left", "hand_right", "head_depth", "hand_left_depth", "hand_right_depth",
    "hand_left_fisheye", "hand_right_fisheye", "back_left_fisheye", "back_right_fisheye",
    "head_center_fisheye", "head_left_fisheye", "head_right_fisheye",
)
_DEFAULT_TOPICS = {
    name: f"/camera/{name}_color" if name in ("head", "hand_left", "hand_right") else f"/camera/{name}"
    for name in DEFAULT_CAMERA_CHANNELS
}


def _enum_fields(value):
    """Keep both the original enum value and its name, without importing SDKs."""
    name = getattr(value, "name", None)
    if callable(name):
        name = name()
    if name is None:
        name = str(value).rsplit(".", 1)[-1]
    raw = getattr(value, "value", value)
    if callable(raw):
        raw = raw()
    try:
        raw = int(raw)
    except (ValueError, TypeError, OverflowError):
        raw = str(raw)
    return raw, str(name)


def _integer_attribute(packet, name):
    value = getattr(packet, name, None)
    if value is None:
        return None
    if isinstance(value, numbers.Integral):
        return int(value)
    if isinstance(value, numbers.Real) and math.isfinite(value) and value == int(value):
        return int(value)
    raise ValueError(f"Camera packet {name} must be an integer, got {value!r}")


def _payload_bytes(raw):
    if raw is None:
        return None
    try:
        data = memoryview(raw).tobytes()
    except TypeError as error:
        raise ValueError("Camera image payload must expose its original byte buffer") from error
    return data if data else None


def _metadata(packet, channel, topic):
    encoding, encoding_name = _enum_fields(packet.encoding_format)
    color, color_name = _enum_fields(packet.color_format)
    result = {
        "channel": channel,
        "topic": topic,
        "encoding_format": encoding,
        "encoding_format_name": encoding_name,
        "color_format": color,
        "color_format_name": color_name,
        "image_width": _integer_attribute(packet, "image_width"),
        "image_height": _integer_attribute(packet, "image_height"),
        "bit_depth": _integer_attribute(packet, "bit_depth"),
        "sequence_number": _integer_attribute(packet, "sequence_number"),
        "received_unix_ns": time.time_ns(),
        "received_monotonic_ns": time.monotonic_ns(),
        "retrieval_mode": "latest_packet_polling",
        "clock_alignment_verified": False,
        "source_timestamp_is_exposure_time": None,
        "timestamp_unit": "ns (Cosine SDK convention; clock domains are not assumed aligned)",
    }
    # Preserve SDK attribute names as well as explicit-unit aliases. source is
    # the SDK source timestamp; it is not relabelled as an exposure timestamp.
    for name, alias in (
        ("source_timestamp", "source_timestamp_ns"),
        ("send_timestamp", "send_timestamp_ns"),
        ("recv_timestamp", "received_timestamp_ns"),
    ):
        result[name] = result[alias] = _integer_attribute(packet, name)
    result["received_timestamp"] = result["recv_timestamp"]
    for name in ("source_timestamp", "send_timestamp", "received_timestamp"):
        value = result[name]
        result[f"{name}_valid"] = isinstance(value, int) and value > 0
    capture = _integer_attribute(packet, "capture_timestamp")
    if capture is not None:
        # Not present in the bundled CosineDataPacket. A future SDK's field is
        # retained without inventing a clock/unit conversion for it.
        result["capture_timestamp"] = capture
        result["capture_timestamp_unit"] = "unknown; original SDK value"
    encoding_key = encoding_name.upper().replace("-", "").replace("_", "")
    extensions = {"JPEG": ".jpg", "JPG": ".jpg", "PNG": ".png", "H264": ".h264", "H265": ".h265", "HEVC": ".h265"}
    uncompressed = encoding_key in ("UNCOMPRESSED", "RAW") or encoding == 0
    depth = color_name.upper() == "RS2_FORMAT_Z16"
    result["payload_kind"] = "encoded_image" if not uncompressed else ("raw_depth" if depth else "raw_image")
    result["suggested_extension"] = extensions.get(encoding_key, ".z16" if depth and uncompressed else ".raw" if uncompressed else ".bin")
    if depth:
        # No factory depth scale or byte-order declaration is exposed by this
        # packet API. Keep the bytes; document an explicit host-order assumption
        # for offline reconstruction rather than converting uint16 to uint8.
        result.update(
            depth_dtype="uint16",
            depth_shape=[result["image_height"], result["image_width"]],
            depth_layout="row-major HxW, one channel; validate raw payload length",
            depth_byte_order=sys.byteorder,
            depth_byte_order_source="receiver host order, matching bundled SDK decoder; not declared in packet",
            depth_scale_m=None,
            depth_unit="unscaled sensor integer; meters per count unknown",
        )
    return result


class CameraCapture:
    """Poll all GDK camera channels in one independent, owned worker thread."""

    def __init__(self, sink, *, camera=None, camera_factory=None, channels=None, poll_rate_hz=120.0):
        if camera is not None and camera_factory is not None:
            raise ValueError("Supply camera or camera_factory, not both")
        if not math.isfinite(poll_rate_hz) or poll_rate_hz <= 0:
            raise ValueError("poll_rate_hz must be finite and positive")
        if not callable(getattr(sink, "write_camera_frame", None)):
            raise TypeError("Camera sink must implement write_camera_frame(channel, payload, metadata)")
        self._default_channels = channels is None
        self.channels = tuple(DEFAULT_CAMERA_CHANNELS if channels is None else channels)
        if not self.channels or any(not isinstance(name, str) or not name for name in self.channels):
            raise ValueError("channels must contain at least one nonempty channel name")
        if len(set(self.channels)) != len(self.channels):
            raise ValueError("Camera channels must be unique")
        self.sink = sink
        self.poll_rate_hz = float(poll_rate_hz)
        self._camera = camera
        self._camera_factory = camera_factory
        self._topics = dict(_DEFAULT_TOPICS)
        self._stop = threading.Event()
        self._thread = None
        self._lock = threading.Lock()
        self._error = None
        self._close_error = None
        self._last_keys = {}
        self._last_sequences = {}
        self._stats = {name: self._new_stats() for name in self.channels}

    @staticmethod
    def _new_stats():
        return {
            "received": 0, "submitted": 0, "dropped": 0, "errors": 0,
            "sequence_gaps": 0, "sequence_resets": 0, "duplicate_polls": 0,
            "empty_payloads": 0, "sink_rejections": 0, "available": False,
            "last_received_unix_ns": None, "last_sequence_number": None,
        }

    def start(self):
        """Start once; SDK import and subscriptions occur in the worker only."""
        if self._thread is not None or self._stop.is_set():
            raise RuntimeError("Camera capture can only be started once")
        self._thread = threading.Thread(target=self._run, name="agibot-camera-capture", daemon=True)
        self._thread.start()
        return self

    def _open_camera(self):
        if self._camera is not None:
            return
        factory = self._camera_factory
        if factory is None:
            from a2d_sdk.camera.camera_config import CAMERA_DDS_TOPIC
            from a2d_sdk.robot import CosineCamera

            if self._default_channels:
                self.channels = tuple(CAMERA_DDS_TOPIC)
                with self._lock:
                    self._stats = {name: self._new_stats() for name in self.channels}
            self._topics.update(CAMERA_DDS_TOPIC)
            factory = CosineCamera
        self._camera = factory(list(self.channels))

    def _poll_channel(self, channel):
        packet = self._camera.get_latest_packet(channel)
        if packet is None:
            return
        _, packet_type = _enum_fields(packet.type)
        if packet_type.upper() != "IMAGE":
            return
        metadata = _metadata(packet, channel, self._topics.get(channel, channel))
        source, send, sequence = (metadata[name] for name in ("source_timestamp_ns", "send_timestamp_ns", "sequence_number"))
        if source not in (None, 0) and sequence is not None:
            key = ("source_sequence", source, sequence)
        elif send not in (None, 0):
            key = ("send_sequence", send, sequence)
        elif sequence is not None:
            key = ("sequence", sequence)
        else:
            key = None
        if key is not None and self._last_keys.get(channel) == key:
            with self._lock:
                self._stats[channel]["duplicate_polls"] += 1
            return
        payload = _payload_bytes(packet.get_image_data())
        if payload is None:
            with self._lock:
                self._stats[channel]["empty_payloads"] += 1
            return
        if key is None:
            # Without source identifiers, byte-identical fresh frames cannot be
            # distinguished from a cached read. Expose that limitation in index.
            metadata["deduplication"] = "payload_hash_no_source_identifier"
            key = ("payload", hashlib.sha256(payload).digest(), metadata["image_width"], metadata["image_height"], metadata["encoding_format"], metadata["color_format"])
            if self._last_keys.get(channel) == key:
                with self._lock:
                    self._stats[channel]["duplicate_polls"] += 1
                return
        else:
            metadata["deduplication"] = key[0]
        metadata["payload_size"] = len(payload)
        if metadata["payload_kind"] == "raw_depth":
            width, height = metadata["image_width"], metadata["image_height"]
            metadata["depth_expected_payload_size"] = width * height * 2 if width is not None and height is not None else None
            metadata["depth_payload_size_matches_shape"] = len(payload) == metadata["depth_expected_payload_size"]
        previous_sequence = self._last_sequences.get(channel)
        gap = max(0, sequence - previous_sequence - 1) if sequence is not None and previous_sequence is not None else 0
        reset = sequence is not None and previous_sequence is not None and sequence < previous_sequence
        metadata["sequence_gap_before_frame"] = gap
        metadata["sequence_reset_before_frame"] = reset
        self._last_keys[channel] = key
        if sequence is not None:
            self._last_sequences[channel] = sequence
        with self._lock:
            stats = self._stats[channel]
            stats["received"] += 1
            stats["sequence_gaps"] += gap
            stats["sequence_resets"] += int(reset)
            stats["dropped"] += gap
            stats["available"] = True
            stats["last_received_unix_ns"] = metadata["received_unix_ns"]
            stats["last_sequence_number"] = sequence
        try:
            accepted = self.sink.write_camera_frame(channel, payload, metadata)
        except BaseException:
            with self._lock:
                self._stats[channel]["dropped"] += 1
            raise
        with self._lock:
            stats = self._stats[channel]
            if accepted is False:
                stats["sink_rejections"] += 1
                stats["dropped"] += 1
            else:
                stats["submitted"] += 1

    def _run(self):
        channel = None
        try:
            self._open_camera()
            while not self._stop.is_set():
                started = time.monotonic()
                for channel in self.channels:
                    if self._stop.is_set():
                        break
                    self._poll_channel(channel)
                self._stop.wait(max(0.0, 1.0 / self.poll_rate_hz - (time.monotonic() - started)))
        except BaseException as error:
            with self._lock:
                self._error = error
                if channel is not None:
                    self._stats[channel]["errors"] += 1
        finally:
            if self._camera is not None:
                try:
                    self._camera.close()
                except BaseException as error:
                    with self._lock:
                        self._close_error = error
                        if self._error is None:
                            self._error = error

    def raise_if_failed(self):
        """Surface worker/read/sink/close failures in the owning control loop."""
        with self._lock:
            error = self._error
        if error is not None:
            raise RuntimeError(f"Camera capture failed: {type(error).__name__}: {error}") from error

    def stop(self, timeout_s=5.0):
        """Join before closing the sink; a timeout never reports a clean stop.

        Native SDK calls cannot be cancelled from Python. If a getter or sink
        blocks beyond timeout_s, callers must keep the sink open until this
        worker has actually exited, and must handle this explicit failure.
        """
        if not math.isfinite(timeout_s) or timeout_s < 0:
            raise ValueError("timeout_s must be finite and nonnegative")
        self._stop.set()
        if self._thread is not None:
            if threading.current_thread() is self._thread:
                raise RuntimeError("Camera worker cannot join itself")
            self._thread.join(timeout_s)
            if self._thread.is_alive():
                raise TimeoutError("Camera capture did not stop; its worker may still use the sink")
        self.raise_if_failed()

    def status(self):
        with self._lock:
            channels = {name: dict(stats) for name, stats in self._stats.items()}
            error = str(self._error) if self._error is not None else None
            close_error = str(self._close_error) if self._close_error is not None else None
        return {
            "running": self._thread is not None and self._thread.is_alive(),
            "poll_rate_hz": self.poll_rate_hz,
            "retrieval_mode": "latest_packet_polling",
            "can_drain_sequence_buffer": False,
            "source_frames_may_be_missed": True,
            "sequence_number_scope": "not_declared_by_sdk",
            "sequence_number_continuity": "not_declared_by_sdk",
            "sequence_gaps_are_proven_frame_loss": False,
            "sequence_gap_semantics": (
                "Numeric gaps between observed sequence values; a counter may span multiple streams. "
                "The SDK does not establish that every intermediate number was a published frame on this channel."
            ),
            "dropped_semantics": (
                "Legacy mixed diagnostic: sequence_gaps + sink_rejections + sink submission exceptions. "
                "These existing counts are preserved; the total is not a proven dropped-frame count."
            ),
            "channels": channels,
            "missing_channels": [name for name, stats in channels.items() if not stats["available"]],
            "error": error,
            "close_error": close_error,
        }
