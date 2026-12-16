"""Configuration-driven KER teleoperation for OpenArm / OpenArmX robots."""
from __future__ import annotations

import threading
import time
from dataclasses import dataclass
from pathlib import Path
from typing import Any

import numpy as np
import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from control_msgs.action import GripperCommand
from rcl_interfaces.srv import GetParameters
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from .ker_stream import CMD_STANDBY, CMD_STREAM, KERStream
from .wifi_stream import WiFiKERStream


def map_range(x, src, dst, clamp=True):
    if len(src) != 2 or len(dst) != 2 or src[0] == src[1]:
        raise ValueError("ranges must contain two different values")
    if clamp:
        x = max(min(src), min(max(src), x))
    return dst[0] + (x - src[0]) * (dst[1] - dst[0]) / (src[1] - src[0])


def convert_unit(value, source_unit, target_unit):
    """Convert source samples only when degree/radian units differ."""
    if source_unit == target_unit or source_unit in ("normalized", "custom"):
        return value
    if source_unit == "degree" and target_unit == "rad":
        return float(np.deg2rad(value))
    if source_unit == "rad" and target_unit == "degree":
        return float(np.rad2deg(value))
    raise ValueError(f"cannot convert input unit '{source_unit}' to '{target_unit}'")


@dataclass(frozen=True)
class Output:
    name: str
    kind: str
    endpoint: str
    joints: list[str]
    mappings: list[dict[str, Any]]
    max_effort: float = 0.0
    fallback_topics: tuple[str, ...] = ()
    action_endpoint: str = ""


def _pair(v, name):
    if not isinstance(v, list) or len(v) != 2:
        raise ValueError(f"{name} must be a two-element list")
    return [float(v[0]), float(v[1])]


def load_mapping_config(path):
    with Path(path).expanduser().open(encoding="utf-8") as f:
        c = yaml.safe_load(f) or {}
    if c.get("schema_version") != 2:
        raise ValueError("configuration requires schema_version: 2")
    s = c.get("source", {})
    field = str(s.get("packet_field", "angles"))
    expected = s.get("expected_length")
    channels = {str(k): int(v) for k, v in (c.get("source_channels", {}) or {}).items()}
    filter_cfg = c.get("filter", {}) or {}
    safety_cfg = c.get("safety", {}) or {}
    defaults = c.get("transform_defaults", {}) or {}
    if not isinstance(defaults, dict):
        raise ValueError("transform_defaults must be a mapping")
    outputs = []
    valid_kinds = ("forward_position", "joint_trajectory", "gripper_action", "gripper_auto")
    for item in c.get("outputs", []):
        kind = item.get("type")
        if kind not in valid_kinds:
            raise ValueError(f"invalid output type: {kind}")
        if kind == "gripper_action":
            endpoint = item.get("action")
            action_ep = str(endpoint or "")
            fallbacks: tuple[str, ...] = ()
        elif kind == "gripper_auto":
            endpoint = item.get("topic")
            action_ep = str(item.get("action", "") or "")
            fallbacks = tuple(str(t) for t in (item.get("fallback_topics") or []) if t)
            if not endpoint and not action_ep:
                raise ValueError("gripper_auto requires topic and/or action")
        else:
            endpoint = item.get("topic")
            action_ep = ""
            fallbacks = ()
        if kind != "gripper_auto" and not endpoint:
            raise ValueError("invalid output endpoint")

        joints = []
        maps = []
        for j in item.get("joints", []):
            t = {**defaults, **(j.get("transform", {}) or {})}
            src = j.get("source")
            if src not in channels:
                raise ValueError(f"unknown source channel: {src}")
            joints.append(j["name"])
            maps.append({
                "source_index": channels[src],
                "source_unit": s.get("unit", "degree"),
                "input_unit": t.get("input_unit", s.get("unit", "degree")),
                "output_unit": t.get("output_unit", "rad"),
                "input_range": _pair(t.get("input_range"), "input_range"),
                "output_range": _pair(t.get("output_range"), "output_range"),
                "scale": float(t.get("scale", 1.0)),
                "offset": float(t.get("offset", 0.0)),
                "clamp_input": bool(t.get("clamp_input", True)),
                "clamp_output": bool(t.get("clamp_output", True)),
                "min": t.get("min"),
                "max": t.get("max"),
            })
        outputs.append(Output(
            name=item["name"],
            kind=kind,
            endpoint=str(endpoint or ""),
            joints=joints,
            mappings=maps,
            max_effort=float(item.get("max_effort", 0.0)),
            fallback_topics=fallbacks,
            action_endpoint=action_ep,
        ))
    if not outputs:
        raise ValueError("outputs must not be empty")
    return (
        field,
        (int(expected) if expected is not None else None),
        outputs,
        c.get("startup", {}) or {},
        filter_cfg,
        safety_cfg,
    )


def is_gripper_output(output: Output) -> bool:
    return output.kind in ("gripper_action", "gripper_auto") or "gripper" in output.name.lower()


def filter_outputs(
    outputs: list[Output],
    arm_selection: str = "both",
    publish_gripper: bool = True,
    gripper_mode: str = "auto",
) -> list[Output]:
    arm_sel = (arm_selection or "both").strip().lower()
    if arm_sel not in ("both", "left", "right"):
        raise ValueError(f"arm_selection must be both, left, or right (got '{arm_selection}')")
    g_mode = (gripper_mode or "auto").strip().lower()
    if g_mode not in ("auto", "topic", "action", "none"):
        raise ValueError(f"gripper_mode must be auto, topic, action, or none (got '{gripper_mode}')")

    selected: list[Output] = []
    for o in outputs:
        lname = o.name.lower()
        if arm_sel == "left" and lname.startswith("right_"):
            continue
        if arm_sel == "right" and lname.startswith("left_"):
            continue
        if is_gripper_output(o) and (not publish_gripper or g_mode == "none"):
            continue
        selected.append(o)
    if not selected:
        raise ValueError(
            f"No outputs remain after filtering (arm_selection={arm_sel}, "
            f"publish_gripper={publish_gripper}, gripper_mode={g_mode})"
        )
    return selected


def controller_base_from_commands_topic(topic: str) -> str:
    clean = (topic or "").strip()
    if clean.endswith("/commands"):
        return clean[: -len("/commands")]
    return ""


class HampelFilter:
    def __init__(self, window_size=5, n_sigmas=3.0, min_threshold=5.0):
        self.window_size = window_size
        self.n_sigmas = n_sigmas
        self.min_threshold = min_threshold
        self.history = None

    def process(self, values):
        current = np.asarray(values, dtype=float)
        if self.history is None:
            self.history = np.tile(current, (self.window_size, 1))
            return current
        median = np.median(self.history, axis=0)
        mad = np.median(np.abs(self.history - median), axis=0)
        filtered = np.where(
            np.abs(current - median) > np.maximum(self.n_sigmas * 1.4826 * mad, self.min_threshold),
            median,
            current,
        )
        self.history[:-1] = self.history[1:]
        self.history[-1] = filtered
        return filtered


class JumpRejectFilter:
    """Reject an isolated source-data spike without smoothing normal data."""

    def __init__(self, max_delta=20.0, confirm_samples=2, confirmation_delta=None):
        self.max_delta = np.asarray(max_delta, dtype=float)
        self.confirm_samples = max(1, int(confirm_samples))
        self.confirmation_delta = np.asarray(
            max_delta if confirmation_delta is None else confirmation_delta, dtype=float
        )
        self.last = None
        self.candidate = None
        self.candidate_count = None

    def process(self, values):
        current = np.asarray(values, dtype=float)
        if self.last is None:
            self.last = current.copy()
            self.candidate = np.zeros_like(current)
            self.candidate_count = np.zeros(current.shape, dtype=int)
            return current
        limits = self.max_delta
        if limits.ndim == 0:
            limits = np.full(current.shape, float(limits))
        if limits.size != current.size:
            raise ValueError("filter.max_delta must be scalar or match source length")
        large = np.abs(current - self.last) > limits
        confirm_limits = self.confirmation_delta
        if confirm_limits.ndim == 0:
            confirm_limits = np.full(current.shape, float(confirm_limits))
        if confirm_limits.size != current.size:
            raise ValueError("filter.confirmation_delta must be scalar or match source length")
        accepted = self.last.copy()
        accepted[~large] = current[~large]
        self.last[~large] = current[~large]
        self.candidate_count[~large] = 0
        for i in np.flatnonzero(large):
            if self.candidate_count[i] > 0 and abs(current[i] - self.candidate[i]) <= confirm_limits[i]:
                self.candidate_count[i] += 1
            else:
                self.candidate[i] = current[i]
                self.candidate_count[i] = 1
            if self.candidate_count[i] >= self.confirm_samples:
                self.last[i] = current[i]
                accepted[i] = current[i]
                self.candidate_count[i] = 0
        return accepted


class Processor:
    def __init__(self, outputs, filter_cfg=None):
        self.outputs = outputs
        filter_cfg = filter_cfg or {}
        ftype = str(filter_cfg.get("type", "none")).lower()
        if filter_cfg.get("enabled", False) and ftype == "hampel":
            self.filter = HampelFilter(
                int(filter_cfg.get("window_size", 5)),
                float(filter_cfg.get("n_sigmas", 3.0)),
                float(filter_cfg.get("min_threshold", 5.0)),
            )
        elif filter_cfg.get("enabled", False) and ftype in ("jump_reject", "spike_reject"):
            self.filter = JumpRejectFilter(
                filter_cfg.get("max_delta", 20.0),
                filter_cfg.get("confirm_samples", 2),
                filter_cfg.get("confirmation_delta"),
            )
        else:
            self.filter = None

    def process(self, raw):
        raw = self.filter.process(raw) if self.filter else raw
        out = {}
        for o in self.outputs:
            vals = []
            for m in o.mappings:
                source_value = convert_unit(
                    float(raw[m["source_index"]]), m["source_unit"], m["input_unit"]
                )
                x = map_range(source_value, m["input_range"], m["output_range"], m["clamp_input"])
                x = x * m["scale"] + m["offset"]
                if m["clamp_output"] and m["min"] is not None:
                    x = max(x, float(m["min"]))
                if m["clamp_output"] and m["max"] is not None:
                    x = min(x, float(m["max"]))
                vals.append(x)
            out[o.name] = np.asarray(vals, float)
        return out


def default_config_path(robot="openarmx"):
    f = robot if robot.endswith((".yaml", ".yml")) else robot + ".yaml"
    return str(Path(get_package_share_directory("openarmx_teleop_ker")) / "config" / f)


class OpenArmXTeleopKer(Node):
    def __init__(self, stream: Any = None):
        super().__init__("openarmx_teleop_ker")
        for n, v in (
            ("publish_rate_hz", 250.0),
            ("gripper_rate_hz", 50.0),
            ("connection", "usb"),
            ("wifi_host", "openarm-ker.local"),
            ("wifi_port", 19090),
            ("wifi_connect_timeout", 3.0),
            ("wifi_socket_timeout", 0.02),
            ("wifi_diagnostics_period", 5.0),
            ("robot", "openarmx"),
            ("config_file", ""),
            ("startup_ramp_sec", 3.0),
            ("arm_selection", "both"),
            ("publish_gripper", True),
            ("gripper_mode", "auto"),
            ("use_hampel", False),
        ):
            self.declare_parameter(n, v)

        cfg_path = str(self.get_parameter("config_file").value).strip() or default_config_path(
            str(self.get_parameter("robot").value)
        )
        self._field, self._expected, raw_outputs, start, filter_cfg, self._safety = load_mapping_config(cfg_path)

        if bool(self.get_parameter("use_hampel").value):
            filter_cfg = {**filter_cfg, "enabled": True, "type": "hampel"}

        self._arm_selection = str(self.get_parameter("arm_selection").value).strip().lower()
        self._publish_gripper = bool(self.get_parameter("publish_gripper").value)
        self._gripper_mode = str(self.get_parameter("gripper_mode").value).strip().lower()
        self._outputs = filter_outputs(
            raw_outputs,
            arm_selection=self._arm_selection,
            publish_gripper=self._publish_gripper,
            gripper_mode=self._gripper_mode,
        )
        self._proc = Processor(self._outputs, filter_cfg)

        self._ramp_sec = float(start.get("ramp_sec", self.get_parameter("startup_ramp_sec").value))
        self._start_pos = {str(k): float(v) for k, v in (start.get("positions", {}) or {}).items()}
        self._gripper_period = 1.0 / max(1.0, float(self.get_parameter("gripper_rate_hz").value))
        # Action fallback is strictly rate-limited (<= 10 Hz) so explicit Action mode never storms ros2_control_node.
        self._action_period = 1.0 / min(10.0, max(1.0, float(self.get_parameter("gripper_rate_hz").value)))

        self._latest: dict[str, np.ndarray] | None = None
        self._last_valid: dict[str, np.ndarray] | None = None
        self._last_command: dict[str, np.ndarray] | None = None
        self._ramp: dict[str, np.ndarray] | None = None
        self._ramp_t = 0.0
        self._states: dict[str, float] = {}
        self._lock = threading.Lock()
        self._stop = threading.Event()

        self._pub: dict[str, Any] = {}
        self._gripper_pubs: dict[str, list[Any]] = {}
        self._act: dict[str, ActionClient] = {}
        self._goals: dict[str, float] = {}
        self._last_gripper_pub_t: dict[str, float] = {}

        # Safety gate: detect if any target arm forward controller runs in SPEED mode
        # and refuse to publish joint-angle targets as rad/s velocities.
        self._speed_blocked: dict[str, bool] = {}
        self._speed_warn_t: dict[str, float] = {}
        self._mode_param_clients: dict[str, Any] = {}
        self._mode_param_futures: dict[str, Any] = {}

        # Relative topic so ROS 2 namespaces work automatically.
        self.create_subscription(JointState, "joint_states", self._state_cb, 20)

        state_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        for o in self._outputs:
            if o.kind == "forward_position":
                self._pub[o.name] = self.create_publisher(Float64MultiArray, o.endpoint, 10)
                if not is_gripper_output(o):
                    self._attach_speed_mode_guard(o, state_qos)
            elif o.kind == "joint_trajectory":
                self._pub[o.name] = self.create_publisher(JointTrajectory, o.endpoint, 10)
            elif o.kind == "gripper_action":
                self._act[o.name] = ActionClient(self, GripperCommand, o.endpoint)
            elif o.kind == "gripper_auto":
                pubs = []
                for topic in (o.endpoint, *o.fallback_topics):
                    if topic:
                        pubs.append(self.create_publisher(Float64MultiArray, topic, 10))
                self._gripper_pubs[o.name] = pubs
                if o.action_endpoint:
                    self._act[o.name] = ActionClient(self, GripperCommand, o.action_endpoint)

        self._owns_stream = stream is None
        if stream is not None:
            self._stream = stream
        else:
            conn = str(self.get_parameter("connection").value).lower()
            if conn == "wifi":
                self._stream = WiFiKERStream(
                    str(self.get_parameter("wifi_host").value),
                    int(self.get_parameter("wifi_port").value),
                    float(self.get_parameter("wifi_connect_timeout").value),
                    float(self.get_parameter("wifi_socket_timeout").value),
                )
            else:
                self._stream = KERStream()
            self._stream.connect()
            self._stream.send_command(CMD_STREAM)

        self._read_thread = threading.Thread(target=self._read, name="ker-reader", daemon=True)
        self._read_thread.start()

        pub_hz = max(1.0, float(self.get_parameter("publish_rate_hz").value))
        self.create_timer(1.0 / pub_hz, self._publish)

        diag_period = float(self.get_parameter("wifi_diagnostics_period").value)
        if diag_period > 0.0 and hasattr(self._stream, "diagnostics"):
            self.create_timer(diag_period, self._log_wifi_diagnostics)

        self.get_logger().info(
            f"openarmx_teleop_ker ready: config={cfg_path}, outputs={[o.name for o in self._outputs]}, "
            f"arm_selection={self._arm_selection}, gripper_mode={self._gripper_mode}, rate={pub_hz:.0f}Hz"
        )

    def _attach_speed_mode_guard(self, output: Output, state_qos: QoSProfile) -> None:
        ctrl_base = controller_base_from_commands_topic(output.endpoint)
        if not ctrl_base:
            return
        self._speed_blocked[output.name] = False
        self.create_subscription(
            Float64MultiArray,
            f"{ctrl_base}/state",
            lambda msg, oname=output.name: self._ctrl_state_cb(oname, msg),
            state_qos,
        )
        # Also query control_mode parameter asynchronously at startup so SPEED mode
        # is caught immediately even before the first 50 Hz state message arrives.
        cli = self.create_client(GetParameters, f"{ctrl_base}/get_parameters")
        self._mode_param_clients[output.name] = cli
        self.create_timer(0.5, lambda oname=output.name: self._poll_ctrl_mode_param(oname))

    def _poll_ctrl_mode_param(self, output_name: str) -> None:
        if output_name in self._mode_param_futures:
            fut = self._mode_param_futures[output_name]
            if fut.done():
                try:
                    res = fut.result()
                    if res and res.values:
                        mode = str(res.values[0].string_value).strip().lower()
                        self._set_speed_blocked(output_name, mode == "speed")
                except Exception:
                    pass
                self._mode_param_futures.pop(output_name, None)
            return
        cli = self._mode_param_clients.get(output_name)
        if cli is not None and cli.service_is_ready():
            req = GetParameters.Request()
            req.names = ["control_mode"]
            self._mode_param_futures[output_name] = cli.call_async(req)

    def _ctrl_state_cb(self, output_name: str, msg: Float64MultiArray) -> None:
        # OpenArmXForwardCommandController ~/state: data[0]==1 (valid), data[1]: 0=mit, 1=csp, 2=speed
        if len(msg.data) >= 2 and msg.data[0] == 1.0:
            self._set_speed_blocked(output_name, int(round(msg.data[1])) == 2)

    def _set_speed_blocked(self, output_name: str, blocked: bool) -> None:
        prev = self._speed_blocked.get(output_name, False)
        self._speed_blocked[output_name] = blocked
        if blocked:
            now = time.monotonic()
            if not prev or now - self._speed_warn_t.get(output_name, 0.0) >= 5.0:
                self._speed_warn_t[output_name] = now
                self.get_logger().error(
                    f"[SAFETY] Refusing position commands on '{output_name}': target controller is in SPEED mode! "
                    "KER exoskeleton requires MIT or CSP mode."
                )
            if not prev:
                with self._lock:
                    if self._ramp is not None:
                        self._ramp.pop(output_name, None)
                    if self._last_command is not None:
                        self._last_command.pop(output_name, None)
        elif prev:
            self.get_logger().info(f"[SAFETY] '{output_name}' controller left SPEED mode; resuming with ramp.")
            with self._lock:
                if self._ramp is not None:
                    self._ramp.pop(output_name, None)
                if self._last_command is not None:
                    self._last_command.pop(output_name, None)

    def _log_wifi_diagnostics(self) -> None:
        try:
            d = self._stream.diagnostics()
            self.get_logger().info(
                f"KER Wi-Fi {d['endpoint']}: rx={d['packets_received']} "
                f"cksum_err={d['checksum_errors']} age_ms={d['last_packet_age_ms']}"
            )
        except Exception:
            pass

    def _state_cb(self, msg: JointState) -> None:
        self._states.update({n: float(p) for n, p in zip(msg.name, msg.position)})

    def _read(self) -> None:
        while not self._stop.is_set():
            try:
                p = self._stream.recv()
                if p is None:
                    time.sleep(0.001)
                    continue
                if self._field in p and (self._expected is None or len(p[self._field]) >= self._expected):
                    converted = self._proc.process(p[self._field])
                    has_nan = any(np.isnan(v).any() for v in converted.values())
                    has_inf = any(np.isinf(v).any() for v in converted.values())
                    invalid = (has_nan and self._safety.get("reject_nan", True)) or (
                        has_inf and self._safety.get("reject_infinite", True)
                    )
                    if invalid:
                        if self._safety.get("hold_last_valid", True) and self._last_valid is not None:
                            converted = self._last_valid
                        else:
                            continue
                    else:
                        self._last_valid = converted
                    with self._lock:
                        self._latest = converted
                time.sleep(0.0005)
            except Exception as e:
                self.get_logger().error(str(e))
                with self._lock:
                    self._ramp = None
                    self._last_command = None
                time.sleep(0.1)

    def _publish_gripper_auto(self, o: Output, vals: np.ndarray, now: float) -> None:
        mode = self._gripper_mode
        if mode == "none":
            return
        pubs = self._gripper_pubs.get(o.name, [])
        act = self._act.get(o.name)

        # 1. Prefer active Topic subscriber (or forced topic mode)
        if mode in ("auto", "topic") and pubs:
            chosen_pub = next((pub for pub in pubs if pub.get_subscription_count() > 0), None)
            if chosen_pub is None and mode == "topic":
                chosen_pub = pubs[0]
            if chosen_pub is not None:
                if now - self._last_gripper_pub_t.get(o.name, 0.0) < self._gripper_period:
                    return
                msg = Float64MultiArray()
                msg.data = vals.tolist()
                chosen_pub.publish(msg)
                self._last_gripper_pub_t[o.name] = now
                return

        # 2. Fall back to GripperCommand Action (or forced action mode)
        if mode in ("auto", "action") and act is not None and act.server_is_ready():
            if now - self._last_gripper_pub_t.get(o.name, 0.0) < self._action_period:
                return
            pos = float(vals[0])
            if o.name not in self._goals or abs(pos - self._goals[o.name]) > 1.5e-3:
                g = GripperCommand.Goal()
                g.command.position = pos
                g.command.max_effort = o.max_effort
                act.send_goal_async(g)
                self._goals[o.name] = pos
                self._last_gripper_pub_t[o.name] = now

    def _publish(self) -> None:
        with self._lock:
            target = self._latest
            if target is None:
                return
            now = time.monotonic()
            if self._ramp is None:
                self._ramp = {}
                self._ramp_t = now
            for o in self._outputs:
                if o.name not in self._ramp:
                    self._ramp[o.name] = np.asarray(
                        [self._states.get(j, self._start_pos.get(j, 0.0)) for j in o.joints], dtype=float
                    )
                    self._ramp_t = now
            ramp = dict(self._ramp)
            ramp_t = self._ramp_t

        a = min(1.0, (now - ramp_t) / self._ramp_sec) if self._ramp_sec > 0 else 1.0
        step_cfg = self._safety.get("max_step", {}) or {}
        step_enabled = bool(step_cfg.get("enabled", False))
        step_values = step_cfg.get("values", {}) or {}

        for o in self._outputs:
            if self._speed_blocked.get(o.name, False):
                continue
            vals = ramp[o.name] + a * (target[o.name] - ramp[o.name])
            if step_enabled and self._last_command is not None and o.name in self._last_command:
                limits = np.asarray(step_values.get(o.name, []), dtype=float)
                if len(limits) == len(vals):
                    vals = self._last_command[o.name] + np.clip(
                        vals - self._last_command[o.name], -limits, limits
                    )

            if o.kind == "forward_position":
                m = Float64MultiArray()
                m.data = vals.tolist()
                self._pub[o.name].publish(m)
            elif o.kind == "joint_trajectory":
                m = JointTrajectory()
                m.joint_names = o.joints
                q = JointTrajectoryPoint()
                q.positions = vals.tolist()
                m.points = [q]
                self._pub[o.name].publish(m)
            elif o.kind == "gripper_auto":
                self._publish_gripper_auto(o, vals, now)
            elif o.kind == "gripper_action":
                act = self._act[o.name]
                if (
                    act.server_is_ready()
                    and now - self._last_gripper_pub_t.get(o.name, 0.0) >= self._action_period
                    and (o.name not in self._goals or abs(float(vals[0]) - self._goals[o.name]) > 5e-4)
                ):
                    g = GripperCommand.Goal()
                    g.command.position = float(vals[0])
                    g.command.max_effort = o.max_effort
                    act.send_goal_async(g)
                    self._goals[o.name] = float(vals[0])
                    self._last_gripper_pub_t[o.name] = now

            if self._last_command is None:
                self._last_command = {}
            self._last_command[o.name] = vals

    def close(self) -> None:
        self._stop.set()
        if hasattr(self, "_read_thread") and self._read_thread.is_alive():
            self._read_thread.join(timeout=1.0)
        if self._owns_stream and hasattr(self, "_stream"):
            try:
                self._stream.send_command(CMD_STANDBY)
                self._stream.close()
            except Exception:
                pass


def main(args=None):
    rclpy.init(args=args)
    n = None
    try:
        n = OpenArmXTeleopKer()
        rclpy.spin(n)
    finally:
        if n:
            n.close()
            n.destroy_node()
        rclpy.shutdown()
