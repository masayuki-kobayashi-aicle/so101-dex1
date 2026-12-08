"""Real-time teleoperation: SO101 leader arm -> SO101 follower arm (5 arm joints) + Unitree Dex1-1 gripper.

`lerobot`, `pyserial`, and `pyftdi` are imported lazily so the core package and mock tests have no extra runtime
dependencies. On macOS CH340 adapters, follower (and leader) bus access uses individual read/write calls rather than
sync_read/sync_write to avoid half-duplex direction-switch failures.
"""
from __future__ import annotations

import math
import signal
import threading
import time
from collections.abc import Callable
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Protocol

from dex1_rs485.config import Limits
from dex1_rs485.espprog import ESP_PROG_PID, ESP_PROG_VID
from dex1_rs485.motion import Controller, check_reply
from dex1_rs485.protocol import build_position

from .i18n import t

ARM_JOINTS: tuple[str, ...] = (
    "shoulder_pan",
    "shoulder_lift",
    "elbow_flex",
    "wrist_flex",
    "wrist_roll",
)
ALL_LEADER_JOINTS: tuple[str, ...] = (*ARM_JOINTS, "gripper")
GRIPPER_KEY = "gripper.pos"

CH340_VID, CH340_PIDS = 0x1A86, (0x7523, 0x55D3)
BOX_VID, BOX_PID = 0x1A86, 0x55EC
DEFAULT_INTER_WRITE_SLEEP_S = 0.002
DEFAULT_LEADER_READ_ATTEMPTS = 3
DEFAULT_LEADER_RETRY_SLEEP_S = 0.002


class LeaderArm(Protocol):
    is_connected: bool

    def connect(self, calibrate: bool = True) -> None: ...
    def get_action(self) -> dict[str, float]: ...
    def disconnect(self) -> None: ...


class FollowerArm(Protocol):
    is_connected: bool

    def connect(self, calibrate: bool = True) -> None: ...
    def send_action(self, action: dict[str, float]) -> dict[str, float]: ...
    def disconnect(self) -> None: ...


@dataclass(frozen=True)
class TeleopConfig:
    rate_hz: float = 25.0
    duration_s: float | None = None
    strength_pct: float = 100.0
    leader_gripper_min: float = 0.0
    leader_gripper_max: float = 100.0
    invert_gripper: bool = False
    status_interval_s: float = 1.0
    max_leader_read_errors: int = 5

    def validate(self, limits: Limits) -> None:
        if not (math.isfinite(self.rate_hz) and self.rate_hz > 0):
            raise ValueError(f"rate_hz must be a finite number > 0, got {self.rate_hz}")
        if self.duration_s is not None and not (math.isfinite(self.duration_s) and self.duration_s >= 0):
            raise ValueError(f"duration must be a finite number >= 0, got {self.duration_s}")
        if not (math.isfinite(self.leader_gripper_min) and math.isfinite(self.leader_gripper_max)):
            raise ValueError("leader gripper min/max must be finite numbers")
        if self.leader_gripper_min == self.leader_gripper_max:
            raise ValueError(f"leader gripper min and max must differ (both are {self.leader_gripper_min})")
        if (
            isinstance(self.max_leader_read_errors, bool)
            or not isinstance(self.max_leader_read_errors, int)
            or self.max_leader_read_errors < 1
        ):
            raise ValueError(f"max_leader_read_errors must be an integer >= 1, got {self.max_leader_read_errors}")
        limits.check_strength(self.strength_pct)


@dataclass(frozen=True)
class TeleopResult:
    ok: bool
    reason: str
    ticks: int
    interrupted: bool
    start_rad: float
    end_rad: float
    last_cmd_rad: float


def map_gripper_to_rad(
    leader_val: float,
    leader_min: float,
    leader_max: float,
    limits: Limits,
    *,
    invert: bool = False,
) -> float:
    """Linearly map leader gripper reading from [leader_min, leader_max] to Dex1-1 [closed_target_rad, open_target_rad].

    Values outside [leader_min, leader_max] are clamped to the endpoint targets, and the result is clamped to
    [limits.position_min_rad, limits.open_limit_rad].
    """
    if not (math.isfinite(leader_val) and math.isfinite(leader_min) and math.isfinite(leader_max)):
        raise ValueError("gripper values and bounds must be finite numbers")
    if leader_max == leader_min:
        raise ValueError(f"leader_min and leader_max must differ (both are {leader_min})")
    u = (leader_val - leader_min) / (leader_max - leader_min)
    u = max(0.0, min(1.0, u))
    if invert:
        u = 1.0 - u
    rad = limits.closed_target_rad + u * (limits.open_target_rad - limits.closed_target_rad)
    return max(limits.position_min_rad, min(limits.open_limit_rad, rad))


def step_rate_limit(current: float, desired: float, max_step: float) -> float:
    """Advance `current` toward `desired` by at most `max_step` (must be > 0)."""
    if not (math.isfinite(max_step) and max_step > 0):
        raise ValueError(f"max_step must be a finite number > 0, got {max_step}")
    delta = desired - current
    if abs(delta) <= max_step:
        return desired
    return current + math.copysign(max_step, delta)


def _clamp_relative_goals(
    goal_pos: dict[str, float],
    present_pos: dict[str, float],
    max_relative_target: float,
) -> dict[str, float]:
    clamped: dict[str, float] = {}
    for motor, goal in goal_pos.items():
        present = present_pos[motor]
        diff = goal - present
        if abs(diff) > max_relative_target:
            clamped[motor] = present + math.copysign(max_relative_target, diff)
        else:
            clamped[motor] = goal
    return clamped


class MockSOLeader:
    """Simulated 6-DOF SO101 leader arm for hardware-free teleop testing."""

    def __init__(
        self,
        *,
        dt: float = 0.04,
        gripper_min: float = 0.0,
        gripper_max: float = 100.0,
        step_mode: bool = False,
    ) -> None:
        self._dt = dt
        self._gripper_min = gripper_min
        self._gripper_max = gripper_max
        self._step_mode = step_mode
        self._step = 0
        self.is_connected = False

    def connect(self, calibrate: bool = True) -> None:
        self.is_connected = True

    def get_action(self) -> dict[str, float]:
        if not self.is_connected:
            raise RuntimeError("MockSOLeader is not connected")
        t_s = self._step * self._dt
        self._step += 1
        span = self._gripper_max - self._gripper_min
        if self._step_mode:
            gripper = self._gripper_max if (int(t_s) % 2 == 1) else self._gripper_min
        else:
            gripper = self._gripper_min + span * 0.5 * (1.0 - math.cos(math.pi * t_s))
        return {
            "shoulder_pan.pos": 15.0 * math.sin(0.8 * t_s),
            "shoulder_lift.pos": 10.0 * math.sin(0.6 * t_s),
            "elbow_flex.pos": 12.0 * math.cos(0.7 * t_s),
            "wrist_flex.pos": 8.0 * math.sin(1.0 * t_s),
            "wrist_roll.pos": 20.0 * math.sin(0.5 * t_s),
            GRIPPER_KEY: gripper,
        }

    def disconnect(self) -> None:
        self.is_connected = False


class MockSOFollower:
    """Simulated 5-joint SO101 follower arm (ignores gripper; records sent arm actions)."""

    def __init__(self, *, max_relative_target: float | None = None) -> None:
        self.max_relative_target = max_relative_target
        self.is_connected = False
        self.positions: dict[str, float] = {j: 0.0 for j in ARM_JOINTS}
        self.sent_actions: list[dict[str, float]] = []

    def connect(self, calibrate: bool = True) -> None:
        self.is_connected = True

    def send_action(self, action: dict[str, float]) -> dict[str, float]:
        if not self.is_connected:
            raise RuntimeError("MockSOFollower is not connected")
        goal_pos = {joint: float(action[f"{joint}.pos"]) for joint in ARM_JOINTS if f"{joint}.pos" in action}
        if self.max_relative_target is not None:
            goal_pos = _clamp_relative_goals(goal_pos, self.positions, self.max_relative_target)
        self.positions.update(goal_pos)
        sent = {f"{joint}.pos": val for joint, val in goal_pos.items()}
        self.sent_actions.append(sent)
        return sent

    def disconnect(self) -> None:
        self.is_connected = False


def _import_lerobot_core() -> dict[str, Any]:
    try:
        import draccus
        from lerobot.motors import Motor, MotorCalibration, MotorNormMode
        from lerobot.motors.feetech import FeetechMotorsBus, OperatingMode
        from lerobot.robots.utils import ensure_safe_goal_position
        from lerobot.teleoperators.so_leader import SO101Leader, SOLeaderTeleopConfig
        from lerobot.utils.constants import HF_LEROBOT_CALIBRATION, ROBOTS
    except ImportError as e:
        raise RuntimeError(
            "SO101 hardware teleop requires lerobot (run from the lerobot virtualenv, or pass --mock-arm)"
        ) from e
    return {
        "draccus": draccus,
        "Motor": Motor,
        "MotorCalibration": MotorCalibration,
        "MotorNormMode": MotorNormMode,
        "FeetechMotorsBus": FeetechMotorsBus,
        "OperatingMode": OperatingMode,
        "ensure_safe_goal_position": ensure_safe_goal_position,
        "SO101Leader": SO101Leader,
        "SOLeaderTeleopConfig": SOLeaderTeleopConfig,
        "HF_LEROBOT_CALIBRATION": HF_LEROBOT_CALIBRATION,
        "ROBOTS": ROBOTS,
    }


def build_follower_motors(
    *,
    use_degrees: bool = True,
    has_gripper: bool = False,
    motor_cls: Any = None,
    norm_mode_enum: Any = None,
) -> dict[str, Any]:
    """Build the Feetech motor map for the SO101 follower (5 arm joints by default; ID 6 optional)."""
    if motor_cls is None or norm_mode_enum is None:
        lr = _import_lerobot_core()
        motor_cls = lr["Motor"]
        norm_mode_enum = lr["MotorNormMode"]
    norm_mode_body = norm_mode_enum.DEGREES if use_degrees else norm_mode_enum.RANGE_M100_100
    motors: dict[str, Any] = {
        "shoulder_pan": motor_cls(1, "sts3215", norm_mode_body),
        "shoulder_lift": motor_cls(2, "sts3215", norm_mode_body),
        "elbow_flex": motor_cls(3, "sts3215", norm_mode_body),
        "wrist_flex": motor_cls(4, "sts3215", norm_mode_body),
        "wrist_roll": motor_cls(5, "sts3215", norm_mode_body),
    }
    if has_gripper:
        motors["gripper"] = motor_cls(6, "sts3215", norm_mode_enum.RANGE_0_100)
    return motors


class SO101LeaderArm:
    """SO101 leader adapter using lerobot's SO101Leader with macOS-safe individual reads."""

    def __init__(
        self,
        port: str,
        *,
        leader_id: str = "so101_leader",
        use_degrees: bool = True,
        read_attempts: int = DEFAULT_LEADER_READ_ATTEMPTS,
        retry_sleep_s: float = DEFAULT_LEADER_RETRY_SLEEP_S,
        lr_deps: dict[str, Any] | None = None,
    ) -> None:
        if isinstance(read_attempts, bool) or not isinstance(read_attempts, int) or read_attempts < 1:
            raise ValueError(f"read_attempts must be an integer >= 1, got {read_attempts}")
        lr = lr_deps if lr_deps is not None else _import_lerobot_core()
        cfg = lr["SOLeaderTeleopConfig"](port=port, id=leader_id, use_degrees=use_degrees)
        self._leader = lr["SO101Leader"](cfg)
        self._read_attempts = read_attempts
        self._retry_sleep_s = retry_sleep_s

    @property
    def is_connected(self) -> bool:
        return bool(self._leader.is_connected)

    def connect(self, calibrate: bool = True) -> None:
        self._leader.connect(calibrate=calibrate)

    def get_action(self) -> dict[str, float]:
        bus = self._leader.bus
        ser = getattr(getattr(bus, "port_handler", None), "ser", None)
        attempts = getattr(self, "_read_attempts", DEFAULT_LEADER_READ_ATTEMPTS)
        retry_sleep_s = getattr(self, "_retry_sleep_s", DEFAULT_LEADER_RETRY_SLEEP_S)
        action: dict[str, float] = {}
        for motor in bus.motors:
            for attempt in range(attempts):
                if ser is not None:
                    ser.reset_input_buffer()
                try:
                    action[f"{motor}.pos"] = float(bus.read("Present_Position", motor, num_retry=5))
                    break
                except (RuntimeError, ConnectionError):
                    if attempt + 1 >= attempts:
                        raise
                    if ser is not None:
                        ser.reset_input_buffer()
                    if retry_sleep_s > 0:
                        time.sleep(retry_sleep_s)
        return action

    def disconnect(self) -> None:
        if self.is_connected:
            self._leader.disconnect()


class SO101FollowerArm:
    """SO101 follower arm adapter for Dex1-1 teleop.

    By default, excludes motor ID 6 (`gripper`) from the Feetech bus so replacing the stock gripper with a Dex1-1
    hand does not fail bus checks. Even when `has_gripper=True`, `send_action` only commands the 5 arm joints.
    Uses individual read/write calls (never sync_read/sync_write) to preserve the macOS CH340 half-duplex fix.
    """

    def __init__(
        self,
        port: str,
        *,
        follower_id: str = "so101",
        use_degrees: bool = True,
        has_gripper: bool = False,
        max_relative_target: float | None = None,
        calibration_dir: Path | None = None,
        inter_write_sleep_s: float = DEFAULT_INTER_WRITE_SLEEP_S,
        bus_factory: Callable[..., Any] | None = None,
        lr_deps: dict[str, Any] | None = None,
    ) -> None:
        if max_relative_target is not None and not (math.isfinite(max_relative_target) and max_relative_target > 0):
            raise ValueError(f"max_relative_target must be a finite number > 0, got {max_relative_target}")
        self._lr = lr_deps if lr_deps is not None else _import_lerobot_core()
        self.port = port
        self.follower_id = follower_id
        self.use_degrees = use_degrees
        self.has_gripper = has_gripper
        self.max_relative_target = max_relative_target
        self.inter_write_sleep_s = inter_write_sleep_s

        cal_dir = calibration_dir or (self._lr["HF_LEROBOT_CALIBRATION"] / self._lr["ROBOTS"] / "so_follower")
        self.calibration_dir = Path(cal_dir)
        self.calibration_fpath = self.calibration_dir / f"{follower_id}.json"

        self.motors = build_follower_motors(
            use_degrees=use_degrees,
            has_gripper=has_gripper,
            motor_cls=self._lr["Motor"],
            norm_mode_enum=self._lr["MotorNormMode"],
        )
        self._full_calibration = self._load_calibration_file()
        # Filter calibration to active bus motors so an existing 6-joint calibration file works cleanly on a 5-joint bus.
        self.calibration = {k: v for k, v in self._full_calibration.items() if k in self.motors}

        factory = bus_factory or self._lr["FeetechMotorsBus"]
        self.bus = factory(port=port, motors=self.motors, calibration=self.calibration)

    def _load_calibration_file(self) -> dict[str, Any]:
        if not self.calibration_fpath.is_file():
            return {}
        draccus = self._lr["draccus"]
        MotorCalibration = self._lr["MotorCalibration"]
        with open(self.calibration_fpath, encoding="utf-8") as f, draccus.config_type("json"):
            return dict(draccus.load(dict[str, MotorCalibration], f))

    def _save_calibration_file(self) -> None:
        self.calibration_dir.mkdir(parents=True, exist_ok=True)
        draccus = self._lr["draccus"]
        merged = {**self._full_calibration, **self.calibration}
        with open(self.calibration_fpath, "w", encoding="utf-8") as f, draccus.config_type("json"):
            draccus.dump(merged, f, indent=4)

    @property
    def is_connected(self) -> bool:
        return bool(self.bus.is_connected)

    def connect(self, calibrate: bool = True) -> None:
        self.bus.connect()
        if calibrate and not self.bus.is_calibrated:
            self.calibrate()
        self.configure()

    def calibrate(self) -> None:
        OperatingMode = self._lr["OperatingMode"]
        MotorCalibration = self._lr["MotorCalibration"]
        if self.calibration and set(self.calibration) == set(self.bus.motors):
            user_input = input(
                f"Press ENTER to use provided calibration file associated with the id {self.follower_id}, "
                "or type 'c' and press ENTER to run calibration: "
            )
            if user_input.strip().lower() != "c":
                self.bus.write_calibration(self.calibration)
                return

        self.bus.disable_torque()
        for motor in self.bus.motors:
            self.bus.write("Operating_Mode", motor, OperatingMode.POSITION.value)

        input(f"Move follower '{self.follower_id}' to the middle of its range of motion and press ENTER....")
        homing_offsets = self.bus.set_half_turn_homings()

        full_turn_motor = "wrist_roll"
        unknown_range_motors = [m for m in self.bus.motors if m != full_turn_motor]
        print(
            f"Move all joints except '{full_turn_motor}' sequentially through their "
            "entire ranges of motion.\nRecording positions. Press ENTER to stop..."
        )
        range_mins, range_maxes = self.bus.record_ranges_of_motion(unknown_range_motors)
        range_mins[full_turn_motor] = 0
        range_maxes[full_turn_motor] = 4095

        self.calibration = {
            motor: MotorCalibration(
                id=m.id,
                drive_mode=0,
                homing_offset=homing_offsets[motor],
                range_min=range_mins[motor],
                range_max=range_maxes[motor],
            )
            for motor, m in self.bus.motors.items()
        }
        self.bus.write_calibration(self.calibration)
        self._save_calibration_file()
        print("Calibration saved to", self.calibration_fpath)

    def configure(self) -> None:
        OperatingMode = self._lr["OperatingMode"]
        with self.bus.torque_disabled():
            self.bus.configure_motors()
            for motor in self.bus.motors:
                self.bus.write("Operating_Mode", motor, OperatingMode.POSITION.value)
                self.bus.write("P_Coefficient", motor, 16)
                self.bus.write("I_Coefficient", motor, 0)
                self.bus.write("D_Coefficient", motor, 32)
                if motor == "gripper":
                    self.bus.write("Max_Torque_Limit", motor, 500)
                    self.bus.write("Protection_Current", motor, 250)
                    self.bus.write("Overload_Torque", motor, 25)

    def send_action(self, action: dict[str, float]) -> dict[str, float]:
        """Command the 5 arm joints individually (never commands `gripper` and never uses sync_write/sync_read)."""
        goal_pos = {
            joint: float(action[f"{joint}.pos"])
            for joint in ARM_JOINTS
            if joint in self.bus.motors and f"{joint}.pos" in action
        }
        ser = getattr(getattr(self.bus, "port_handler", None), "ser", None)

        if self.max_relative_target is not None and goal_pos:
            present_pos: dict[str, float] = {}
            for motor in goal_pos:
                if ser is not None:
                    ser.reset_input_buffer()
                present_pos[motor] = float(self.bus.read("Present_Position", motor, num_retry=5))
            ensure_safe = self._lr.get("ensure_safe_goal_position")
            if ensure_safe is not None:
                goal_present = {m: (g, present_pos[m]) for m, g in goal_pos.items()}
                goal_pos = ensure_safe(goal_present, self.max_relative_target)
            else:
                goal_pos = _clamp_relative_goals(goal_pos, present_pos, self.max_relative_target)

        for motor, pos_val in goal_pos.items():
            if ser is not None:
                ser.reset_input_buffer()
            self.bus.write("Goal_Position", motor, pos_val)
            if self.inter_write_sleep_s > 0:
                time.sleep(self.inter_write_sleep_s)

        return {f"{motor}.pos": val for motor, val in goal_pos.items()}

    def disconnect(self) -> None:
        if self.is_connected:
            self.bus.disconnect(disable_torque=True)


def _port_tag(vid: int | None, pid: int | None) -> str:
    if (vid, pid) == (ESP_PROG_VID, ESP_PROG_PID):
        return " [ESP-Prog FT2232H]"
    if (vid, pid) == (BOX_VID, BOX_PID):
        return " [Unitree Box CH343]"
    if vid == CH340_VID and pid in CH340_PIDS:
        return " [SO101 / CH340/CH343 USB-Serial]"
    return ""


def list_available_ports(say: Callable[[str], None] = print) -> int:
    """List serial ports and ESP-Prog FTDI devices without moving or opening any hardware."""
    say("Serial ports:")
    try:
        from serial.tools import list_ports

        ports = sorted(list_ports.comports(), key=lambda p: p.device)
        if not ports:
            say("  (none)")
        for p in ports:
            vid_pid = f"{p.vid:04x}:{p.pid:04x}" if p.vid is not None and p.pid is not None else "----:----"
            tag = _port_tag(p.vid, p.pid)
            extras = [x for x in (p.description if p.description != "n/a" else "", p.serial_number or "", p.location or "") if x]
            detail = " | ".join(extras)
            say(f"  {p.device}  ({vid_pid}){tag}" + (f"  {detail}" if detail else ""))
    except ImportError:
        say("  pyserial is not installed (install with: pip install pyserial)")

    say("ESP-Prog / FTDI USB devices:")
    try:
        from pyftdi.ftdi import Ftdi

        devices = Ftdi.list_devices()
        if not devices:
            say("  (none)")
        for idx, (desc, ifaces) in enumerate(devices, start=1):
            vid_pid = f"{desc.vid:04x}:{desc.pid:04x}"
            tag = " [ESP-Prog FT2232H]" if (desc.vid, desc.pid) == (ESP_PROG_VID, ESP_PROG_PID) else ""
            url = f"ftdi://ftdi:2232h/{idx}" if (desc.vid, desc.pid) == (ESP_PROG_VID, ESP_PROG_PID) else ""
            sn = f" sn={desc.sn}" if desc.sn else ""
            say(f"  {vid_pid}{tag}  ifaces={ifaces}{sn}  {desc.description or ''}" + (f"  url={url}" if url else ""))
    except ImportError:
        say("  pyftdi is not installed (install with: pip install 'dex1-rs485[espprog]')")
    except Exception as e:
        say(f"  FTDI scan unavailable: {e}")

    return 0


def run_teleop_loop(
    ctrl: Controller,
    leader: LeaderArm,
    follower: FollowerArm | None,
    tcfg: TeleopConfig,
    *,
    say: Callable[[str], None] = print,
    cancel: Callable[[], bool] | None = None,
) -> TeleopResult:
    """Fixed-rate real-time teleoperation loop for SO101 + Dex1-1.

    Streams position commands directly via `build_position` + `link.txrx(..., kind="teleop")`, rate-limited to
    `limits.max_speed_rad_s * dt` per tick, checking every reply via `check_reply()` and `max_missed_replies`.
    Always calls `ctrl.brake()` on normal exit, Ctrl-C, SIGTERM, anomaly, or exception.
    """
    lim, hand, link = ctrl.limits, ctrl.hand, ctrl.link
    tcfg.validate(lim)
    kp = ctrl.kp_from_pct(tcfg.strength_pct)
    dt = 1.0 / tcfg.rate_hz
    max_step = lim.max_speed_rad_s * dt
    max_ticks = None if tcfg.duration_s is None else (0 if tcfg.duration_s == 0 else max(1, round(tcfg.duration_s * tcfg.rate_hz)))
    status_every = max(1, round(tcfg.status_interval_s * tcfg.rate_hz))

    q0 = ctrl.read_state("teleop_start").output_rad
    if not lim.position_min_rad - lim.start_slack_rad <= q0 <= lim.open_limit_rad + lim.start_slack_rad:
        raise ValueError(t("uncalibrated", q=q0))
    cmd_rad = max(lim.position_min_rad, min(lim.open_limit_rad, q0))

    stop_by_signal = False
    is_main = threading.current_thread() is threading.main_thread()
    prev_sigterm = None

    def _on_sigterm(signum: int, frame: Any) -> None:
        nonlocal stop_by_signal
        stop_by_signal = True

    if is_main:
        prev_sigterm = signal.getsignal(signal.SIGTERM)
        signal.signal(signal.SIGTERM, _on_sigterm)

    arm_label = "disabled" if follower is None else type(follower).__name__
    say(t("teleop_start", rate=tcfg.rate_hz, strength=tcfg.strength_pct, arm=arm_label))

    pacer = ctrl._pacer_factory()
    t_start = time.monotonic()
    ticks = 0
    misses = 0
    leader_errors = 0
    last_action: dict[str, float] | None = None
    reason = ""
    interrupted = False
    last_q = q0

    try:
        i = 0
        while True:
            if stop_by_signal or ctrl.cancel() or (cancel is not None and cancel()):
                interrupted = True
                break
            if max_ticks is not None:
                if i >= max_ticks:
                    break
                if tcfg.duration_s is not None and i > 0 and (time.monotonic() - t_start) >= tcfg.duration_s:
                    break
            i += 1

            try:
                leader_action = leader.get_action()
            except (RuntimeError, ConnectionError, OSError) as e:
                leader_errors += 1
                if last_action is None or leader_errors >= tcfg.max_leader_read_errors:
                    reason = f"leader read failed ({leader_errors}x): {e}"
                    break
                leader_action = last_action
            else:
                leader_errors = 0
                last_action = leader_action
            if follower is not None:
                follower.send_action(leader_action)

            if GRIPPER_KEY not in leader_action:
                raise KeyError(f"leader action missing {GRIPPER_KEY!r}")
            leader_gripper = float(leader_action[GRIPPER_KEY])
            desired_rad = map_gripper_to_rad(
                leader_gripper,
                tcfg.leader_gripper_min,
                tcfg.leader_gripper_max,
                lim,
                invert=tcfg.invert_gripper,
            )
            cmd_rad = step_rate_limit(cmd_rad, desired_rad, max_step)
            cmd_rad = max(lim.position_min_rad, min(lim.open_limit_rad, cmd_rad))

            frame = build_position(hand.motor_id, cmd_rad + link.zero_rad, kp, hand.kd_raw)
            reply = link.txrx(
                frame,
                "teleop",
                step=i,
                target=round(cmd_rad, 4),
                desired=round(desired_rad, 4),
                leader_gripper=round(leader_gripper, 3),
            )
            ticks = i
            misses = misses + 1 if reply is None else 0
            if misses >= lim.max_missed_replies:
                reason = t("misses", n=misses)
                break
            if reply is not None:
                last_q = reply.output_rad
                reason = check_reply(reply, hand.motor_id, lim, cmd_rad)
                if reason:
                    break

            if i % status_every == 0:
                temp_str = f"{reply.temp_case}/{reply.temp_coil} C" if reply is not None else "--"
                volt_str = f"{reply.volts:.1f} V" if reply is not None else "--"
                say(
                    f"  tick={i}  leader_grip={leader_gripper:5.1f}  cmd={cmd_rad:.3f} rad  "
                    f"q={last_q:.3f} rad  temp={temp_str}  {volt_str}"
                )

            pacer.wait_until(i * dt)
    except KeyboardInterrupt:
        interrupted = True
    finally:
        ctrl.brake()
        if is_main and prev_sigterm is not None:
            signal.signal(signal.SIGTERM, prev_sigterm)

    if reason:
        say(t("teleop_aborted", reason=reason))
    else:
        say(t("teleop_done", ticks=ticks))
    return TeleopResult(
        ok=not reason,
        reason=reason,
        ticks=ticks,
        interrupted=interrupted,
        start_rad=q0,
        end_rad=last_q,
        last_cmd_rad=cmd_rad,
    )
