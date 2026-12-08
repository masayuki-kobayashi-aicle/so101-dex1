from __future__ import annotations

import json
import math
import struct
from dataclasses import dataclass
from enum import Enum

import pytest

from dex1_rs485.config import Limits
from dex1_rs485.protocol import GEAR_RATIO, ROTOR_COUNTS_PER_REV, STATUS_FOC, STATUS_LOCK

from so101_dex1.teleop import (
    ALL_LEADER_JOINTS,
    ARM_JOINTS,
    GRIPPER_KEY,
    MockSOFollower,
    MockSOLeader,
    SO101FollowerArm,
    SO101LeaderArm,
    TeleopConfig,
    map_gripper_to_rad,
    run_teleop_loop,
    step_rate_limit,
)


def _decode_frame(frame: bytes) -> tuple[int, float, int]:
    """Return (status, pos_out_rad, kp_raw) from a 20-byte control frame."""
    mode, _, _tor, _spd, pos, kp, _kd = struct.unpack("<BBhhiHH", frame[2:16])
    status = (mode >> 4) & 0x7
    pos_rad = pos / ROTOR_COUNTS_PER_REV * 2 * math.pi / GEAR_RATIO
    return status, pos_rad, kp


def _foc_positions(hand) -> list[float]:
    out = []
    for f in hand.sent:
        status, pos_rad, kp = _decode_frame(f)
        if status == STATUS_FOC and kp > 0:
            out.append(pos_rad)
    return out


def _tail_statuses(hand, n: int = 4) -> set[int]:
    return {(f[2] >> 4) & 0x7 for f in hand.sent[-n:]}


class _ConstantLeader:
    def __init__(self, gripper: float, *, fail_on_tick: int | None = None, exc: BaseException | None = None) -> None:
        self.gripper = gripper
        self.fail_on_tick = fail_on_tick
        self.exc = exc
        self.calls = 0
        self.is_connected = True

    def connect(self, calibrate: bool = True) -> None:
        self.is_connected = True

    def get_action(self) -> dict[str, float]:
        self.calls += 1
        if self.fail_on_tick is not None and self.calls == self.fail_on_tick:
            assert self.exc is not None
            raise self.exc
        return {
            "shoulder_pan.pos": 10.0,
            "shoulder_lift.pos": -5.0,
            "elbow_flex.pos": 20.0,
            "wrist_flex.pos": 0.0,
            "wrist_roll.pos": 15.0,
            GRIPPER_KEY: self.gripper,
        }

    def disconnect(self) -> None:
        self.is_connected = False


# --- 1. Gripper mapping ---


def test_map_gripper_normal_and_midpoint():
    lim = Limits()
    assert map_gripper_to_rad(0.0, 0.0, 100.0, lim) == pytest.approx(lim.closed_target_rad)
    assert map_gripper_to_rad(100.0, 0.0, 100.0, lim) == pytest.approx(lim.open_target_rad)
    mid = (lim.closed_target_rad + lim.open_target_rad) / 2
    assert map_gripper_to_rad(50.0, 0.0, 100.0, lim) == pytest.approx(mid)


def test_map_gripper_inverted():
    lim = Limits()
    assert map_gripper_to_rad(0.0, 0.0, 100.0, lim, invert=True) == pytest.approx(lim.open_target_rad)
    assert map_gripper_to_rad(100.0, 0.0, 100.0, lim, invert=True) == pytest.approx(lim.closed_target_rad)
    assert map_gripper_to_rad(25.0, 0.0, 100.0, lim, invert=True) == pytest.approx(
        lim.closed_target_rad + 0.75 * (lim.open_target_rad - lim.closed_target_rad)
    )


def test_map_gripper_clamped_and_custom_bounds():
    lim = Limits()
    assert map_gripper_to_rad(-50.0, 0.0, 100.0, lim) == pytest.approx(lim.closed_target_rad)
    assert map_gripper_to_rad(250.0, 0.0, 100.0, lim) == pytest.approx(lim.open_target_rad)
    assert map_gripper_to_rad(-50.0, 0.0, 100.0, lim, invert=True) == pytest.approx(lim.open_target_rad)
    assert map_gripper_to_rad(250.0, 0.0, 100.0, lim, invert=True) == pytest.approx(lim.closed_target_rad)
    assert map_gripper_to_rad(50.0, 10.0, 90.0, lim) == pytest.approx(
        (lim.closed_target_rad + lim.open_target_rad) / 2
    )
    assert lim.position_min_rad <= map_gripper_to_rad(1000.0, 10.0, 90.0, lim) <= lim.open_limit_rad


def test_map_gripper_rejects_bad_bounds():
    lim = Limits()
    with pytest.raises(ValueError):
        map_gripper_to_rad(50.0, 10.0, 10.0, lim)
    with pytest.raises(ValueError):
        map_gripper_to_rad(float("nan"), 0.0, 100.0, lim)


# --- 2. Rate limiting ---


def test_step_rate_limit_caps_both_directions():
    assert step_rate_limit(0.0, 5.0, 0.06) == pytest.approx(0.06)
    assert step_rate_limit(5.0, 0.0, 0.06) == pytest.approx(4.94)
    assert step_rate_limit(1.0, 1.03, 0.06) == pytest.approx(1.03)
    with pytest.raises(ValueError):
        step_rate_limit(0.0, 1.0, 0.0)


def test_teleop_initial_convergence_is_rate_limited_and_does_not_trip_tracking_error(ctrl, hand):
    """Hand starts closed (~0 rad), leader starts wide open (100 -> 5.1 rad).

    Every tick must advance cmd by at most max_speed_rad_s * dt (0.06 rad at 25 Hz) so tracking error never trips.
    """
    leader = _ConstantLeader(100.0)
    follower = MockSOFollower()
    follower.connect()
    tcfg = TeleopConfig(rate_hz=25.0, duration_s=4.0, strength_pct=50.0)
    res = run_teleop_loop(ctrl, leader, follower, tcfg, say=lambda _: None)

    assert res.ok and not res.interrupted and res.ticks == 100
    cmds = _foc_positions(hand)
    assert len(cmds) == 100
    max_step = ctrl.limits.max_speed_rad_s / tcfg.rate_hz
    assert abs(cmds[0] - res.start_rad) <= max_step + 1e-3
    for prev, cur in zip(cmds, cmds[1:]):
        assert abs(cur - prev) <= max_step + 1e-3
    assert cmds[-1] == pytest.approx(ctrl.limits.open_target_rad, abs=0.01)
    assert res.end_rad > 4.9
    expected_kp = ctrl.kp_from_pct(50.0)
    foc_kps = {_decode_frame(f)[2] for f in hand.sent if _decode_frame(f)[0] == STATUS_FOC and _decode_frame(f)[2] > 0}
    assert foc_kps == {expected_kp}
    assert STATUS_LOCK in _tail_statuses(hand)
    assert len(follower.sent_actions) == 100
    assert all(set(a.keys()) == {f"{j}.pos" for j in ARM_JOINTS} for a in follower.sent_actions)


def test_teleop_applies_zero_rad_offset(ctrl, hand):
    ctrl.link.zero_rad = 0.25
    hand.q = 0.25  # output_rad = 0.0
    leader = _ConstantLeader(0.0)  # desired = 0.1 rad -> raw = 0.35 rad
    res = run_teleop_loop(ctrl, leader, None, TeleopConfig(rate_hz=25.0, duration_s=0.4), say=lambda _: None)
    assert res.ok
    cmds = _foc_positions(hand)
    assert cmds[-1] == pytest.approx(ctrl.limits.closed_target_rad + 0.25, abs=0.01)


# --- 3. 5-joint follower bus excluding ID 6 & individual read/write ---


class _FakeNormMode(Enum):
    DEGREES = "degrees"
    RANGE_M100_100 = "range_m100_100"
    RANGE_0_100 = "range_0_100"


class _FakeOperatingMode(Enum):
    POSITION = 0


@dataclass(frozen=True)
class _FakeMotor:
    id: int
    model: str
    norm_mode: _FakeNormMode


@dataclass
class _FakeCalibration:
    id: int
    drive_mode: int
    homing_offset: int
    range_min: int
    range_max: int


class _FakeDraccus:
    class _Ctx:
        def __enter__(self):
            return self

        def __exit__(self, *args):
            return False

    def config_type(self, _fmt: str):
        return self._Ctx()

    def load(self, _tp, f):
        raw = json.load(f)
        return {k: _FakeCalibration(**v) for k, v in raw.items()}

    def dump(self, obj, f, indent=4):
        json.dump({k: v.__dict__ for k, v in obj.items()}, f, indent=indent)


class _FakeSerial:
    def __init__(self) -> None:
        self.reset_calls = 0

    def reset_input_buffer(self) -> None:
        self.reset_calls += 1


class _FakePortHandler:
    def __init__(self) -> None:
        self.ser = _FakeSerial()


class _FakeFeetechBus:
    def __init__(self, port: str, motors: dict, calibration: dict) -> None:
        self.port = port
        self.motors = motors
        self.calibration = calibration
        self.port_handler = _FakePortHandler()
        self.is_connected = False
        self.is_calibrated = True
        self.reads: list[tuple[str, str]] = []
        self.writes: list[tuple[str, str, float]] = []
        self.positions: dict[str, float] = {m: 0.0 for m in motors}
        self.disabled_on_disconnect: bool | None = None

    def connect(self) -> None:
        self.is_connected = True

    def disconnect(self, disable_torque: bool = True) -> None:
        self.disabled_on_disconnect = disable_torque
        self.is_connected = False

    def configure_motors(self) -> None:
        pass

    class _TorqueOff:
        def __enter__(self):
            return self

        def __exit__(self, *args):
            return False

    def torque_disabled(self):
        return self._TorqueOff()

    def read(self, data_name: str, motor: str, num_retry: int = 0):
        self.reads.append((data_name, motor))
        return self.positions[motor]

    def write(self, data_name: str, motor: str, value: float) -> None:
        self.writes.append((data_name, motor, value))
        if data_name == "Goal_Position":
            self.positions[motor] = value

    def sync_read(self, *args, **kwargs):
        raise AssertionError("sync_read must never be called on macOS CH340 follower bus")

    def sync_write(self, *args, **kwargs):
        raise AssertionError("sync_write must never be called on macOS CH340 follower bus")


def _fake_lr_deps(cal_root):
    return {
        "draccus": _FakeDraccus(),
        "Motor": _FakeMotor,
        "MotorCalibration": _FakeCalibration,
        "MotorNormMode": _FakeNormMode,
        "FeetechMotorsBus": _FakeFeetechBus,
        "OperatingMode": _FakeOperatingMode,
        "ensure_safe_goal_position": None,
        "HF_LEROBOT_CALIBRATION": cal_root,
        "ROBOTS": "robots",
    }


def _write_6joint_cal(cal_dir, follower_id: str = "so101") -> None:
    cal_dir.mkdir(parents=True, exist_ok=True)
    data = {
        name: {"id": idx, "drive_mode": 0, "homing_offset": 0, "range_min": 0, "range_max": 4095}
        for idx, name in enumerate((*ARM_JOINTS, "gripper"), start=1)
    }
    (cal_dir / f"{follower_id}.json").write_text(json.dumps(data), encoding="utf-8")


def test_follower_5_joint_bus_excludes_gripper_and_filters_calibration(tmp_path):
    cal_dir = tmp_path / "robots" / "so_follower"
    _write_6joint_cal(cal_dir, "so101")

    follower = SO101FollowerArm(
        "/dev/cu.fake",
        follower_id="so101",
        has_gripper=False,
        max_relative_target=5.0,
        inter_write_sleep_s=0.0,
        lr_deps=_fake_lr_deps(tmp_path),
    )
    assert tuple(follower.bus.motors.keys()) == ARM_JOINTS
    assert "gripper" not in follower.bus.motors
    assert [m.id for m in follower.bus.motors.values()] == [1, 2, 3, 4, 5]
    assert set(follower.calibration.keys()) == set(ARM_JOINTS)

    follower.connect(calibrate=True)
    follower.bus.writes.clear()
    follower.bus.reads.clear()

    action = {
        "shoulder_pan.pos": 20.0,
        "shoulder_lift.pos": -10.0,
        "elbow_flex.pos": 3.0,
        "wrist_flex.pos": -2.0,
        "wrist_roll.pos": 4.0,
        "gripper.pos": 99.0,
    }
    sent = follower.send_action(action)
    assert set(sent.keys()) == {f"{j}.pos" for j in ARM_JOINTS}
    assert "gripper.pos" not in sent
    assert sent["shoulder_pan.pos"] == pytest.approx(5.0)
    assert sent["shoulder_lift.pos"] == pytest.approx(-5.0)
    assert sent["elbow_flex.pos"] == pytest.approx(3.0)
    assert [m for _, m in follower.bus.reads] == list(ARM_JOINTS)
    assert [m for _, m, _ in follower.bus.writes] == list(ARM_JOINTS)
    assert follower.bus.port_handler.ser.reset_calls >= 10

    follower.disconnect()
    assert not follower.is_connected
    assert follower.bus.disabled_on_disconnect is True


def test_follower_with_gripper_flag_still_never_commands_gripper(tmp_path):
    cal_dir = tmp_path / "robots" / "so_follower"
    _write_6joint_cal(cal_dir, "so101")

    follower = SO101FollowerArm(
        "/dev/cu.fake",
        follower_id="so101",
        has_gripper=True,
        inter_write_sleep_s=0.0,
        lr_deps=_fake_lr_deps(tmp_path),
    )
    assert "gripper" in follower.bus.motors and follower.bus.motors["gripper"].id == 6
    follower.connect(calibrate=False)
    follower.bus.writes.clear()

    sent = follower.send_action({f"{j}.pos": 1.0 for j in (*ARM_JOINTS, "gripper")})
    assert "gripper.pos" not in sent
    assert all(motor != "gripper" for _, motor, _ in follower.bus.writes)


# --- 4. Anomaly & KeyboardInterrupt / cancel braking ---


def test_teleop_aborts_and_brakes_on_merror(ctrl, hand):
    hand.merror = 0x8
    res = run_teleop_loop(ctrl, _ConstantLeader(50.0), None, TeleopConfig(duration_s=1.0), say=lambda _: None)
    assert not res.ok and "MError" in res.reason
    assert STATUS_LOCK in _tail_statuses(hand)


def test_teleop_aborts_and_brakes_on_over_temp(ctrl, hand):
    hand.temp = ctrl.limits.max_temp_c + 2
    res = run_teleop_loop(ctrl, _ConstantLeader(50.0), None, TeleopConfig(duration_s=1.0), say=lambda _: None)
    assert not res.ok and "temperature" in res.reason
    assert STATUS_LOCK in _tail_statuses(hand)


def test_teleop_aborts_and_brakes_on_stuck_finger(ctrl, hand):
    hand.stuck = True
    res = run_teleop_loop(ctrl, _ConstantLeader(100.0), None, TeleopConfig(duration_s=2.0), say=lambda _: None)
    assert not res.ok and "from the command" in res.reason
    assert STATUS_LOCK in _tail_statuses(hand)


def test_teleop_aborts_and_brakes_on_missed_replies(ctrl, hand):
    hand.silent_after = len(hand.sent) + 1 + 4
    res = run_teleop_loop(ctrl, _ConstantLeader(50.0), None, TeleopConfig(duration_s=2.0), say=lambda _: None)
    assert not res.ok and "missed" in res.reason
    assert STATUS_LOCK in _tail_statuses(hand)


def test_teleop_brakes_on_keyboard_interrupt(ctrl, hand):
    leader = _ConstantLeader(50.0, fail_on_tick=5, exc=KeyboardInterrupt())
    res = run_teleop_loop(ctrl, leader, None, TeleopConfig(duration_s=2.0), say=lambda _: None)
    assert res.ok and res.interrupted and res.ticks == 4
    assert STATUS_LOCK in _tail_statuses(hand)


def test_teleop_brakes_on_cancel_callback(ctrl, hand):
    count = 0

    def cancel() -> bool:
        nonlocal count
        count += 1
        return count > 3

    res = run_teleop_loop(ctrl, _ConstantLeader(50.0), None, TeleopConfig(duration_s=2.0), say=lambda _: None, cancel=cancel)
    assert res.ok and res.interrupted and res.ticks == 3
    assert STATUS_LOCK in _tail_statuses(hand)


def test_teleop_refuses_uncalibrated_hand(ctrl, hand):
    hand.q = 9.0
    with pytest.raises(ValueError, match="calibrate"):
        run_teleop_loop(ctrl, _ConstantLeader(0.0), None, TeleopConfig(duration_s=0.5), say=lambda _: None)


# --- 4b. Transient leader read-error resilience ---


class _FlakyFeetechBus(_FakeFeetechBus):
    def __init__(self, motors: dict, failures: dict[str, list[BaseException]]) -> None:
        super().__init__("/dev/cu.fake", motors, {})
        self._failures = {m: list(errs) for m, errs in failures.items()}
        self.positions = {m: float(idx * 10) for idx, m in enumerate(motors, start=1)}

    def read(self, data_name: str, motor: str, num_retry: int = 0):
        self.reads.append((data_name, motor))
        errs = self._failures.get(motor)
        if errs:
            raise errs.pop(0)
        return self.positions[motor]


def _make_fake_leader_arm(bus: _FakeFeetechBus) -> SO101LeaderArm:
    class _FakeSOLeaderCfg:
        def __init__(self, **kwargs) -> None:
            self.kwargs = kwargs

    class _FakeSOLeader:
        def __init__(self, _cfg) -> None:
            self.bus = bus
            self.is_connected = True

        def connect(self, calibrate: bool = True) -> None:
            self.is_connected = True

        def disconnect(self) -> None:
            self.is_connected = False

    return SO101LeaderArm(
        "/dev/cu.fake",
        lr_deps={"SOLeaderTeleopConfig": _FakeSOLeaderCfg, "SO101Leader": _FakeSOLeader},
    )


def test_leader_get_action_recovers_from_transient_runtime_error(monkeypatch):
    sleeps: list[float] = []
    monkeypatch.setattr("so101_dex1.teleop.time.sleep", lambda s: sleeps.append(s))

    motors = {name: _FakeMotor(idx, "sts3215", _FakeNormMode.DEGREES) for idx, name in enumerate(ALL_LEADER_JOINTS, start=1)}
    bus = _FlakyFeetechBus(
        motors,
        failures={
            "wrist_roll": [RuntimeError("[RxPacketError] Input voltage error!")],
            "gripper": [
                RuntimeError("[RxPacketError] Input voltage error!"),
                ConnectionError("transient timeout"),
            ],
        },
    )
    leader = _make_fake_leader_arm(bus)
    action = leader.get_action()

    assert action["wrist_roll.pos"] == pytest.approx(50.0)
    assert action["gripper.pos"] == pytest.approx(60.0)
    assert set(action.keys()) == {f"{m}.pos" for m in ALL_LEADER_JOINTS}
    assert sleeps == [pytest.approx(0.002)] * 3
    assert bus.port_handler.ser.reset_calls >= len(ALL_LEADER_JOINTS) + 3


def test_leader_get_action_raises_after_three_failed_attempts(monkeypatch):
    sleeps: list[float] = []
    monkeypatch.setattr("so101_dex1.teleop.time.sleep", lambda s: sleeps.append(s))

    motors = {name: _FakeMotor(idx, "sts3215", _FakeNormMode.DEGREES) for idx, name in enumerate(ALL_LEADER_JOINTS, start=1)}
    bus = _FlakyFeetechBus(
        motors,
        failures={
            "wrist_roll": [
                RuntimeError("[RxPacketError] Input voltage error! #1"),
                RuntimeError("[RxPacketError] Input voltage error! #2"),
                RuntimeError("[RxPacketError] Input voltage error! #3"),
            ],
        },
    )
    leader = _make_fake_leader_arm(bus)
    with pytest.raises(RuntimeError, match="#3"):
        leader.get_action()
    assert sleeps == [pytest.approx(0.002)] * 2


class _ScriptedLeader:
    def __init__(self, script: list[dict[str, float] | BaseException]) -> None:
        self._script = list(script)
        self.calls = 0
        self.is_connected = True

    def connect(self, calibrate: bool = True) -> None:
        self.is_connected = True

    def get_action(self) -> dict[str, float]:
        item = self._script[min(self.calls, len(self._script) - 1)]
        self.calls += 1
        if isinstance(item, BaseException):
            raise item
        return dict(item)

    def disconnect(self) -> None:
        self.is_connected = False


def _arm_action(pan: float, gripper: float) -> dict[str, float]:
    return {
        "shoulder_pan.pos": pan,
        "shoulder_lift.pos": 0.0,
        "elbow_flex.pos": 0.0,
        "wrist_flex.pos": 0.0,
        "wrist_roll.pos": 0.0,
        GRIPPER_KEY: gripper,
    }


def test_teleop_config_validates_max_leader_read_errors():
    lim = Limits()
    TeleopConfig(max_leader_read_errors=1).validate(lim)
    for bad in (0, -2, False):
        with pytest.raises(ValueError, match="max_leader_read_errors"):
            TeleopConfig(max_leader_read_errors=bad).validate(lim)


def test_teleop_survives_isolated_leader_read_errors_and_holds_last_action(ctrl, hand):
    script: list[dict[str, float] | BaseException] = [
        _arm_action(10.0, 20.0),
        RuntimeError("[RxPacketError] Input voltage error!"),
        ConnectionError("transient drop"),
        _arm_action(25.0, 40.0),
        OSError("serial glitch"),
        RuntimeError("[RxPacketError] Input voltage error!"),
        _arm_action(30.0, 60.0),
    ]
    leader = _ScriptedLeader(script)
    follower = MockSOFollower()
    follower.connect()
    tcfg = TeleopConfig(rate_hz=25.0, duration_s=len(script) / 25.0, max_leader_read_errors=3)

    res = run_teleop_loop(ctrl, leader, follower, tcfg, say=lambda _: None)

    assert res.ok and not res.interrupted and res.ticks == len(script)
    pans = [a["shoulder_pan.pos"] for a in follower.sent_actions]
    assert pans == [10.0, 10.0, 10.0, 25.0, 25.0, 25.0, 30.0]
    assert STATUS_LOCK in _tail_statuses(hand)


def test_teleop_aborts_and_brakes_when_consecutive_leader_errors_reach_limit(ctrl, hand):
    script: list[dict[str, float] | BaseException] = [
        _arm_action(10.0, 50.0),
        RuntimeError("err 1"),
        RuntimeError("err 2"),
        RuntimeError("err 3"),
        _arm_action(20.0, 50.0),
    ]
    leader = _ScriptedLeader(script)
    follower = MockSOFollower()
    follower.connect()
    tcfg = TeleopConfig(rate_hz=25.0, duration_s=1.0, max_leader_read_errors=3)

    res = run_teleop_loop(ctrl, leader, follower, tcfg, say=lambda _: None)

    assert not res.ok and not res.interrupted
    assert "err 3" in res.reason
    assert res.ticks == 3
    assert [a["shoulder_pan.pos"] for a in follower.sent_actions] == [10.0, 10.0, 10.0]
    assert STATUS_LOCK in _tail_statuses(hand)


def test_teleop_aborts_and_brakes_on_first_tick_leader_error(ctrl, hand):
    leader = _ScriptedLeader([RuntimeError("first-tick Input voltage error!")])
    follower = MockSOFollower()
    follower.connect()
    tcfg = TeleopConfig(rate_hz=25.0, duration_s=1.0, max_leader_read_errors=5)

    res = run_teleop_loop(ctrl, leader, follower, tcfg, say=lambda _: None)

    assert not res.ok and not res.interrupted
    assert res.ticks == 0
    assert "first-tick" in res.reason
    assert follower.sent_actions == []
    assert STATUS_LOCK in _tail_statuses(hand)


def test_mock_leader_and_follower_work_without_lerobot(monkeypatch):
    """Ensure mock teleop never imports lerobot."""
    import builtins

    real_import = builtins.__import__

    def block_lerobot(name, *args, **kwargs):
        if name == "lerobot" or name.startswith("lerobot."):
            raise AssertionError("lerobot must not be imported in mock mode")
        return real_import(name, *args, **kwargs)

    monkeypatch.setattr(builtins, "__import__", block_lerobot)
    leader = MockSOLeader(dt=0.04)
    follower = MockSOFollower(max_relative_target=10.0)
    leader.connect()
    follower.connect()
    action = leader.get_action()
    sent = follower.send_action(action)
    assert set(sent.keys()) == {f"{j}.pos" for j in ARM_JOINTS}
    follower.disconnect()
    leader.disconnect()
