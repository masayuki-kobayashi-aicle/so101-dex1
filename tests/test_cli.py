from __future__ import annotations

import json

import pytest

import dex1_rs485.i18n as dex1_i18n
from so101_dex1.cli import build_parser, main
from so101_dex1.i18n import language, set_language, t
from so101_dex1.teleop import ARM_JOINTS, GRIPPER_KEY


def run_cli(*argv: str):
    try:
        main(list(argv))
    except SystemExit as e:
        return e.code
    return 0


def test_cli_teleop_mock_end_to_end_writes_log(tmp_path, capsys):
    code = run_cli(
        "--transport", "mock",
        "--motor-id", "7",
        "--log-dir", str(tmp_path),
        "teleop",
        "--mock-arm",
        "--duration", "0.2",
        "--rate-hz", "25",
    )
    assert code == 0
    out = capsys.readouterr().out
    assert "teleop running" in out and "braked" in out
    logs = list(tmp_path.glob("teleop-*.jsonl"))
    assert len(logs) == 1
    rows = [json.loads(line) for line in logs[0].read_text().splitlines()]
    assert rows[0]["kind"] == "header"
    assert any(r["kind"] == "teleop" for r in rows)
    assert rows[-1]["kind"] == "brake"


def test_cli_teleop_flags_work_after_subcommand(tmp_path, capsys):
    code = run_cli(
        "teleop",
        "--transport", "mock",
        "--id", "7",
        "--log-dir", str(tmp_path),
        "--lang", "en",
        "--mock-arm",
        "--duration", "0.15",
        "--rate-hz", "25",
        "--strength", "80",
        "--leader-gripper-min", "10",
        "--leader-gripper-max", "90",
        "--invert-gripper",
        "--max-relative-target", "15",
        "--no-use-degrees",
        "--no-calibrate",
        "--follower-has-gripper",
        "--skip-preflight",
        "--auto-zero",
        "--no-log",
    )
    assert code == 0
    out = capsys.readouterr().out
    assert "auto zero done" in out
    assert "teleop running" in out
    assert list(tmp_path.glob("teleop-*.jsonl")) == []


def test_cli_teleop_no_arm_and_auto_zero(tmp_path):
    code = run_cli(
        "--transport", "mock",
        "--log-dir", str(tmp_path),
        "teleop",
        "--no-arm",
        "--auto-zero",
        "--duration", "0.1",
        "--no-log",
    )
    assert code == 0


def test_cli_teleop_list_ports_does_not_open_transport(monkeypatch, capsys):
    monkeypatch.setattr("dex1_rs485.cli.make_transport", lambda cfg: pytest.fail("transport must not be opened"))
    assert run_cli("teleop", "--list-ports") == 0
    out = capsys.readouterr().out
    assert "Serial ports:" in out and "ESP-Prog / FTDI" in out


def test_cli_list_ports_subcommand_does_not_open_transport(monkeypatch, capsys):
    monkeypatch.setattr("dex1_rs485.cli.make_transport", lambda cfg: pytest.fail("transport must not be opened"))
    assert run_cli("list-ports") == 0
    out = capsys.readouterr().out
    assert "Serial ports:" in out and "ESP-Prog / FTDI" in out


def test_cli_probe_mock(capsys):
    assert run_cli("probe", "--transport", "mock", "--motor-id", "7", "--no-log") == 0
    out = capsys.readouterr().out
    assert "id=7 OK" in out


def test_cli_probe_respects_id_flag(capsys):
    assert run_cli("--id", "3", "probe", "--transport", "mock", "--no-log") == 0
    out = capsys.readouterr().out
    assert "id=3 OK" in out


def test_cli_teleop_real_transport_needs_terminal_and_sends_nothing(tmp_path, monkeypatch, capsys):
    monkeypatch.setattr("sys.stdin.isatty", lambda: False, raising=False)
    monkeypatch.setattr("dex1_rs485.cli.make_transport", lambda cfg: pytest.fail("transport must not be opened"))
    code = run_cli(
        "--transport", "espprog",
        "--log-dir", str(tmp_path),
        "teleop",
        "--mock-arm",
        "--duration", "0.2",
    )
    assert code == 2
    assert "Nothing was sent" in capsys.readouterr().out


def test_cli_teleop_requires_ports_when_not_mock_or_no_arm():
    err = run_cli("--transport", "mock", "teleop", "--duration", "0.1")
    assert "leader-port" in str(err)
    assert "so101-dex1 list-ports" in str(err)


def test_cli_teleop_config_toml_loading(tmp_path, capsys):
    cfg_file = tmp_path / "dex1.toml"
    cfg_file.write_text(
        '[hand]\nmotor_id = 5\n\n[transport]\nkind = "mock"\n',
        encoding="utf-8",
    )
    assert run_cli("probe", "--config", str(cfg_file), "--no-log") == 0
    assert "id=5 OK" in capsys.readouterr().out


def test_cli_teleop_japanese_i18n_syncs_with_dex1_rs485(capsys):
    code = run_cli(
        "teleop",
        "--lang", "ja",
        "--transport", "mock",
        "--mock-arm",
        "--duration", "0.1",
        "--no-log",
    )
    assert code == 0
    assert language() == "ja"
    assert dex1_i18n.language() == "ja"
    out = capsys.readouterr().out
    assert "teleop 実行中" in out
    assert "BRAKE 済み" in out


def test_cli_wires_hardware_arm_arguments(monkeypatch):
    created: dict[str, object] = {}

    class _StubLeader:
        def __init__(self, port: str, *, leader_id: str, use_degrees: bool) -> None:
            created["leader"] = (port, leader_id, use_degrees)
            self.is_connected = False
            self.connect_cal = None
            self.disconnected = False

        def connect(self, calibrate: bool = True) -> None:
            self.is_connected = True
            self.connect_cal = calibrate

        def get_action(self) -> dict[str, float]:
            return {**{f"{j}.pos": 0.0 for j in ARM_JOINTS}, GRIPPER_KEY: 50.0}

        def disconnect(self) -> None:
            self.disconnected = True
            self.is_connected = False

    class _StubFollower:
        def __init__(
            self,
            port: str,
            *,
            follower_id: str,
            use_degrees: bool,
            has_gripper: bool,
            max_relative_target: float | None,
        ) -> None:
            created["follower"] = (port, follower_id, use_degrees, has_gripper, max_relative_target)
            self.is_connected = False
            self.connect_cal = None
            self.disconnected = False
            self.actions: list[dict[str, float]] = []

        def connect(self, calibrate: bool = True) -> None:
            self.is_connected = True
            self.connect_cal = calibrate

        def send_action(self, action: dict[str, float]) -> dict[str, float]:
            self.actions.append(action)
            return {f"{j}.pos": action[f"{j}.pos"] for j in ARM_JOINTS}

        def disconnect(self) -> None:
            self.disconnected = True
            self.is_connected = False

    monkeypatch.setattr("so101_dex1.cli.SO101LeaderArm", _StubLeader)
    monkeypatch.setattr("so101_dex1.cli.SO101FollowerArm", _StubFollower)

    code = run_cli(
        "teleop",
        "--transport", "mock",
        "--leader-port", "/dev/cu.leader",
        "--follower-port", "/dev/cu.follower",
        "--leader-id", "my_leader",
        "--follower-id", "my_follower",
        "--no-use-degrees",
        "--no-calibrate",
        "--follower-has-gripper",
        "--max-relative-target", "12.5",
        "--duration", "0.1",
        "--no-log",
    )
    assert code == 0
    assert created["leader"] == ("/dev/cu.leader", "my_leader", False)
    assert created["follower"] == ("/dev/cu.follower", "my_follower", False, True, 12.5)


def test_parser_supports_all_expected_teleop_flags():
    parser = build_parser()
    args = parser.parse_args(
        [
            "teleop",
            "--config", "/tmp/dex1.toml",
            "--lang", "ja",
            "--transport", "mock",
            "--motor-id", "7",
            "--leader-port", "/dev/cu.a",
            "--follower-port", "/dev/cu.b",
            "--leader-id", "l1",
            "--follower-id", "f1",
            "--use-degrees",
            "--no-calibrate",
            "--follower-has-gripper",
            "--max-relative-target", "8",
            "--rate-hz", "30",
            "--strength", "75",
            "--leader-gripper-min", "5",
            "--leader-gripper-max", "95",
            "--invert-gripper",
            "--no-arm",
            "--mock-arm",
            "--skip-preflight",
            "--auto-zero",
            "--duration", "1.5",
            "--list-ports",
            "--no-log",
            "--log-dir", "/tmp/logs",
        ]
    )
    assert args.id == 7
    assert args.use_degrees is True
    assert args.no_calibrate is True
    assert args.follower_has_gripper is True
    assert args.max_relative_target == pytest.approx(8.0)
    assert args.rate_hz == pytest.approx(30.0)
    assert args.strength == pytest.approx(75.0)
    assert args.leader_gripper_min == pytest.approx(5.0)
    assert args.leader_gripper_max == pytest.approx(95.0)
    assert args.invert_gripper is True
    assert args.no_arm is True
    assert args.mock_arm is True
    assert args.skip_preflight is True
    assert args.auto_zero is True
    assert args.duration == pytest.approx(1.5)
    assert args.list_ports is True
    assert args.log is False
    assert args.log_dir == "/tmp/logs"


def test_parser_rejects_unsupported_box_transport_and_box_port():
    parser = build_parser()
    help_text = parser.format_help()
    assert "{espprog,mock}" in help_text
    assert "--box-port" not in help_text
    with pytest.raises(SystemExit) as exc_box:
        parser.parse_args(["--transport", "box", "probe"])
    assert exc_box.value.code == 2
    with pytest.raises(SystemExit) as exc_port:
        parser.parse_args(["--box-port", "/dev/ttyUSB0", "probe"])
    assert exc_port.value.code == 2


def test_i18n_rejects_unknown_language():
    with pytest.raises(ValueError, match="unknown language"):
        set_language("fr")
    assert "teleop running" in t("teleop_start", rate=25, strength=100, arm="MockSOFollower")
