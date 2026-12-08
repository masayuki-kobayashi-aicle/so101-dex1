"""Command line: so101-dex1 {teleop,list-ports,probe}. See README.md."""
from __future__ import annotations

import argparse
import math
import sys
from dataclasses import replace
from pathlib import Path

from dex1_rs485.calibrate import auto_zero
from dex1_rs485.cli import cmd_probe as _dex1_cmd_probe
from dex1_rs485.cli import open_controller
from dex1_rs485.config import Config, load_config
from dex1_rs485.link import LinkError
from dex1_rs485.motion import Controller
from dex1_rs485.preflight import PREFLIGHT_STAGES, run_preflight
from dex1_rs485.prompter import TerminalPrompter

from . import __version__
from .i18n import set_language, t
from .teleop import (
    MockSOFollower,
    MockSOLeader,
    SO101FollowerArm,
    SO101LeaderArm,
    TeleopConfig,
    list_available_ports,
    run_teleop_loop,
)


def _preflight_passed(ctrl: Controller) -> bool:
    """Run dex1-rs485 preflight interactively before moving a real hand."""
    try:
        stages = run_preflight(ctrl, TerminalPrompter())
    except EOFError:
        print(t("input_closed"))
        return False
    return len(stages) == PREFLIGHT_STAGES and all(s.ok for s in stages)


def cmd_list_ports(cfg: Config, args: argparse.Namespace) -> int:
    return list_available_ports()


def cmd_probe(cfg: Config, args: argparse.Namespace) -> int:
    return _dex1_cmd_probe(cfg, args)


def cmd_teleop(cfg: Config, args: argparse.Namespace) -> int:
    if args.list_ports:
        return list_available_ports()

    tcfg = TeleopConfig(
        rate_hz=args.rate_hz,
        duration_s=args.duration,
        strength_pct=args.strength,
        leader_gripper_min=args.leader_gripper_min,
        leader_gripper_max=args.leader_gripper_max,
        invert_gripper=args.invert_gripper,
    )
    tcfg.validate(cfg.limits)
    if args.max_relative_target is not None:
        if not (math.isfinite(args.max_relative_target) and args.max_relative_target > 0):
            raise ValueError(f"max_relative_target must be a finite number > 0, got {args.max_relative_target}")
    if not args.mock_arm and not args.no_arm and (not args.leader_port or not args.follower_port):
        raise ValueError(
            "pass --leader-port and --follower-port, or use --mock-arm / --no-arm "
            "(run `so101-dex1 list-ports` to find ports)"
        )

    real = cfg.transport.kind != "mock"
    need_preflight = real and not args.skip_preflight
    if need_preflight and not sys.stdin.isatty():
        print(t("teleop_need_terminal"))
        return 2

    ctrl = open_controller(cfg, "teleop" if args.log else None)
    leader = None
    follower = None
    try:
        if need_preflight and not _preflight_passed(ctrl):
            return 1
        if args.auto_zero and not need_preflight:
            zero = auto_zero(ctrl)
            if not zero.ok:
                print(t("zero_failed", reason=zero.reason))
                return 1
            print(t("zero_done", zero=zero.zero_rad, travel=zero.travel_rad))

        if args.mock_arm:
            leader = MockSOLeader(
                dt=1.0 / tcfg.rate_hz,
                gripper_min=tcfg.leader_gripper_min,
                gripper_max=tcfg.leader_gripper_max,
            )
            follower = None if args.no_arm else MockSOFollower(max_relative_target=args.max_relative_target)
        else:
            if args.leader_port:
                leader = SO101LeaderArm(args.leader_port, leader_id=args.leader_id, use_degrees=args.use_degrees)
            else:
                print(t("teleop_no_leader_sim"))
                leader = MockSOLeader(
                    dt=1.0 / tcfg.rate_hz,
                    gripper_min=tcfg.leader_gripper_min,
                    gripper_max=tcfg.leader_gripper_max,
                )
            follower = (
                None
                if args.no_arm
                else SO101FollowerArm(
                    args.follower_port,
                    follower_id=args.follower_id,
                    use_degrees=args.use_degrees,
                    has_gripper=args.follower_has_gripper,
                    max_relative_target=args.max_relative_target,
                )
            )

        calibrate = not args.no_calibrate
        leader.connect(calibrate=calibrate)
        if follower is not None:
            follower.connect(calibrate=calibrate)

        result = run_teleop_loop(ctrl, leader, follower, tcfg)
        return 0 if result.ok else 1
    except (ValueError, LinkError) as e:
        print(t("refused", e=e), file=sys.stderr)
        return 2
    finally:
        if follower is not None:
            try:
                follower.disconnect()
            except Exception as e:
                print(f"follower disconnect warning: {e}", file=sys.stderr)
        if leader is not None:
            try:
                leader.disconnect()
            except Exception as e:
                print(f"leader disconnect warning: {e}", file=sys.stderr)
        try:
            ctrl.brake()
        finally:
            ctrl.link.close()


def add_common(p: argparse.ArgumentParser, hidden: bool) -> None:
    """Options valid before and after the subcommand."""
    d = {"default": argparse.SUPPRESS} if hidden else {}
    p.add_argument("--config", type=Path, help="TOML settings for dex1-rs485", **d)
    p.add_argument(
        "--transport",
        choices=["espprog", "box", "mock"],
        help="override [transport] kind: espprog = ESP-Prog + MAX3485, box = Unitree expansion box, mock = no hardware",
        **d,
    )
    p.add_argument(
        "--id",
        "--motor-id",
        dest="id",
        type=int,
        help="Dex1-1 motor id (default 7 = right hand in the vendor setup)",
        **d,
    )
    p.add_argument("--port-b", help="ESP-Prog channel B device, e.g. /dev/ttyUSB1 (default: find it)", **d)
    p.add_argument("--box-port", help="box: serial port of the channel (when supported by dex1-rs485)", **d)
    p.add_argument("--log-dir", help="where JSONL logs go", **d)
    p.add_argument(
        "--lang",
        choices=["auto", "en", "ja"],
        help="language of the messages (default: auto from the locale, or [lang] in the config)",
        **d,
    )


def build_parser() -> argparse.ArgumentParser:
    ap = argparse.ArgumentParser(prog="so101-dex1", description=__doc__)
    ap.add_argument("--version", action="version", version=__version__)
    add_common(ap, hidden=False)
    sub = ap.add_subparsers(dest="command", required=True)

    def add(name: str, fn, help_: str, *, with_no_log: bool = True) -> argparse.ArgumentParser:
        p = sub.add_parser(name, help=help_)
        add_common(p, hidden=True)
        p.set_defaults(fn=fn, log=True)
        if with_no_log:
            p.add_argument("--no-log", dest="log", action="store_false", help="do not write a JSONL log")
        return p

    tp = add("teleop", cmd_teleop, "real-time SO101 leader -> SO101 follower (5 arm joints) + Dex1-1 gripper")
    tp.add_argument("--list-ports", action="store_true", help="list serial ports and ESP-Prog FTDI devices, then exit")
    tp.add_argument("--leader-port", help="serial port for the SO101 leader arm (e.g. /dev/cu.usbmodem...)")
    tp.add_argument("--follower-port", help="serial port for the SO101 follower arm (e.g. /dev/cu.usbmodem...)")
    tp.add_argument("--leader-id", default="so101_leader", help="leader calibration ID (default: so101_leader)")
    tp.add_argument("--follower-id", default="so101", help="follower calibration ID (default: so101)")
    tp.add_argument(
        "--use-degrees",
        action=argparse.BooleanOptionalAction,
        default=True,
        help="use degrees for SO101 arm joints (default: --use-degrees)",
    )
    tp.add_argument("--no-calibrate", action="store_true", help="skip SO101 calibration check on connect")
    tp.add_argument(
        "--max-relative-target",
        type=float,
        default=None,
        help="max relative target step per tick for SO101 follower joints",
    )
    tp.add_argument(
        "--follower-has-gripper",
        action="store_true",
        help="keep motor ID 6 on the follower bus if still wired (still ignored/not commanded)",
    )
    tp.add_argument("--mock-arm", action="store_true", help="use simulated 6-DOF leader and mock 5-joint follower arm")
    tp.add_argument("--no-arm", action="store_true", help="do not connect or drive the SO101 follower arm (gripper-only)")
    tp.add_argument(
        "--skip-preflight",
        action="store_true",
        help="development only: skip the Dex1-1 safety check; never use it on a hand a person is not watching",
    )
    tp.add_argument(
        "--auto-zero",
        action="store_true",
        help="run Dex1-1 auto-zero before starting (when preflight is skipped or on mock)",
    )
    tp.add_argument(
        "--leader-gripper-min",
        type=float,
        default=0.0,
        help="leader gripper.pos value mapped to closed_target_rad (default: 0.0)",
    )
    tp.add_argument(
        "--leader-gripper-max",
        type=float,
        default=100.0,
        help="leader gripper.pos value mapped to open_target_rad (default: 100.0)",
    )
    tp.add_argument("--invert-gripper", action="store_true", help="invert leader gripper direction")
    tp.add_argument("--rate-hz", type=float, default=25.0, help="control loop rate in Hz (default: 25.0)")
    tp.add_argument("--duration", type=float, default=None, help="stop cleanly after N seconds (default: run until Ctrl-C)")
    tp.add_argument(
        "--strength",
        type=float,
        default=100.0,
        help="Dex1-1 position gain strength in %% (10..100, default: 100)",
    )

    add("list-ports", cmd_list_ports, "list serial ports and ESP-Prog FTDI devices (no hardware opened)", with_no_log=False)
    add("probe", cmd_probe, "one Dex1-1 state query; exit 0 if the hand answers")
    return ap


def main(argv: list[str] | None = None) -> None:
    args = build_parser().parse_args(argv)
    if args.command == "list-ports":
        set_language(args.lang or "auto")
        sys.exit(list_available_ports())
    try:
        cfg = load_config(args.config)
        set_language(args.lang or cfg.lang)
        if args.transport:
            cfg = replace(cfg, transport=replace(cfg.transport, kind=args.transport))
        if args.id is not None:
            cfg = replace(cfg, hand=replace(cfg.hand, motor_id=args.id))
        if args.port_b:
            cfg = replace(cfg, transport=replace(cfg.transport, port_b=args.port_b))
        if args.box_port:
            if hasattr(cfg.transport, "port"):
                cfg = replace(cfg, transport=replace(cfg.transport, port=args.box_port))
            else:
                raise ValueError("--box-port requires a version of dex1-rs485 with box transport support")
        if args.log_dir:
            cfg = replace(cfg, log_dir=args.log_dir)
        sys.exit(args.fn(cfg, args))
    except (ValueError, RuntimeError, OSError, LinkError) as e:
        sys.exit(t("error", e=e))
