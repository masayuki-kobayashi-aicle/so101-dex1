# AGENTS.md

Instructions for agentic AI assistants working on or running `so101-dex1`.

## Repository overview

`so101-dex1` is a standalone Python package for real-time teleoperation of an **SO101 follower arm (5 arm joints, IDs 1–5)**
and a **Unitree Dex1-1 gripper (over RS-485 via `dex1-rs485` / ESP-Prog + MAX3485)** driven by an **SO101 leader arm
(6 joints, IDs 1–6)**.

Key modules:
- `src/so101_dex1/cli.py` — CLI entry point (`so101-dex1 {teleop,list-ports,probe}`).
- `src/so101_dex1/teleop.py` — Control loop (`run_teleop_loop`), gripper mapping (`map_gripper_to_rad`), per-tick rate
  limiter (`step_rate_limit`), SO101 leader/follower adapters (`SO101LeaderArm`, `SO101FollowerArm`), and hardware-free
  mocks (`MockSOLeader`, `MockSOFollower`).
- `src/so101_dex1/i18n.py` — Bilingual (English/Japanese) operator messages synchronized with `dex1_rs485.i18n`.
- `tests/test_cli.py`, `tests/test_teleop.py` — Hardware-free test suite (`pytest`).

## Hard safety rules

1. **Never run real hardware commands without a human operator watching.**
   - Do **not** run `so101-dex1 teleop --transport espprog ...`, pass real `--leader-port` / `--follower-port` devices,
     or pass `--skip-preflight` on real hardware unless a human operator is physically present, watching both the SO101
     arms and the Dex1-1 hand, and explicitly asks you to run it.
   - `so101-dex1 list-ports` is read-only (does not open serial ports or move hardware) and is safe to run anytime.
   - All mock commands (`--transport mock --mock-arm`) are hardware-free and safe to run anytime.
2. **Never weaken safety invariants.**
   - Keep `dex1-rs485` preflight enabled by default for `--transport espprog`.
   - Keep Dex1-1 gripper command rate limiting (`limits.max_speed_rad_s / rate_hz`), `check_reply()`, `max_missed_replies`,
     and `ctrl.brake()` in `finally` blocks intact.
   - Keep follower motor ID 6 (`gripper`) excluded by default (`has_gripper=False`) and never command `gripper` in
     `SO101FollowerArm.send_action()`.
   - Keep individual `read`/`write` calls with serial input-buffer resets (`ser.reset_input_buffer()`) instead of
     `sync_read`/`sync_write` so macOS CH340/CH343 half-duplex adapters work reliably.
   - Keep `lerobot` lazily imported inside `_import_lerobot_core()` so `list-ports`, `probe`, mock teleop, and tests run
     without `lerobot` installed.
3. **Never commit sensitive or machine-specific files.**
   - Never commit `*.jsonl` hardware logs, calibration JSON files, tokens, personal local paths (e.g. `/Users/<name>/...`),
     or real serial numbers (e.g. actual `/dev/cu.usbmodem...` IDs). Use placeholders like `/dev/cu.usbmodemLEADER` and
     `/dev/cu.usbmodemFOLLOWER` in docs and examples.

## Zero-hardware verification (step-by-step)

Run these commands after any edit to verify everything works without hardware attached:

### 1. Run unit tests

```sh
pytest
```

Expected output (all tests pass, exit code `0`):

```text
tests/test_cli.py ...............
tests/test_teleop.py .......................
38 passed in < 3s
```

### 2. Verify CLI help and supported options

```sh
so101-dex1 --help
```

Expected output (exit code `0`):
- Usage lists `{teleop,list-ports,probe}`.
- `--transport` lists `{espprog,mock}` only (no unsupported transports or nonexistent flags).

### 3. Verify read-only port listing

```sh
so101-dex1 list-ports
```

Expected output (exit code `0`):

```text
Serial ports:
  ...
ESP-Prog / FTDI USB devices:
  ...
```

### 4. Verify mock Dex1-1 probe

```sh
so101-dex1 probe --transport mock --id 7 --no-log
```

Expected output (exit code `0`):

```text
id=7 OK  q=-0.007 rad  temp 30/30 C  24.0 V  MError 0x0  crc A
```

### 5. Verify mock end-to-end teleoperation

```sh
so101-dex1 teleop --transport mock --mock-arm --duration 1 --no-log
```

Expected output (exit code `0`):

```text
teleop running (25 Hz, strength 100%, arm=MockSOFollower; Ctrl-C to stop)
  tick=25  leader_grip= 99.6  cmd=1.493 rad  q=1.353 rad  temp=30/30 C  24.0 V
teleop stopped after 25 ticks (braked)
```

## Coding & documentation conventions

- Code, comments, `--help`, JSONL logs, and error strings stay in English.
- Operator-facing Japanese strings in `src/so101_dex1/i18n.py` must use a consistent polite tone (`です・ます`調).
- Keep `README.md` (English) and `README.ja.md` (Japanese) aligned when changing CLI options or behaviour.
- Use `<type>: <description>` commit messages (`feat`, `fix`, `refactor`, `docs`, `test`, `chore`, `perf`, `ci`).
