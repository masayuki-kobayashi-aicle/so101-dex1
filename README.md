[English](README.md) | [日本語](README.ja.md)

# so101-dex1

[![CI](https://github.com/masayuki-kobayashi-aicle/so101-dex1/actions/workflows/ci.yml/badge.svg)](https://github.com/masayuki-kobayashi-aicle/so101-dex1/actions/workflows/ci.yml)

Real-time teleoperation package: an **SO101 leader arm** (6 joints, IDs 1–6) driving an **SO101 follower arm** (5 arm
joints, IDs 1–5) and a **Unitree Dex1-1 gripper** over 6 Mbaud RS-485 via
[`dex1-console`](https://github.com/masayuki-kobayashi-aicle/dex1-console) (ESP-Prog FT2232H + MAX3485).

## Safety & Disclaimer

> **Not affiliated with Unitree Robotics.** Driving a Unitree Dex1-1 hand over RS-485 without Unitree's official
> expansion box is an unofficial method and may void its warranty. Use at your own risk.

Before powering or moving real hardware, read these rules carefully:

- **24 V Dex1-1 hand power:** The Unitree Dex1-1 is a powerful 24 V actuator. Keep hands and objects clear of the
  fingers, stay within reach of the power switch, and watch the hand during preflight and teleoperation. Read
  `dex1-console`'s [wiring guide](https://github.com/masayuki-kobayashi-aicle/dex1-console/blob/main/docs/wiring.md)
  and [safety guide](https://github.com/masayuki-kobayashi-aicle/dex1-console/blob/main/docs/safety.md) before the first
  move.
- **5 V Leader vs 12 V Follower power adapters:** SO101 leader arms typically use **5 V** Feetech STS3215 servos, while
  follower arms use **12 V** servos. **Never swap the 5 V and 12 V power adapters.** Plugging 12 V into a 5 V leader bus
  can permanently damage the servos; plugging 5 V into a 12 V follower bus causes brownouts and erratic behaviour.
- **Emergency stop:** Pressing `Ctrl-C` (or sending `SIGTERM`) stops the teleop loop, disables follower torque on
  disconnect, and immediately sends a `BRAKE` frame to the Dex1-1 hand. Any Dex1-1 anomaly (`MError`, over-temperature,
  tracking error, or 3 consecutive missed replies) also aborts and brakes automatically.

## Features

- **5-joint follower bus by default:** Excludes Feetech motor ID 6 (`gripper`) so replacing the stock SO101 gripper with
  a Dex1-1 hand works cleanly without bus errors, while filtering existing 6-joint calibration files automatically (pass
  `--follower-has-gripper` if ID 6 is still wired; it is never commanded).
- **macOS CH340/CH343 half-duplex safe:** Uses individual `read`/`write` calls with serial input-buffer resets (never
  `sync_read`/`sync_write`).
- **5 V SO101 leader resilience:** Retries each leader motor read up to 3 times (`2 ms` backoff) and tolerates up to 5
  consecutive tick read errors by holding the last valid pose before aborting and braking.
- **Dex1-1 safety:** Runs `dex1-rs485` interactive preflight on real hardware, rate-limits gripper commands to
  `limits.max_speed_rad_s / rate_hz` per tick, checks every reply (`MError`, temperature, tracking error, missed
  replies), logs JSONL telemetry, and always brakes on exit, `Ctrl-C`, `SIGTERM`, or anomaly.
- **Lazy `lerobot` import:** `list-ports`, `probe`, mock teleop, and all unit tests work without `lerobot` installed.
- **Bilingual CLI:** Switch operator messages and preflight prompts between English and Japanese with `--lang en|ja`.

## Quickstart

### 1. Clone & Install

Python 3.11+ is required.

```sh
git clone https://github.com/masayuki-kobayashi-aicle/so101-dex1.git
cd so101-dex1
python3 -m venv .venv
source .venv/bin/activate
pip install -e ".[teleop,dev]"
```

**Already using an existing `lerobot` virtualenv?** Activate your `lerobot` environment and install `dex1-rs485` and
`so101-dex1` without overwriting your `lerobot` dependencies:

```sh
pip install "dex1-rs485[espprog] @ git+https://github.com/masayuki-kobayashi-aicle/dex1-console.git"
pip install --no-deps -e .
```

**Platform notes:**
- **macOS:** Install `libusb` for the ESP-Prog FT2232H adapter: `brew install libusb`. macOS CH340/CH343 half-duplex
  serial buses are handled automatically via individual `read`/`write` + buffer resets (no `lerobot` patch needed).
- **Linux:** Add udev rules (or run with appropriate USB permissions) for the FTDI ESP-Prog (`0403:6010`) and
  CH340/CH343 serial devices (`/dev/ttyACM*` / `/dev/ttyUSB*`).

### 2. Hardware-Free Verification

Run these three commands with **no hardware connected** to confirm installation and CLI health:

```sh
pytest
```

Expected output (exit code `0`):

```text
38 passed in 2.5s
```

```sh
so101-dex1 list-ports
```

Expected output (exit code `0`, exact ports depend on your machine):

```text
Serial ports:
  (none)
ESP-Prog / FTDI USB devices:
  (none)
```

```sh
so101-dex1 teleop --transport mock --mock-arm --duration 2
```

Expected output (exit code `0`):

```text
log: ~/.local/share/dex1-rs485/logs/teleop-YYYYMMDD-HHMMSS.jsonl
teleop running (25 Hz, strength 100%, arm=MockSOFollower; Ctrl-C to stop)
  tick=25  leader_grip= 99.6  cmd=1.493 rad  q=1.353 rad  temp=30/30 C  24.0 V
  tick=50  leader_grip=  0.4  cmd=1.673 rad  q=1.807 rad  temp=30/30 C  24.0 V
teleop stopped after 50 ticks (braked)
```

### 3. Real Hardware Step-by-Step

#### Hardware Overview

| Device | Example Port / ID | Notes |
| --- | --- | --- |
| SO101 Leader (5 V) | `/dev/cu.usbmodemLEADER` (Linux: `/dev/ttyACM0`) | CH340/CH343 USB-Serial; **6 servos (IDs 1–6)**: 5 arm joints + gripper trigger |
| SO101 Follower (12 V) | `/dev/cu.usbmodemFOLLOWER` (Linux: `/dev/ttyACM1`) | CH340/CH343 USB-Serial; **5 servos (IDs 1–5)**: arm joints only |
| Unitree Dex1-1 (24 V) | Motor ID `7` (right hand default) | ESP-Prog (FT2232H, `0403:6010`) + MAX3485 at 6 Mbaud |

#### Step 3.1: Identify Leader vs Follower Ports

Run `so101-dex1 list-ports` (read-only; opens no devices):

```sh
so101-dex1 list-ports
```

Both SO101 controllers appear as `[SO101 / CH340/CH343 USB-Serial]`, and the ESP-Prog appears as
`0403:6010 [ESP-Prog FT2232H]`.

To tell which port is the **Leader (6 servos, IDs 1–6)** and which is the **Follower (5 servos, IDs 1–5)**:
1. Unplug both SO101 USB cables and run `so101-dex1 list-ports`.
2. Plug in **only the Leader arm** (6 servos, IDs 1–6, 5 V supply) and run `so101-dex1 list-ports` — note the newly
   appeared port as your `--leader-port` (shown below as `/dev/cu.usbmodemLEADER`).
3. Plug in **the Follower arm** (5 servos, IDs 1–5, 12 V supply) and run `so101-dex1 list-ports` — note the newly
   appeared port as your `--follower-port` (shown below as `/dev/cu.usbmodemFOLLOWER`).

#### Step 3.2: Probe the Dex1-1 Hand (Read-Only)

Verify RS-485 communication without moving the gripper:

```sh
so101-dex1 probe --id 7
```

Expected output (exit code `0`):

```text
id=7 OK  q=0.002 rad  temp 30/30 C  24.0 V  MError 0x0  crc A
```

If this fails, check the 24 V supply and MAX3485 wiring in
[`dex1-console/docs/wiring.md`](https://github.com/masayuki-kobayashi-aicle/dex1-console/blob/main/docs/wiring.md).

#### Step 3.3: Check Calibration Alignment Before Teleop

> **Calibration alignment warning:** Before starting teleoperation, verify that your SO101 leader (`--leader-id`,
> default `so101_leader`) and follower (`--follower-id`, default `so101`) calibrations define the **same physical
> 0-degree / neutral pose** and use the same angle mode (`--use-degrees` is enabled by default). If the leader and
> follower 0-degree poses do not match, the follower will immediately try to jump to a different angle on start.
>
> Always place the leader and follower in a similar starting pose and pass `--max-relative-target 10` on your first
> run so each follower joint moves by at most 10 degrees per tick.

#### Step 3.4: Start Real-Time Teleoperation

```sh
so101-dex1 teleop \
  --transport espprog \
  --id 7 \
  --leader-port /dev/cu.usbmodemLEADER \
  --follower-port /dev/cu.usbmodemFOLLOWER \
  --max-relative-target 10 \
  --rate-hz 25 \
  --strength 100
```

On `--transport espprog`, `so101-dex1` runs the interactive `dex1-rs485` preflight first (confirming link, state, visual
closed-finger calibration check, and a small test move) before connecting the SO101 arms and starting the 25 Hz loop.
Press `Ctrl-C` at any time to stop and brake.

## Common Options

- `--max-relative-target 10`: Clamp each follower joint step per tick (in degrees with default `--use-degrees`).
  Recommended for first runs and calibration checks.
- `--no-calibrate`: Skip the SO101 calibration prompt on connect when both arms are already calibrated.
- `--invert-gripper`: Invert the leader gripper trigger mapping to Dex1-1 open/close.
- `--leader-gripper-min 0 --leader-gripper-max 100`: Adjust the leader `gripper.pos` input range mapped to Dex1-1
  closed/open targets.
- `--no-arm`: Drive only the Dex1-1 gripper without connecting the follower arm (pass `--leader-port` to use the real
  leader gripper trigger, or omit it to use simulated leader gripper input).
- `--follower-has-gripper`: Keep motor ID 6 on the follower bus if a stock gripper servo is still physically wired
  (motor ID 6 is still ignored and never commanded).
- `--lang ja` (or `SO101_DEX1_LANG=ja` / `DEX1_LANG=ja`): Switch operator messages and preflight prompts between
  English and Japanese (`auto` follows your locale). `--help` text and JSONL logs always stay in English.
- `--no-log` / `--log-dir PATH`: Disable or redirect JSONL telemetry logs (default directory:
  `~/.local/share/dex1-rs485/logs`).

## For AI Agents

See [AGENTS.md](AGENTS.md) for safety rules, zero-hardware verification commands with expected outputs, and repository
conventions.

## Contributing & Security

- Contributions are welcome — please read [CONTRIBUTING.md](CONTRIBUTING.md) first (especially hardware testing
  disclosure and safety rules).
- To report a security or safety vulnerability privately, see [SECURITY.md](SECURITY.md).

## License

Apache-2.0 ([LICENSE](LICENSE)).
