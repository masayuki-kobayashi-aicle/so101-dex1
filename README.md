# so101-dex1

Real-time teleoperation package: **SO101 leader arm** driving an **SO101 follower arm (5 arm joints, IDs 1–5)** plus a **Unitree Dex1-1 gripper** over RS-485 via [`dex1-console`](https://github.com/masayuki-kobayashi-aicle/dex1-console).

## Features

- **5-joint follower bus by default**: excludes Feetech motor ID 6 (`gripper`) so replacing the stock SO101 gripper with a Dex1-1 hand works cleanly without bus errors, while filtering existing 6-joint calibration files automatically (pass `--follower-has-gripper` if ID 6 is still wired).
- **macOS CH340/CH343 half-duplex safe**: uses individual `read`/`write` calls with serial input-buffer resets (never `sync_read`/`sync_write`).
- **5V SO101 leader resilience**: retries each leader motor read up to 3 times (`2 ms` backoff) and tolerates up to 5 consecutive tick read errors by holding the last valid pose before aborting and braking.
- **Dex1-1 safety**: runs `dex1-rs485` preflight on real hardware, rate-limits gripper commands to `limits.max_speed_rad_s / rate_hz` per tick, checks every reply (`MError`, temperature, tracking error, missed replies), logs JSONL, and always brakes on exit, `Ctrl-C`, `SIGTERM`, or anomaly.
- **Lazy `lerobot` import**: mock testing, port listing, and `probe` work without importing `lerobot`.

## Installation

Python 3.11+ is required. For real SO101 arms, install inside your `lerobot` virtualenv:

```sh
# Editable install inside an existing lerobot virtualenv
/Users/koba/lerobot/.venv/bin/pip install --no-deps -e .

# Or standalone install with dependencies
pip install -e ".[teleop,dev]"
```

On macOS, `libusb` is required for the ESP-Prog FT2232H adapter (`brew install libusb`).

## Mac Hardware Notes

Verified macOS setup:

| Device | Port / ID | Notes |
| --- | --- | --- |
| SO101 Leader (5V) | `/dev/cu.usbmodem5B7B0144521` | CH340/CH343 USB-Serial; 6 joints (arm + gripper trigger) |
| SO101 Follower | `/dev/cu.usbmodem5B7B0147721` | CH340/CH343 USB-Serial; 5 arm joints (IDs 1–5) |
| Unitree Dex1-1 | Motor ID `7` | ESP-Prog (FT2232H, `0403:6010`) + MAX3485 at 6 Mbaud |

## Commands

### 1. List serial ports & ESP-Prog devices (read-only)

```sh
so101-dex1 list-ports
```

### 2. Probe the Dex1-1 hand (read-only)

```sh
so101-dex1 probe --id 7
```

### 3. Dry run without hardware (mock hand + mock arms)

```sh
so101-dex1 teleop --transport mock --mock-arm --duration 2
```

### 4. Real hardware teleoperation (Mac)

```sh
so101-dex1 teleop \
  --transport espprog \
  --id 7 \
  --leader-port /dev/cu.usbmodem5B7B0144521 \
  --follower-port /dev/cu.usbmodem5B7B0147721 \
  --rate-hz 25 \
  --strength 100
```

Useful options:

- `--no-calibrate`: skip SO101 calibration prompt on connect (when already calibrated).
- `--max-relative-target 10`: clamp follower joint step per tick (in degrees with default `--use-degrees`).
- `--invert-gripper`: invert leader gripper mapping to Dex1-1 open/close.
- `--leader-gripper-min 0 --leader-gripper-max 100`: adjust leader gripper input range.
- `--no-arm`: drive only the Dex1-1 gripper (with `--leader-port` for real leader trigger, or simulated without it).
- `--lang ja`: Japanese operator messages (default `auto` follows locale).
- `--no-log` / `--log-dir PATH`: disable or redirect JSONL telemetry logs.

## Development

```sh
pytest
```
