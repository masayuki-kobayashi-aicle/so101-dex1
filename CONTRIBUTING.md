# Contributing

Thanks for your interest in `so101-dex1`. This tool moves a real SO101 follower arm and a real Unitree Dex1-1 gripper,
so the rules below are strict about safety and about reporting what was actually tested.

## Ground rules

- **Safety first.** Do not weaken the Dex1-1 safety limits, gripper rate limiting (`limits.max_speed_rad_s / rate_hz`),
  preflight gate, reply anomaly checks, brake-on-error/exit behaviour, the 5-joint follower bus exclusion of motor ID 6,
  or the macOS CH340 half-duplex individual read/write behaviour without a clear reason. Anything that can move the arm
  or hand needs a description of how it was tested.
- **Say what you tested.** In a pull request, state clearly whether you tested with mock hardware only
  (`--transport mock --mock-arm`) or on real hardware (host OS, SO101 leader/follower power & adapter setup, Dex1-1 hand
  and motor ID). Behaviour that was not tried on real hardware must be marked as unverified in the docs.
- **No hardware dumps or personal data.** Do not commit real-run logs (`*.jsonl`), machine-specific serial numbers
  (e.g., real `/dev/cu.usbmodem...` IDs), calibration JSON files, tokens, network addresses, personal local paths
  (e.g., `/Users/...` or `/home/...`), or photos of your environment.
- **English for code and logs; bilingual UI.** Keep code, comments, `--help` strings, JSONL logs, and exception messages
  in English. Operator-facing bilingual messages live in `src/so101_dex1/i18n.py` (English and Japanese; keep the Japanese
  tone consistently polite). Keep `README.md` and `README.ja.md` in sync when changing user-facing behaviour.
- **Keep `lerobot` lazy-imported.** Core commands (`list-ports`, `probe`, mock teleop, and unit tests) must work without
  importing `lerobot`.

## Setup

Python 3.11 or newer.

```sh
git clone https://github.com/masayuki-kobayashi-aicle/so101-dex1.git
cd so101-dex1
python3 -m venv .venv
source .venv/bin/activate
pip install -e ".[dev]"
pytest                                                     # needs no hardware
so101-dex1 --help
so101-dex1 teleop --transport mock --mock-arm --duration 1 # full loop dry run
```

For real SO101 arms, install with `pip install -e ".[teleop,dev]"` (or install `so101-dex1` with `--no-deps -e .` inside
an existing `lerobot` virtualenv after installing `dex1-rs485[espprog]`).

## Pull requests

- Keep each change small and explain why.
- Commit messages: `<type>: <description>` (`feat`, `fix`, `refactor`, `docs`, `test`, `chore`, `perf`, `ci`).
- CI must pass (tests on Python 3.11 and 3.12, `so101-dex1 --help`, and mock teleop dry run).

## Security

Do not open a public issue for a vulnerability or safety bug. See [SECURITY.md](SECURITY.md).
