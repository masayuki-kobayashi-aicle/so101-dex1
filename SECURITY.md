# Security policy

## Reporting a vulnerability

Please report it privately with GitHub's **Report a vulnerability** button on the
[Security tab](https://github.com/masayuki-kobayashi-aicle/so101-dex1/security/advisories/new). Do not open a public
issue or pull request for it.

This tool drives real actuators (an SO101 follower arm and a Unitree Dex1-1 gripper), so a report about a safety problem
counts too. Examples: a way to move the Dex1-1 hand outside configured limits or faster than the per-tick rate limit, to
skip the preflight gate or the brake-on-exit/error guarantee, or to unexpectedly command follower motor ID 6 or
unclamped joint targets.

This is a personal project maintained on a best-effort basis. There is no guaranteed response time and there are no bug
bounties.

## Supported versions

Only the latest release on `main` is supported. The project is a pre-release (0.1.x).

## Scope

- In scope: the code in this repository (`src/so101_dex1/`).
- Out of scope: Unitree and Feetech hardware and firmware, and the third-party / upstream packages `dex1-rs485`,
  `lerobot`, `pyftdi`, and `pyserial`. Report those to their own projects.
