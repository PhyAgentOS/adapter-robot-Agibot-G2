# `src/` — Forge Agibot G2 Adapter Source

`src/robots_agibot_g2/` implements the Forge 2.x / Dora 1.x robot adapter for the Agibot G2A (`G2_t2v2_crsB` + OmniPicker):

- `config.py`: Authoritative 24-DOF joint specifications (synced with `G2_t2v2_crsB_omnipicker.urdf`), YAML config loader, and `ActuatorSpec` builder.
- `codec.py`: OmniPicker gripper radian validation and `[0..1]` normalized conversion helpers.
- `transport.py`: Pluggable `MockG2Transport`, `TcpJsonBridgeTransport` (py3.12 -> py3.10 GDK bridge), and `DirectGdkTransport`.
- `bridge_server.py`: Standalone Python 3.10+ stdlib TCP NDJSON server that runs inside G2's `gdk` conda environment.
- `driver.py`: `AgibotG2Driver(forge_robot.BaseRobotDriver)` with safety gates, `ActuatorSpec` clipping, sparse commands, per-step delta guard, and `LocomotionCommand` support.
- `main.py`: `typer` CLI and `run_dora_robot_node` entrypoint (`robots-agibot-g2`).
