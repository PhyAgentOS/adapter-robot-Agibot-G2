#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0

"""Agibot G2 Forge 2.x Dora node CLI and diagnostics entrypoint."""

from __future__ import annotations

import json
import math
import signal
import sys
import time
from importlib.metadata import PackageNotFoundError
from importlib.metadata import version as distribution_version
from pathlib import Path

if __package__ in {None, ""}:
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
    __package__ = "robots_agibot_g2"

import typer

from robots_agibot_g2.config import load_config

app = typer.Typer(
    name="robots-agibot-g2",
    help="Agibot G2 (G2_t2v2_crsB + OmniPicker) Forge Dora node and tools.",
    no_args_is_help=False,
)


def _package_version() -> str:
    try:
        return distribution_version("robots-agibot-g2")
    except PackageNotFoundError:
        return "2.0.0-dev"


def _version_callback(value: bool) -> None:
    if value:
        typer.echo(f"robots-agibot-g2 {_package_version()}")
        raise typer.Exit()


def _install_shutdown_handlers(driver: object) -> None:
    def _handle(signum: int, _frame: object) -> None:
        print(f"\n[robots-agibot-g2] received signal {signum}; disconnecting.", flush=True)
        disconnect = getattr(driver, "disconnect", None)
        if callable(disconnect):
            disconnect()
        raise SystemExit(0)

    signal.signal(signal.SIGINT, _handle)
    signal.signal(signal.SIGTERM, _handle)


def _run_node(config_path: str | None) -> int:
    from forge_robot import run_dora_robot_node

    from robots_agibot_g2.driver import AgibotG2Driver

    config = load_config(config_path=config_path)
    driver = AgibotG2Driver(config=config, auto_connect=True)
    _install_shutdown_handlers(driver)
    print(
        f"[robots-agibot-g2] ready | backend={config.backend} "
        f"joints={len(driver.joint_order)} output_enabled={config.output_enabled} "
        f"chassis_output_enabled={config.chassis_output_enabled}",
        flush=True,
    )
    try:
        return int(
            run_dora_robot_node(
                driver,
                joint_order=driver.joint_order,
                is_follower=bool(config.is_follower),
                debug=bool(config.debug),
            )
            or 0
        )
    finally:
        driver.disconnect()


@app.callback(invoke_without_command=True)
def _main(
    ctx: typer.Context,
    config: str | None = typer.Option(
        None, "--config", "-c", help="YAML configuration file path"
    ),
    version: bool = typer.Option(
        False,
        "--version",
        callback=_version_callback,
        is_eager=True,
        help="Show package version and exit",
    ),
) -> None:
    """Default (no subcommand): run the Agibot G2 Forge Dora node."""
    if ctx.invoked_subcommand is not None:
        return
    raise typer.Exit(_run_node(config_path=config))


@app.command()
def run(
    config: str | None = typer.Option(
        None, "--config", "-c", help="YAML configuration file path"
    ),
) -> None:
    """Run the Agibot G2 Forge Dora robot node."""
    raise typer.Exit(_run_node(config_path=config))


@app.command("check-config")
def check_config(
    config: str | None = typer.Option(
        None, "--config", "-c", help="YAML configuration file path"
    ),
) -> None:
    """Validate YAML configuration and display active joint order summary."""
    cfg = load_config(config_path=config)
    summary = {
        "backend": cfg.backend,
        "bridge": f"{cfg.bridge_host}:{cfg.bridge_port}" if cfg.backend == "bridge" else None,
        "output_enabled": cfg.output_enabled,
        "chassis_output_enabled": cfg.chassis_output_enabled,
        "enable_low_latency": cfg.enable_low_latency,
        "safety_profile": cfg.safety_profile,
        "enforce_coupled_bounds": cfg.enforce_coupled_bounds,
        "max_torso_pitch_rad": cfg.max_torso_pitch_rad,
        "soft_limits_overrides": cfg.soft_limits_dict,
        "control_mode": cfg.control_mode,
        "max_step_rad": cfg.max_step_rad,
        "step_guard_mode": cfg.step_guard_mode,
        "enabled_groups": list(cfg.enabled_groups),
        "joint_count": len(cfg.joint_order),
        "joint_order": cfg.joint_order,
    }
    typer.echo(json.dumps(summary, indent=2, ensure_ascii=False))


@app.command("print-state")
def print_state(
    config: str | None = typer.Option(
        None, "--config", "-c", help="YAML configuration file path"
    ),
    seconds: float = typer.Option(2.0, "--seconds", min=0.1, help="Sampling duration (s)"),
    hz: float = typer.Option(5.0, "--hz", min=0.5, help="Print frequency (Hz)"),
) -> None:
    """Connect in read-only mode, print joint positions in degrees, then exit."""
    from dataclasses import replace

    from robots_agibot_g2.driver import AgibotG2Driver

    cfg = replace(
        load_config(config_path=config),
        output_enabled=False,
        chassis_output_enabled=False,
    )
    driver = AgibotG2Driver(config=cfg, auto_connect=True)
    _install_shutdown_handlers(driver)
    period = 1.0 / hz
    try:
        deadline = time.monotonic() + seconds
        while True:
            state = driver.get_state()
            parts = [
                f"{name}={math.degrees(pos):+.2f}deg"
                for name, pos in zip(state.name, state.position, strict=True)
            ]
            typer.echo(" | ".join(parts))
            if time.monotonic() >= deadline:
                break
            time.sleep(period)
    finally:
        driver.disconnect()


@app.command("status")
def status(
    config: str | None = typer.Option(
        None, "--config", "-c", help="YAML configuration file path"
    ),
) -> None:
    """Connect and print G2 whole-body health status and safety gate verdict."""
    from dataclasses import replace

    from robots_agibot_g2.driver import AgibotG2Driver

    cfg = replace(
        load_config(config_path=config),
        output_enabled=False,
        chassis_output_enabled=False,
    )
    driver = AgibotG2Driver(config=cfg, auto_connect=True)
    try:
        hs = driver.get_health_status()
        typer.echo(
            json.dumps(
                {
                    "ok": hs.ok,
                    "issues": hs.issues,
                    "left_end_model": hs.left_end_model,
                    "right_end_model": hs.right_end_model,
                    "mc_mode": hs.mc_mode,
                    "mc_error_code": hs.mc_error_code,
                    "mc_error_msg": hs.mc_error_msg,
                    "collision_pairs": hs.collision_pairs,
                },
                indent=2,
                ensure_ascii=False,
            )
        )
    finally:
        driver.disconnect()


def main() -> None:
    app()


if __name__ == "__main__":
    main()
