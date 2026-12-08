# Third-Party Notices

## Hardware SDK & Proprietary Assets (Not Bundled)

- **Agibot GDK (`agibot_gdk 3.2.3`)**: Pre-installed onboard the Agibot G2 robot under `/home/agi/app/gdk/` (Python 3.10 aarch64 native extension). Governed by Agibot's vendor license; not redistributed in this repository.
- **Genie Robot Description URDF & Meshes (`G2_t2v2_crsB_omnipicker.urdf` + STL meshes)**: Located onboard at `/home/agi/app/share/genie_robot_description/`. Use `scripts/sync_urdf_from_g2.sh` to import locally for simulation and asset conversion subject to Agibot's terms.

## Open-Source Dependencies

- `forge-common`, `forge-msgs`, `forge-robot`: Apache-2.0
- `dora-rs`: Apache-2.0
- `typer`: MIT
- `PyYAML`: MIT
