#!/usr/bin/env python3
"""Build cuRobo robot config (YAML + XRDF) for Fairino FR5_v6.

Run inside the ps_vla conda env:

  conda activate ps_vla
  python fairino_isaac_curobo/scripts/build_fr5v6_curobo_config.py

Optional flags mirror cuRobo's RobotBuilder (sphere density, metrics, etc.).
"""
from __future__ import annotations

import argparse
from pathlib import Path

from curobo.robot_builder import RobotBuilder

PKG_ROOT = Path(__file__).resolve().parents[1]
DEFAULT_URDF = PKG_ROOT / "assets" / "fairino5_v6" / "fairino5_v6.urdf"
DEFAULT_ASSET = PKG_ROOT / "assets" / "fairino5_v6"
DEFAULT_OUT = PKG_ROOT / "config" / "fairino5_v6.yml"


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--urdf", type=Path, default=DEFAULT_URDF)
    parser.add_argument(
        "--asset-path",
        type=Path,
        default=DEFAULT_ASSET,
        help="Directory that contains meshes/ referenced by the URDF",
    )
    parser.add_argument("--output", type=Path, default=DEFAULT_OUT)
    parser.add_argument("--tool-frames", nargs="+", default=["wrist3_link"])
    parser.add_argument("--sphere-density", type=float, default=1.0)
    parser.add_argument("--coverage-weight", type=float, default=1000.0)
    parser.add_argument("--protrusion-weight", type=float, default=10.0)
    parser.add_argument("--compute-metrics", action="store_true")
    parser.add_argument("--num-collision-samples", type=int, default=1000)
    parser.add_argument("--export-xrdf", action="store_true", default=True)
    parser.add_argument("--clip-base", action="store_true", default=True)
    args = parser.parse_args()

    if not args.urdf.is_file():
        raise SystemExit(f"URDF not found: {args.urdf}")

    args.output.parent.mkdir(parents=True, exist_ok=True)

    print(f"Building robot model from URDF: {args.urdf}")
    print(f"Asset path: {args.asset_path}")

    builder = RobotBuilder(
        urdf_path=str(args.urdf),
        asset_path=str(args.asset_path),
        tool_frames=args.tool_frames,
    )
    print(f"Found {len(builder.tool_frames)} tool frames: {builder.tool_frames}")

    clip_links = {"base_link": ("z", 0.0)} if args.clip_base else None

    print("\nFitting collision spheres...")
    builder.fit_collision_spheres(
        sphere_density=args.sphere_density,
        coverage_weight=args.coverage_weight,
        protrusion_weight=args.protrusion_weight,
        compute_metrics=args.compute_metrics,
        clip_links=clip_links,
    )
    print(
        f"Fitted {builder.num_spheres} spheres across "
        f"{len(builder.collision_link_names)} links"
    )

    print("\nComputing collision matrix...")
    builder.compute_collision_matrix(num_samples=args.num_collision_samples)

    config = builder.build()
    builder.save(config, str(args.output))

    # MotionPlannerCfg expects a top-level robot_cfg: key (RobotBuilder may omit it).
    try:
        import yaml

        data = yaml.safe_load(args.output.read_text(encoding="utf-8"))
        if isinstance(data, dict):
            if "robot_cfg" not in data and "kinematics" in data:
                data = {"robot_cfg": data}
            kin = data.get("robot_cfg", {}).get("kinematics", {})
            for key in ("asset_root_path", "urdf_path"):
                value = kin.get(key)
                if value:
                    resolved = Path(value)
                    if resolved.is_absolute():
                        try:
                            kin[key] = str(resolved.relative_to(PKG_ROOT))
                        except ValueError:
                            pass
            args.output.write_text(
                yaml.dump(data, default_flow_style=False, sort_keys=False),
                encoding="utf-8",
            )
            print("Normalized YAML paths for repository portability")
    except Exception as exc:  # noqa: BLE001
        print(f"Warning: could not post-process YAML: {exc}")

    print(f"Saved YAML: {args.output}")

    if args.export_xrdf:
        xrdf_path = args.output.with_suffix(".xrdf")
        builder.save_xrdf(config, str(xrdf_path))
        print(f"Saved XRDF: {xrdf_path}")

    print("✓ Robot model created successfully!")


if __name__ == "__main__":
    main()
