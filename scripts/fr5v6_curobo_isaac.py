#!/usr/bin/env python3
"""Isaac Sim launch: Fairino FR5_v6 + cuRobo MotionPlanner follow-target demo.

Run (GUI):
  conda activate ps_vla
  export OMNI_KIT_ACCEPT_EULA=YES
  python fairino_isaac_curobo/scripts/fr5v6_curobo_isaac.py

Drag the red target cube in the viewport; when it moves far enough the arm
replans with cuRobo and executes the trajectory.
"""
from __future__ import annotations

import argparse
import tempfile
from pathlib import Path

# --------------------------------------------------------------------------- args / app
parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument("--headless", action="store_true")
parser.add_argument("--test", action="store_true", help="Run a few frames then exit")
parser.add_argument(
    "--usd",
    default=None,
    help="Optional USD path override (defaults to packaged fairino5_v6.usda)",
)
parser.add_argument(
    "--robot-yml",
    default=None,
    help="Optional cuRobo YAML override",
)
parser.add_argument("--replan-threshold", type=float, default=0.03)
args, _ = parser.parse_known_args()

from isaacsim import SimulationApp  # noqa: E402

simulation_app = SimulationApp({"headless": args.headless})

# --------------------------------------------------------------------------- imports after app
import numpy as np  # noqa: E402
import torch  # noqa: E402
import isaacsim.core.experimental.utils.app as app_utils  # noqa: E402
import isaacsim.core.experimental.utils.stage as stage_utils  # noqa: E402
from isaacsim.core.experimental.objects import Cube, DomeLight  # noqa: E402
from isaacsim.core.experimental.prims import Articulation  # noqa: E402
from isaacsim.core.experimental.utils import transform as transform_utils  # noqa: E402
from isaacsim.core.rendering_manager import ViewportManager  # noqa: E402
from isaacsim.core.simulation_manager import SimulationManager  # noqa: E402
from curobo.motion_planner import MotionPlanner, MotionPlannerCfg  # noqa: E402
from curobo.types import GoalToolPose, JointState  # noqa: E402

PKG_ROOT = Path(__file__).resolve().parents[1]
DEFAULT_USD = (
    PKG_ROOT / "assets" / "fairino5_v6" / "usd" / "fairino5_v6" / "fairino5_v6.usda"
)
DEFAULT_YML = PKG_ROOT / "config" / "fairino5_v6.yml"

ROBOT_PRIM_PATH = "/World/fr5v6"
TARGET_PRIM_PATH = "/World/target"
PHYSICS_DT = 1.0 / 60.0
EE_ABOVE_CUBE_OFFSET = 0.15
JOINT_NAMES = ["j1", "j2", "j3", "j4", "j5", "j6"]
# URDF import left drives with zero gains → arm collapses under gravity.
DEFAULT_STIFFNESS = np.array([4000, 4000, 4000, 2000, 2000, 2000], dtype=np.float32)
DEFAULT_DAMPING = np.array([200, 200, 200, 100, 100, 100], dtype=np.float32)
# Stable "ready" pose (radians) used until the first plan executes.
HOLD_POSE = np.array([0.0, -0.785, 1.57, -0.785, 1.57, 0.0], dtype=np.float32)


def _as_numpy(x) -> np.ndarray:
    if hasattr(x, "detach"):
        return np.asarray(x.detach().cpu().numpy(), dtype=np.float32)
    if hasattr(x, "numpy"):
        try:
            return np.asarray(x.numpy(), dtype=np.float32)
        except TypeError:
            # Warp / CUDA-backed arrays sometimes need cpu() first.
            if hasattr(x, "cpu"):
                return np.asarray(x.cpu().numpy(), dtype=np.float32)
            raise
    return np.asarray(x, dtype=np.float32)


def _dof_indices(robot: Articulation) -> np.ndarray:
    names = list(robot.dof_names)
    indices = []
    for name in JOINT_NAMES:
        if name in names:
            indices.append(names.index(name))
            continue
        matches = [n for n in names if n.endswith(name) or name in n]
        if not matches:
            raise RuntimeError(f"Joint {name} not found in articulation DOFs: {names}")
        indices.append(names.index(matches[0]))
    return np.asarray(indices, dtype=np.int32)


def _configure_joint_drives(robot: Articulation) -> None:
    """Enable position PD so set_dof_position_targets actually holds against gravity."""
    dof_indices = _dof_indices(robot)
    robot.set_dof_gains(
        stiffnesses=DEFAULT_STIFFNESS,
        dampings=DEFAULT_DAMPING,
        dof_indices=dof_indices,
    )
    print(
        f"Set joint PD gains: stiffness={DEFAULT_STIFFNESS.tolist()} "
        f"damping={DEFAULT_DAMPING.tolist()}"
    )


def _read_joint_positions(robot: Articulation) -> np.ndarray:
    pos = _as_numpy(robot.get_dof_positions()).reshape(-1)
    return pos[_dof_indices(robot)].astype(np.float32)


def _set_joint_positions(robot: Articulation, q: np.ndarray, *, teleport: bool = False) -> None:
    dof_indices = _dof_indices(robot)
    values = np.asarray(q, dtype=np.float32).reshape(-1)
    if teleport:
        # Instantly snap measured state + target (startup hold / reset).
        robot.set_dof_positions(positions=values, dof_indices=dof_indices)
        robot.set_dof_velocities(
            velocities=np.zeros_like(values),
            dof_indices=dof_indices,
        )
    robot.set_dof_position_targets(positions=values, dof_indices=dof_indices)


def _plan_to_target(planner: MotionPlanner, q_np: np.ndarray, target_pos, target_quat_wxyz) -> np.ndarray | None:
    q = JointState.from_position(
        torch.tensor(q_np, device="cuda", dtype=torch.float32).view(1, -1),
        joint_names=list(planner.joint_names),
    )
    goal_position = np.asarray(target_pos, dtype=np.float32).copy()
    goal_position[2] += EE_ABOVE_CUBE_OFFSET
    pos = torch.tensor(goal_position, device="cuda", dtype=torch.float32).view(1, 1, 1, 1, 3)
    quat = torch.tensor(target_quat_wxyz, device="cuda", dtype=torch.float32).view(1, 1, 1, 1, 4)
    goal = GoalToolPose(tool_frames=list(planner.tool_frames), position=pos, quaternion=quat)
    result = planner.plan_pose(goal, q)
    if result is None or not bool(result.success.any()):
        return None
    traj = result.get_interpolated_plan()
    # shape [B, G, T, DOF] -> [T, DOF]
    return traj.position.squeeze().detach().cpu().numpy().astype(np.float32)


def _runtime_yml(yml_path: Path) -> Path:
    """Resolve package-relative YAML paths without storing absolute paths in the repo."""
    import yaml

    data = yaml.safe_load(yml_path.read_text(encoding="utf-8"))
    kin = data["robot_cfg"]["kinematics"]
    for key in ("asset_root_path", "urdf_path"):
        value = kin.get(key)
        if value:
            path = Path(value)
            if not path.is_absolute():
                kin[key] = str((PKG_ROOT / path).resolve())
    tmp = tempfile.NamedTemporaryFile(mode="w", suffix=".yml", delete=False)
    with tmp:
        yaml.safe_dump(data, tmp, default_flow_style=False, sort_keys=False)
    return Path(tmp.name)


def main() -> None:
    usd_path = Path(args.usd) if args.usd else DEFAULT_USD
    yml_path = Path(args.robot_yml) if args.robot_yml else DEFAULT_YML
    if not usd_path.is_file():
        raise FileNotFoundError(
            f"USD not found: {usd_path}\n"
            "Import first with isaacsim URDF importer, or check assets/fairino5_v6/usd/"
        )
    if not yml_path.is_file():
        raise FileNotFoundError(
            f"cuRobo YAML not found: {yml_path}\n"
            "Run: python fairino_isaac_curobo/scripts/build_fr5v6_curobo_config.py"
        )

    # Use Isaac's built-in room template (blue gridroom floor + lighting).
    stage_utils.create_new_stage(template="gridroom")
    stage_utils.set_stage_up_axis("Z")
    stage_utils.set_stage_units(meters_per_unit=1.0)

    # Select PhysX variant so ArticulationRootAPI exists on the imported robot.
    prim = stage_utils.add_reference_to_stage(
        usd_path=str(usd_path),
        path=ROBOT_PRIM_PATH,
        variants=[("Physics", "physx")],
    )
    print(f"Referenced robot prim: {prim.GetPath()}")
    DomeLight("/World/DomeLight").set_intensities(np.array([1000.0]))

    # Tip-down goal marker — place clear of the arm so it stays visible.
    down = transform_utils.euler_angles_to_quaternion([0.0, np.pi, 0.0])
    down_np = _as_numpy(down).reshape(4)
    target_xyz = np.array([0.45, 0.25, 0.45], dtype=np.float32)
    target = Cube(
        paths=TARGET_PRIM_PATH,
        sizes=0.05,
        positions=target_xyz,
        orientations=np.array([down_np], dtype=np.float32),
        colors=(1.0, 0.0, 0.0),
    )

    SimulationManager.setup_simulation(dt=PHYSICS_DT)
    app_utils.play()
    # One step so the articulation view exists, then immediately stiffen + hold.
    app_utils.update_app(steps=1)

    # Re-assert target pose after play (some backends reset xforms on sim start).
    target.set_world_poses(
        positions=np.array([target_xyz], dtype=np.float32),
        orientations=np.array([down_np], dtype=np.float32),
    )
    tpos, _ = target.get_world_poses()
    print(f"Target cube at {_as_numpy(tpos).reshape(3)} (size=0.08 m)")

    ViewportManager.set_camera_view(
        ViewportManager.get_camera(),
        eye=[1.8, 1.5, 1.2],
        target=[0.35, 0.15, 0.35],
    )

    robot = Articulation(ROBOT_PRIM_PATH)
    print(f"Articulation DOFs: {list(robot.dof_names)}")
    _configure_joint_drives(robot)
    _set_joint_positions(robot, HOLD_POSE, teleport=True)
    for _ in range(10):
        _set_joint_positions(robot, HOLD_POSE)
        simulation_app.update()

    print(f"Loading cuRobo config: {yml_path}")
    runtime_yml = _runtime_yml(yml_path)
    planner_cfg = MotionPlannerCfg.create(
        robot=str(runtime_yml),
        scene_model=None,
        self_collision_check=True,
        use_cuda_graph=True,
        interpolation_dt=PHYSICS_DT,
    )
    planner = MotionPlanner(planner_cfg)
    # Keep commanding the hold pose while CUDA graphs warm up.
    for _ in range(5):
        _set_joint_positions(robot, HOLD_POSE)
        simulation_app.update()
    planner.warmup(enable_graph=True, num_warmup_iterations=2)
    print(f"cuRobo joints={planner.joint_names} tools={planner.tool_frames}")

    q0 = _as_numpy(planner.default_joint_state.position).reshape(-1)
    _set_joint_positions(robot, q0, teleport=True)
    for _ in range(20):
        _set_joint_positions(robot, q0)
        simulation_app.update()

    traj: np.ndarray | None = None
    traj_idx = 0
    last_target = None
    frame = 0
    hold_q = q0.copy()

    print("Ready. Drag the red target cube to replan.")
    while simulation_app.is_running():
        simulation_app.update()
        frame += 1

        t_pos, t_ori = target.get_world_poses()
        t_pos_np = _as_numpy(t_pos).reshape(3)
        t_ori_np = _as_numpy(t_ori).reshape(4)

        need_replan = traj is None or last_target is None
        if last_target is not None:
            need_replan = need_replan or (np.linalg.norm(t_pos_np - last_target) > args.replan_threshold)
        # Also replan when previous traj finished and target moved a little
        if traj is not None and traj_idx >= len(traj) and last_target is not None:
            if np.linalg.norm(t_pos_np - last_target) > 1e-3:
                need_replan = True

        if need_replan:
            q_now = _read_joint_positions(robot)
            print(f"[plan] target={t_pos_np} from q={np.round(q_now, 3)}")
            new_traj = _plan_to_target(planner, q_now, t_pos_np, t_ori_np)
            if new_traj is None:
                print("[plan] FAILED — try a closer/reachable target pose")
                # Keep holding last commanded pose so the arm does not droop.
                _set_joint_positions(robot, hold_q)
            else:
                traj = new_traj.reshape(-1, len(JOINT_NAMES))
                traj_idx = 0
                last_target = t_pos_np.copy()
                print(f"[plan] OK — {len(traj)} waypoints")

        if traj is not None and traj_idx < len(traj):
            hold_q = traj[traj_idx]
            _set_joint_positions(robot, hold_q)
            traj_idx += 1
        else:
            # Finished trajectory (or failed plan): keep PD hold.
            _set_joint_positions(robot, hold_q)

        if args.test and frame >= 120:
            break

    simulation_app.close()


if __name__ == "__main__":
    main()
