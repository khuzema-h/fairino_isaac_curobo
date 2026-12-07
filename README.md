# Fairino FR5_v6 in Isaac Sim with cuRobo

This repository contains an Isaac Sim demo for the Fairino FR5_v6 arm. The
demo uses cuRobo to plan motion toward a movable target cube.

<video src="https://raw.githubusercontent.com/khuzema-h/fairino_isaac_curobo/main/assets/fairino5_v6/demo/fairino_fr5_curobo.webm" controls autoplay muted loop playsinline width="100%">
  Your browser does not support embedded videos. [Download the demo video](assets/fairino5_v6/demo/fairino_fr5_curobo.webm).
</video>

## Repository contents

```text
assets/fairino5_v6/
  fairino5_v6.urdf          # Robot description; mesh paths are relative
  meshes/                   # STL visuals and collision meshes
  usd/fairino5_v6/          # Pre-converted, fixed-base Isaac Sim USD
config/
  fairino5_v6.yml           # cuRobo robot and collision-sphere configuration
  fairino5_v6.xrdf          # XRDF export
scripts/
  build_fr5v6_curobo_config.py  # Regenerate the cuRobo config from the URDF
  fr5v6_curobo_isaac.py         # Launch the Isaac Sim planning demo
environment.yml             # Conda environment named cu_fairino
```

## Compatibility note

Versions checked on December 7, 2026:

- Isaac Sim **6.2.0** requires Python **3.12**.
- cuRobo's latest release is **v0.9.0**. Its v2 release changed the public API.
- The scripts in this repository use the cuRobo v1 API. NVIDIA identifies
  **v0.7.8** as the v1 version, but its installation guide does not validate
  Python 3.12 (it recommends Python 3.10 and says versions above 3.10 are
  untested).

Therefore there is not a currently documented, validated combination of
Isaac Sim 6.2 and cuRobo v1 for these scripts. Installing the latest cuRobo
does not make the current script API compatible. To use Isaac Sim 6.2, the
script and config-generation workflow may need to be ported to the current
cuRobo API. For cuRobo v1 guidance, see the [v0.7.8 source and release
notes](https://github.com/NVlabs/curobo/tree/v0.7.8).

## Third-party setup guides

Use the official setup instructions for the versions and platform you intend
to use. In particular, follow the Isaac Sim guide for its Python and PyTorch
requirements, and the cuRobo guide for its matching install options. This
repository does not require a separate system CUDA toolkit by default; do not
select or install a system CUDA version based on these README instructions.

- [Isaac Sim 6.2 Python installation](https://docs.isaacsim.omniverse.nvidia.com/6.2.0/installation/install_python.html)
- [Isaac Sim 6.2 system requirements](https://docs.isaacsim.omniverse.nvidia.com/6.2.0/installation/requirements.html)
- [cuRobo current installation guide](https://nvlabs.github.io/curobo/latest/getting-started/installation.html)
- [cuRobo repository and releases](https://github.com/NVlabs/curobo)
- [PyTorch installation selector](https://pytorch.org/get-started/locally/)
- [Conda environment guide](https://docs.conda.io/projects/conda/en/latest/user-guide/tasks/manage-environments.html)

## Runtime dependencies

The Conda file supplies the Python base environment and PyYAML; it does not
install the simulator or GPU libraries. The application dependencies are:

| Component | Required package/API | Setup |
| --- | --- | --- |
| Isaac Sim | `isaacsim[all,extscache]==6.2.0.0` | Follow the Isaac Sim Python installation guide above. |
| PyTorch | `torch==2.11.0` with a CUDA-enabled wheel | The Isaac Sim guide provides CUDA 12 and CUDA 13 wheel choices. Use its PyTorch installation instructions; this selects bundled runtime wheels, not a system CUDA toolkit. |
| cuRobo | v1 API: `curobo.robot_builder.RobotBuilder`, `MotionPlanner`, `GoalToolPose`, and `JointState` | Follow cuRobo's guide for the version being used. The repository scripts currently target v0.7.8, whose guide does not validate Python 3.12. |
| Other Python imports | `numpy`, `pyyaml` | PyYAML is included in `environment.yml`; Isaac Sim/cuRobo may install NumPy transitively. |

Isaac Sim recommends installing its pinned packages in a dedicated Python
environment. However, the demo imports Isaac Sim and cuRobo in one process,
and there is currently no documented, validated combination of Isaac Sim
6.2's Python 3.12 environment with the cuRobo v1 API used by this repository.
Do not install cuRobo v2 just to satisfy the package dependency: its API
changed. A v1-to-v2 code port or a supported v1/Python combination is needed
before the full demo environment can be considered reproducible.

## Create the Conda environment

From the repository root:

```bash
conda env create -f environment.yml
conda activate cu_fairino
```

This creates the Python 3.12 base environment. Follow the linked vendor
guides for the Isaac Sim and PyTorch packages. The current cuRobo v1 scripts
cannot be claimed to run in this Python 3.12 environment until the
compatibility issue above is resolved. Keep all packages used by the running
script in the same Python environment.

## Run the demo

Set Isaac Sim's EULA environment variable in the terminal:

```bash
export OMNI_KIT_ACCEPT_EULA=YES
```

From the repository root, with the intended Python environment activated:

```bash
python scripts/fr5v6_curobo_isaac.py
```

The script opens Isaac Sim, loads the robot and a red target cube, and plans
the arm toward the target. Drag the cube in the viewport to trigger replanning.
Goals must be reachable; start in front of the robot, roughly 0.3–0.6 m away
and above the ground.

Run the short headless smoke test with:

```bash
python scripts/fr5v6_curobo_isaac.py --headless --test
```

The test exits after about 120 simulation frames. Additional options:

```bash
python scripts/fr5v6_curobo_isaac.py --help
python scripts/fr5v6_curobo_isaac.py \
  --usd /path/to/robot.usda \
  --robot-yml /path/to/robot.yml \
  --replan-threshold 0.03
```

`--replan-threshold` is the minimum target displacement, in meters, before
the planner is asked for a new trajectory.

## Rebuild the cuRobo robot configuration

The checked-in YAML and XRDF are ready to use. To regenerate collision spheres
and the self-collision matrix from the URDF, use an environment with the
cuRobo v1 `RobotBuilder` API installed:

```bash
python scripts/build_fr5v6_curobo_config.py
```

This writes `config/fairino5_v6.yml` and `config/fairino5_v6.xrdf` by default.
See all builder options with:

```bash
python scripts/build_fr5v6_curobo_config.py --help
```

The URDF and meshes are inside `assets/fairino5_v6/`; keep their relative
paths together if moving or replacing the robot description.

## Troubleshooting

- **`ModuleNotFoundError`**: check that Isaac Sim, PyTorch, and cuRobo were
  installed in the active Python environment.
- **CUDA/GPU errors**: use the driver and PyTorch/CUDA combination specified
  by the vendor setup guides. This repository does not prescribe a system
  CUDA toolkit version.
- **Planner cannot find a solution**: move the target closer, keep it above
  the floor and within the robot's workspace, or adjust its orientation.
- **USD not found**: the default is
  `assets/fairino5_v6/usd/fairino5_v6/fairino5_v6.usda`. Supply an alternate
  file with `--usd`, or re-import the URDF using Isaac Sim's URDF importer.
- **cuRobo API/import errors**: the scripts use the v1 API; refer to the
  compatibility note before installing current cuRobo v2.
