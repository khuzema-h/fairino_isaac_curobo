# Fairino FR5_v6 — Isaac Sim + cuRobo

Standalone Isaac Sim bringup that loads the Fairino FR5_v6 arm and plans motions with **cuRobo** (`MotionPlanner`) inside the `ps_vla` conda env.

## Layout

```
fairino_isaac_curobo/
  assets/fairino5_v6/
    fairino5_v6.urdf          # vendored description URDF (relative mesh paths)
    meshes/*.STL
    usd/fairino5_v6/...       # pre-converted Isaac USD (fixed base)
  config/
    fairino5_v6.yml           # cuRobo robot config (RobotBuilder spheres)
    fairino5_v6.xrdf          # XRDF export (for future cuMotion use)
  scripts/
    build_fr5v6_curobo_config.py
    fr5v6_curobo_isaac.py
```

## Prerequisites

- Conda env `ps_vla` with `isaacsim` + `curobo`
- NVIDIA GPU + CUDA
- Accept Isaac EULA once: `export OMNI_KIT_ACCEPT_EULA=YES`

## Rebuild cuRobo config (optional)

Already generated under `config/`. To refit collision spheres:

```bash
conda activate ps_vla
python scripts/build_fr5v6_curobo_config.py
```

## Launch

```bash
conda activate ps_vla
export OMNI_KIT_ACCEPT_EULA=YES
python scripts/fr5v6_curobo_isaac.py
```

Headless smoke test:

```bash
python fairino_isaac_curobo/scripts/fr5v6_curobo_isaac.py --headless --test
```

### Expected behavior

1. Isaac window opens with FR5_v6 on the ground plane and a **red target cube**.
2. Console prints articulation DOFs (`j1`…`j6`) and a first `[plan] OK`.
3. The arm executes the planned joint trajectory toward the cube.
4. Drag the cube in the viewport; after it moves more than `--replan-threshold` (default 3 cm), cuRobo replans and the arm follows.

### Tips

- Keep goals roughly in front of the base (~0.3–0.6 m reach, z > 0.1 m).
- Tip orientation defaults to pointing down; rotate the cube if IK fails.
- If USD is missing, re-import:

```bash
python "$ISAAC_SIM_PATH/standalone_examples/api/isaacsim.asset.importer.urdf/urdf_import.py" \
  --urdf assets/fairino5_v6/fairino5_v6.urdf \
  --usd-path assets/fairino5_v6/usd \
  --fix-base --joint-target-type position \
  --collision-from-visuals --collision-type "Convex Hull"
```
