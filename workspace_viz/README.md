# Arm workspace evaluation

`arm_workspace.py` evaluates where an arm can hold a given tool pose (e.g. gripper pointing straight down)
and how well it does it, for any arm that has a MoveIt config package. It is meant to be re-run after
every CAD change, so each run is saved under a design label and compared with the previous ones.

## Design-iteration loop

1. Change the arm in CAD, export the URDF into the description package.
2. Rebuild and source the workspace (the tool reads the *installed* MoveIt config, like MTC does):
   ```bash
   cd ~/workspaces/ws_moveit && colcon build --symlink-install && source install/setup.bash
   ```
3. Run with a new label:
   ```bash
   python3 src/workspace_viz/arm_workspace.py --label v2.2 --open
   ```
4. Read the report `results/arm_workspace/<group>__<pose>/<label>.html`:
   - **Findings & guidance**: what limits the arm for this pose and what to change.
   - **Task points**: whether your pick/place spots are reachable, how far they are from the edge, and the tool heading that works.
   - **Design history**: every saved label, with ▲/▼ against the previous design. The 3D view can also show cells gained or lost.
5. Optionally, check the result through MoveIt itself (IK solver, collisions):
   ```bash
   ros2 launch src/workspace_viz/arm_workspace_moveit.launch.py label:=v2.2
   ```

Try a change before modelling it, with a what-if run. Nothing on disk changes:

```bash
python3 arm_workspace.py --label v2.1-roll-wrist \
  --override dum_e_DUM-E_link6_DUM-E_link7_joint.axis=[0,0,1] \
  --override dum_e_DUM-E_link3_DUM-E_link4_joint.xyz=[0,0,0.12]
```

`--override` accepts `axis`, `xyz`, `rpy`, `lower` and `upper` for any URDF joint in the chain. You can also list the changes under `design_overrides` in the config.

## What is measured

| metric | meaning | why it matters |
|---|---|---|
| volume / % of any-orientation | cells the TCP can reach with the pose (within `tolerance_deg`) | raw reach |
| near-singular % | the arm loses a direction of motion at its solution (conditioning below `singular_threshold`) | MoveIt IK converges slowly or fails; Cartesian approach/lift moves stall |
| tool-rotation freedom | share of `spin_samples` rotations about the approach axis that can be held exactly | MTC's GenerateGraspPose samples angles; low freedom means most samples fail IK |
| task points | reachable? margin to the workspace edge, conditioning, rotation freedom, working tool heading | your actual pick/place spots |
| effective DOF | highest Jacobian rank the arm can ever reach | under 6 means some orientations are never possible |
| MoveIt OK | share of cells where move_group finds collision-free IK (launch file) | what MTC will see |

The findings also explain *why*. For example, if most singular cells have a joint stuck at 0°, the
report says which joint axes line up there.

## Using it for another arm

Copy `arm_workspace.yaml` and set:
- `moveit_config`: the package name
- `group`: the SRDF planning group, which must be a chain
- `approach_axis`: the tool axis in the tip frame
- `task_points`, and in `moveit_check`, `scene_states`

`python3 arm_workspace.py --config my.yaml --list` shows the groups and named states the package provides.

## Files

- `arm_workspace.py`, `arm_workspace.yaml`: the universal tool and its config.
- `arm_moveit_check.py`, `arm_workspace_moveit.launch.py`: the MoveIt stage.
- `workspace_viz.py`, `workspace_params.yaml`, `moveit_check*.py`, `workspace_rviz*`: the earlier Dum-E/Dum-U-specific tools. They are still used for the RViz view; `Chain`/IK code is shared.

Results are stored as `<label>.json` (summary and findings), `.npz` (all data, including the URDF used), `.csv` and `.html`.
