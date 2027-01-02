# rover_description

3D model of the rover (URDF), generated from Onshape. It is used by RViz and ros2_control.

## View the model

```bash
bs rover_description
ros2 launch rover_description view_rover.launch.py
```

RViz opens with sliders to move the wheels and the rockers. The rockers have a single slider (`rocker_left`): the differential bar makes `rocker_right` turn by the opposite angle.

## What's inside

| Path | Content |
| --- | --- |
| `urdf/rover.urdf.xacro` | Entry point, assembles the modules below |
| `urdf/base/` | Chassis, rockers and wheels, **generated from Onshape** |
| `urdf/arm/` | Arm, not imported yet |
| `urdf/ros2_control/` | Joints controlled by ros2_control |
| `scripts/normalize_urdf.py` | Fixes the generated URDF, runs automatically after each import |

Don't edit `urdf/base/base.urdf` by hand, the next import overwrites it. Change the CAD, `config.json` or `normalize_urdf.py` instead.

The collisions are boxes and cylinders, not meshes: `normalize_urdf.py` fits them on the parts listed in `COLLISIONS` (for example a cylinder around each tire, a box around the body). To see them, tick "Collision Enabled" in the RobotModel display of RViz.

## Update the model from Onshape

> [!WARNING]
> Onshape limits the number of API calls **per year**, and one import uses many of them. Once the limit is reached, every call is rejected. **Don't run `onshape-to-robot` with your API keys unless you have to**, use the Onshape App Store extension instead: [calls made by public App Store apps don't count](https://onshape-public.github.io/docs/auth/limits).

1. Install the converter once (version 1.10 or newer):
   ```bash
   sudo apt install pipx
   pipx install onshape-to-robot    # or: pipx upgrade onshape-to-robot
   pipx inject onshape-to-robot pymeshlab
   ```
2. In Onshape, open the rover assembly and export it with the **onshape-to-robot** extension from the App Store.
3. Replace `urdf/base/robot.pkl` and the `urdf/base/assets/` folder with the exported ones. Both must come from the same export.
4. Convert it. This step works offline and uses no API calls:
   ```bash
   cd ~/rover_ws/src/rover/rover_description/urdf
   onshape-to-robot base --convert
   ```
   **Don't forget `--convert`**, without it everything is downloaded again with your API keys.

   It also simplifies the meshes bigger than 0.25 MB (`max_stl_size` in `config.json`). If you see "No pymeshlab", the meshes were **not** simplified: run the `pipx inject` command above, then convert again.
5. Read what `normalize_urdf.py` printed: a `WARNING` about parts not found means a part was renamed or removed in the CAD, update `COLLISIONS`. View the model to check it, then commit `base.urdf` and `assets/` together. `robot.pkl` and the `.part` files are ignored by git.

Only commit a new import when the model really changed: every version of the meshes stays in the git history.

## What the Onshape assemblies need

Frames are mate connectors named `frame_<name>`, they become a link called `<name>`. Put them in the top-level assembly: inside a sub-assembly, the sub-assembly's name is added to theirs.

| Assembly | Frame | Where |
| --- | --- | --- |
| Base | `frame_tool_mount` | Where the arm or the science module is fixed, X toward the front of the rover, Z up |
| Arm, science | `frame_mount` | The same point on the module, same orientation. It must be on the part fixed to the chassis |
| Wherever the lidar is | `frame_lidar_link` | Center of the lidar's bottom face, X away from its cable, Z up |
| Arm | `frame_jl_left_stop` | On the rail (a part that doesn't move with `JL`) where the carriage stops on the left, e.g. the left end of the rail. Any orientation |
| Arm | `frame_jl_carriage` | On the carriage or one of the blocks, at the point that touches `frame_jl_left_stop` when the carriage is fully left. Any orientation |
| Arm | `frame_gripper_bottom_jaw` | On the contact face of the bottom jaw, where the top jaw lands. Z toward the top jaw: Onshape's default when you click on that face |
| Arm | `frame_gripper_top_jaw` | On the top jaw, at the point that lands on `frame_gripper_bottom_jaw` when the gripper is closed. Any orientation |

onshape-to-robot does not root a module on its fixed part, so `normalize_urdf.py` hangs the module from `frame_mount` and turns around the joints in between: the instance order does not matter. The joint values keep their meaning, but check the limits after an import.

Moving joints are mates named `dof_<name>`, renamed in `rename_dofs` of `config.json` to the names `ros2_control/` uses.

The arm can be exported in any pose: `normalize_urdf.py` computes the zeros from the geometry. `JL = 0` is where the two `jl` frames touch, `GRIPPER_CLOSE = 0` where the two `gripper` frames do (closed). Only the travel is taken from the mates' limits: onshape-to-robot measures them from each sub-assembly's own pose, not from the arm's. `GRIPPER_CLOSE` is positive when it closes, like the commands of rover_arm, so it goes from -67° (open) to 0. Without the frames, the carriage must be fully left in the export, and `GRIPPER_CLOSE` stays as the CAD gives it.
