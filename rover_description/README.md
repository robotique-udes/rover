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
