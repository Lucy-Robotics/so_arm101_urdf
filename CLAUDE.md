# so_arm101_urdf

ROS 2 Jazzy description package for the SO-ARM101 6-DOF follower arm: xacro, meshes, robot definition and launch files. It is checked out as `src/so_arm101_urdf` in [lucy_ws](https://github.com/Lucy-Robotics/lucy_ws).

Team rules (branches, commits, PRs, reviews) come from the `lucy-guidelines` plugin enabled in `.claude/settings.json`.

## Commands

From the `lucy_ws` root, in its pixi environment:

```sh
colcon build --symlink-install --packages-up-to so_arm101_urdf lucy_config_generator
colcon test --packages-select so_arm101_urdf --event-handlers console_direct+
colcon test-result --verbose
ros2 launch so_arm101_urdf joint_preview.launch.py
ros2 launch so_arm101_urdf control.launch.py use_mock_hardware:=true
```

`.lucy/checks.json` lists the checks to run before a push. Its pytest run skips the tests that need `xacro` or `lucy_config_generator` when they are missing, and does not run the ament linters.

## Layout

- `description/urdf/robot.urdf.xacro`: entry xacro
- `description/robot_description`: properties, body, STL meshes and their GLB copies
- `description/gazebo`: Gazebo physics
- `config`: robot definition, launch defaults, calibration profile, stock limits, RViz layout
- `launch`: joint preview, control, Gazebo and RViz
- `scripts`: apply a LeRobot calibration
- `test`: xacro smoke and calibration script tests
- `docs`: developer guide and hardware setup

## Always

- Never move, torque-enable or take control of a real robot. Do not launch with real hardware: `control.launch.py` defaults to `use_mock_hardware:=false`, so pass `use_mock_hardware:=true`.
- Per-arm state lives in `~/.local/share/lucy` and generated files in `~/.cache/lucy`. Commit neither.
- The package name, joint names, `config/control.launch.yaml`, `config/robot_definition.yaml` and `config/hardware/calibration_profile.yaml` are read by other repositories. Search their users there before changing one.
- A mesh change comes with its regenerated GLB files.
