Any contribution that you make to this repository will
be under the GNU General Public License, as dictated by that
[license](https://opensource.org/licenses/GPL-3.0).

# Contributing to so_arm101_urdf

The [Lucy Robotics contributing guide](https://github.com/Lucy-Robotics/.github/blob/master/CONTRIBUTING.md) covers work packages (OpenProject), branches, commits, pull requests and reviews. This page adds what is specific to this package.

## Setup

Clone [lucy_ws](https://github.com/Lucy-Robotics/lucy_ws) and set it up as its README says. This package is checked out as `src/so_arm101_urdf`.

## Checks

Run what CI runs before you push, from the `lucy_ws` root in its pixi environment:

```sh
colcon build --symlink-install --packages-up-to so_arm101_urdf lucy_config_generator
colcon test --packages-select so_arm101_urdf --event-handlers console_direct+
colcon test-result --verbose
```

`.lucy/checks.json` holds a quicker pytest run for tools. It needs `pytest`, `pytest-cov` and `PyYAML`.

## Meshes

A pull request that changes a mesh also updates the GLB files. The `GLB meshes` workflow commits them on branches of this repository and fails on forks when they are stale.

## Robot safety

Test with mock hardware or Gazebo. A change that can move the robot says so in its pull request. Calibrate a physical arm as described in [docs/HARDWARE_SETUP.md](docs/HARDWARE_SETUP.md).

## License

Contributions are released under the [GNU GPL v3](LICENSE). Everyone taking part follows the [Code of Conduct](CODE_OF_CONDUCT.md).
