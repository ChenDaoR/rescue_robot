# Repository Guidelines

## Project Structure & Module Organization

This ROS Noetic catkin workspace supports a competition rescue robot.

- `src/rescue_sim/` contains the Gazebo arena and Python referee, scoring, and rqt code. The Python package lives in `src/rescue_sim/src/rescue_sim/`, unit tests in `src/rescue_sim/test/`, and simulation assets in `worlds/`, `models/`, `urdf/`, and `meshes/` within the package.
- `src/rescue_control/` contains camera, perception, serial bridge, and decision nodes. C++ code lives in `src/` and `include/` within the package, Python executables in `scripts/`, and BehaviorTree.CPP XML in `bt/`. Runtime settings live in the package's `launch/` and `config/` directories.
- Keep reference and operator documentation under `doc/`. Leave generated `build/`, `devel/`, and `logs/` out of commits.

## Build, Test, and Development Commands

Run from the workspace root. Use catkin tools for workspace builds.

```bash
source /opt/ros/noetic/setup.bash
catkin build                          # Build the workspace
catkin build rescue_control           # Build the control package and dependencies
source devel/setup.bash               # Load the built workspace
roslaunch rescue_sim demo.launch      # Start Gazebo and the rqt referee panel
roslaunch rescue_sim arena.launch gui:=false  # Run the full arena headlessly
```

## Coding Style & Naming Conventions

Use four-space indentation in Python and two spaces in first-party C++ code. Match nearby brace style. Use `snake_case` for Python modules and ROS node filenames, such as `referee_node.py`. Follow the CMake target's language standard. Control targets default to C++14, and BehaviorTree.CPP targets use C++17.

## Testing Guidelines

Name Python `unittest` files `test_*.py` and methods `test_*`. Run the simulation unit suite without Gazebo using `PYTHONPATH=src/rescue_sim/src python3 -m unittest discover -s src/rescue_sim/test -v`. Catkin also registers the suite through nose. For behavior-tree changes, follow `doc/rescue/bt_manual_test.md` and record which scenarios passed.

## Commit & Pull Request Guidelines

Use short, descriptive subjects. Recent commits are mostly in Chinese and sometimes use a scope prefix such as `board:`. In pull requests, summarize the change, list verification performed, and link any related issue. Include screenshots for visible Gazebo or rqt changes when they help reviewers.

## Deployment Configuration

Use the board's current launch and YAML files as the baseline. Before syncing back, fetch them again and compare line by line. Preserve existing parameter values and confirm any differences before deployment.
