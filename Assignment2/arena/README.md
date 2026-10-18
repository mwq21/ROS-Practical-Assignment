# ROS 2 Jazzy / Nav2: Open Arena (MW homework)

A small rectangular open arena derived from the plugin setup of Nav2's
`tb3_empty_world.sdf.xacro`, with four boundary walls and two small off-centre
landmarks.  Unlike a featureless empty world, this gives AMCL laser observations
to localize against.  This is a custom teaching environment, not an official
Nav2 map and not yet runtime-tested on the user's machine.

## Install in your existing project

Extract the ZIP into `~/ros2_hw2/arena/`, keeping all `.sdf.xacro`, `.pgm`,
and `.yaml` files together. Do not copy over your Python navigation script.

## Start a FRESH simulation

Close the previous Gazebo/Nav2 launch first (Ctrl+C in its terminal),
then run:

```bash
source /opt/ros/jazzy/setup.bash
ros2 launch nav2_bringup tb3_simulation_launch.py \
  headless:=False \
  x_pose:=-5.0 y_pose:=-2.5 yaw:=1.5708 \
  world:=$HOME/ros2_hw2/arena/mw_arena.sdf.xacro \
  map:=$HOME/ros2_hw2/arena/mw_arena.yaml \
  rviz_config_file:=$HOME/ros2_hw2/arena/mw_nav.rviz
```

Wait for both GUIs. `name_route.py run` publishes the initial pose at M1 `(-5.0, -2.5, 1.57)`
and waits for Localization and Navigation to become active automatically.
Ensure `/scan`, `/map` and TF are available before recording routes.

The central arena contains no obstacles, but contains perimeter walls and
2 asymmetric landmarks near the far upper corners for 2D localization.
Do not click near any boundary/landmark, and re-record waypoints on this map.

## Typical geometry

  arena outside walls: x = [-7.0,7.0], y = [-5.0,5.0]
  free central writing area: x = [-5,5], y = [-3,3]
  spawn and automatic initial pose: M1 (-5.0,-2.5,1.57)

Commands:

```bash
cd ~/ros2_hw2
python3 name_route.py record
python3 name_route.py preview
python3 name_route.py run
```

For safety, confirm the previewed waypoints are inside the free-space area and
that the Nav2 planner can reach them before full execution.

## Optional starter route (MW)

A sample 10-waypoint polyline is supplied as `mw_points_example.json`.
After checking navigation/localization:

```bash
cd ~/ros2_hw2
cp arena/mw_points_example.json ./mw_points.json
python3 name_route.py preview
```

Check the points in RViz before `run`; they are suggested coordinates rather
than runtime-verified navigation goals. If you prefer manually picked points,
use `record` instead. The old sandbox route must NOT be reused.
