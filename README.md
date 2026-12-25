# A* path planning for TurtleBot3

## Phase 3 · Standalone planner

Run `python3 Turtlebot_A_star.py` from the repository root with NumPy,
Matplotlib and OpenCV installed. Keep the `plots/` directory in place.
The planner imports `obstacle_check.py` from the same directory.

The checked-in example runs **without prompting**. In the testing section
of the planner, the start is (−4, −3) metres at 60°, the goal is (4, 2.3)
metres, wheel speeds are 20 and 30 RPM, radius is 0.105 m and clearance
is 0.4 m. Edit the active constants to change the route. The commented
input block appears before those assignments, so enabling it alone will
still leave the defaults in effect.

The earlier recordings used these inputs, with a 0.105 m radius and
0.2 m clearance.

| Recording | Start (m) | Heading | Goal (m) | RPM |
| --- | --- | --- | --- | --- |
| `video1_orange.avi` | (−4, −3.5) | 30° | (0.5, −2.5) | 40, 50 |
| `video2_black.avi` | (−4, −4) | 30° | (4, 2.5) | 40, 50 |

A successful run writes `turtlebot_velocities.json`, `output.avi` and
frames under `plots/`, including `plots/plot.png`. Use a working copy
if you want to preserve the tracked outputs. Close the plot to finish.

## Phase 4 · Gazebo simulation

This project targets ROS 1 Melodic on Ubuntu 18.04. Use a separate ROS
master for the simulation with no physical robot connected.

1. Install Gazebo ROS, xacro and the TurtleBot3 description and simulation
   packages. Copy [the catkin package](Project_3_Phase%204/a_star_turtlebot/)
   directly into your catkin workspace as `src/a_star_turtlebot`. The
   similarly named `Project 3 Phase 4` directory has no catkin package.
2. Run `catkin_make` from the workspace root. In each Bash terminal,
   source `devel/setup.bash` from that root. Check that
   `rospack find a_star_turtlebot` resolves to the copied package.
3. Launch the bundled world with the start pose from the default planner
   example. The launch file takes yaw in **radians**.

```bash
roslaunch a_star_turtlebot a_star_launch_turtlebot.launch x_pos:=-4 y_pos:=-3 Yaw:=1.0472
```

The launch file spawns the Burger model. It does not start a controller.
For the other recorded start pose, use `x_pos:=-4 y_pos:=-2.8 Yaw:=0.349`.

### What the included publisher does

The only packaged Python node is `python_scripts/dummy.py`. In a second
sourced terminal connected only to Gazebo, `rosrun a_star_turtlebot dummy.py`
publishes its **built-in** sequence on `/cmd_vel`. It sends a stop command
at the end and then waits until interrupted. It does not read the planner's
JSON output. The two video-specific controllers are absent from this
checkout, so this example cannot reproduce those routes automatically.
