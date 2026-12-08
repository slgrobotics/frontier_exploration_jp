Back to [Main Project Home](https://github.com/slgrobotics/articubot_one/wiki)

-----------------------

> **Note:** 
> - The code here is copied from https://github.com/JHPHELAN/articubot_one/blob/exploration/scripts/frontier_explorer.py
> - It is separated into a separate package by Codex/ChatGPT to be able to work with any robot.
> - All credit and copyright belong to the original [author](https://github.com/JHPHELAN/).

# Frontier Exploration ROS2 Package

**Contents:**

- [What is this package for?](#what-is-this-package-for)
- [Build and run](#build-and-run)
- [Configuration](#configuration)
- [How it selects a goal](#how-it-selects-a-goal)
- [Attribution](#attribution)

-------------

## What is this package for?

When a robot maps a room, the edge between the space it has seen and the space it has yet to see is called a frontier. This package helps a robot choose an open spot along that edge and asks Nav2 to guide it there. As the robot moves, its lidar can see more of the room and SLAM can extend the map.

## Build and run

> Tested under Ubuntu 26.04.1 ROS2 Lyrical Luth

Start the robot’s SLAM and Nav2 stack separately. Build from the Lyrical workspace:

```bash
cd ~/robot_ws
source /opt/ros/lyrical/setup.bash
colcon build --packages-select frontier_exploration_jp
source install/local_setup.bash
```

The default profile starts evaluating frontiers as soon as a map and TF are available. It logs candidates in dry-run mode. For Seggy in Gazebo, use the packaged live profile:

```bash
ros2 launch frontier_exploration_jp frontier_explorer.launch.py \
  use_sim_time:=true \
  "params_file:=$HOME/robot_ws/src/frontier_exploration_jp/config/seggy_sim.yaml"
```

The node logs the full YAML path and effective parameters. In live mode, a successful path check is followed by a Nav2 goal. Press Ctrl+C to stop the explorer and cancel its active goal.

For manual control, launch with `autostart:=false` and call the node’s standard ROS service. Set `data: false` to pause and cancel the current goal.

```bash
ros2 service call /frontier_explorer/set_exploration_enabled std_srvs/srv/SetBool '{data: true}'
```

## Configuration

Set `dry_run: false` to send goals. The launch arguments `autostart` and `dry_run` can override YAML values. Set `map_topic`, `costmap_topic`, `global_frame`, and `robot_base_frame` to match the robot. Relative topic names follow the launch namespace, and Simple Commander uses the same namespace and clock. Use the `/**/frontier_explorer` YAML selector for a profile shared across namespaces.

The defaults preserve the original Python explorer’s tuning. Goal-cell and path-cost limits use the Nav2 occupancy-grid scale from 0 to 100. Set `no_path_recovery_cycles: 0` to disable automatic costmap clearing after repeated no-path cycles. This package uses its own parameter names for exploration thresholds.

## How it selects a goal

The explorer groups known-free cells that touch unknown space. It scores the groups using size, distance, and clearance. It filters small unknown pockets, recent destinations, failed goal regions, and high-cost destinations. The representative goal is a free cell in the cluster close to its centroid.

In live mode, Nav2 Simple Commander computes a path to each candidate in score order. The explorer rejects excessive detours and paths that cross inflated obstacle costs above its threshold. It dispatches one goal at a time and monitors the result or timeout. SLAM supplies the map, and Nav2 plans and drives the robot. [Simple Commander API](https://docs.nav2.org/rolling/configuration_and_development/simple_commander_api/simple_commander_api/)

## Attribution

The frontier algorithm comes from the Articubot One `exploration` branch, where JHPHELAN developed it with GitHub Copilot. Sergei Grichine shared the accompanying explanation with the HomeBrew Robotics Club. [Original explorer](https://github.com/JHPHELAN/articubot_one/blob/954796f/scripts/frontier_explorer.py) · [Original explanation](https://github.com/JHPHELAN/articubot_one/blob/954796f/README.md)

-----------------------

Back to [Main Project Home](https://github.com/slgrobotics/articubot_one/wiki)
