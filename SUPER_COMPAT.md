# SUPER Compatibility in YOPO_lidar_V3

Python port of **SUPER/super_planner** + **SUPER/mission_planner** for this repo's ROS2 + LiDAR stack.

## Architecture mapping

| SUPER (C++) | policy/super (Python) | Status |
|-------------|-------------------------|--------|
| `rog_map` rolling occupancy | `super_map.py` | Ported (2D slice @ cruise height) |
| `path_search/Astar` | `super_astar.py` | Ported (2D grid) |
| `SuperPlanner::PlanFromRest` | `super_planner_core.plan_from_rest` | Ported |
| `SuperPlanner::ReplanOnce` | `super_planner_core.replan_once` | Ported (lite) |
| `CorridorGenerator` + MINCO opt | — | Not ported (use path tracking) |
| `BackupTrajOpt` | EMER_STOP + hover | Lite fallback |
| `fsm/Fsm` | `super_fsm.py` + node integration | Ported |
| `mission_planner/WaypointPlanner` | `super_mission.py` | Ported |
| ROS command output | `super_compat_planner.py` | Uses `/so3_control/pos_cmd` |

## Module layout

```text
policy/super/
  super_compat_planner.py   # ROS2 node entry
  super_planner_core.py     # PlanFromRest / ReplanOnce
  super_map.py              # Rolling occupancy map
  super_astar.py            # Grid A*
  super_path_utils.py       # smooth / lookahead / path delta
  super_fsm.py              # INIT → WAIT_GOAL → GENERATE_TRAJ → FOLLOW_TRAJ → EMER_STOP
  super_mission.py          # Waypoint mission sequencer
  data/waypoints_example.txt
  script/run_super_ros2.sh
  script/test_super.py
```

## Quick start (full stack)

```bash
source /opt/ros/humble/setup.bash
source Controller/src/install_ros2/setup.bash
source Simulator/src/install_ros2/setup.bash
ros2 launch yopo_bringup system.launch.py planner_method:=super_compat
```

Send goals in RViz (`/move_base_simple/goal`, frame `world`).

## Mission mode (SUPER mission_planner)

Load waypoint file (`x y z switch_dis` per line):

```bash
ros2 launch yopo_bringup system.launch.py planner_method:=super_compat \
  --ros-args -p mission_file:=waypoints_example.txt
```

Or via direct node:

```bash
bash policy/super/script/run_super_ros2.sh --ros-args \
  -p mission_file:=waypoints_example.txt
```

## Coordinate frames

| Topic | Frame | Pair with |
|-------|-------|-----------|
| `/sim/odom` | world | always |
| `/move_base_simple/goal` | world | always |
| `/lidar_points` | body | `world_frame_cloud:=false` (default) |
| `/lidar_points_world` | world | `world_frame_cloud:=true` |
| `/super_compat/planned_path` | world | visualization |

## Key parameters

| Parameter | Default | SUPER equivalent |
|-----------|---------|------------------|
| `planning_horizon` | 16.0 | local map / search horizon |
| `obstacle_inflation` | 0.7 | inflated occupancy |
| `goal_tolerance` | 0.8 | `closeToGoal` threshold |
| `mission_file` | "" | waypoint file path |
| `mission_switch_dis` | 3.0 | waypoint switch distance |

## Not ported (future work)

- 3D ROG map + probabilistic fusion
- IRIS corridor generation (`CorridorGenerator`)
- MINCO / backup trajectory optimization
- Yaw trajectory optimizer (`YawTrajOpt`)

These require C++ libs or heavy numerical code; current port focuses on **map → A* → FSM → safe command** compatible with YOPO_lidar_V3 controller.
