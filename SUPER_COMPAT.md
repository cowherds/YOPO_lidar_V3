# SUPER Compatibility in YOPO_lidar_V3

This repository now supports two planner branches:

- `yopo` (existing neural policy planner, unchanged)
- `super_compat` (new classical planner branch inspired by SUPER)

The new branch is implemented **inside `YOPO_lidar_V3`** and does not depend on runtime imports from `SUPER/`.

## 1) SUPER method decomposition (from this workspace copy)

SUPER's planning stack is built around:

1. **State machine (FSM)**: lifecycle and replan timing.
2. **Map representation**: occupancy / inflated occupancy with robot-centric update.
3. **Frontend path search**: A* search from current state to goal.
4. **Safety corridor generation**: corridor around candidate path.
5. **Trajectory optimization**:
   - EXP trajectory (main trajectory)
   - Backup trajectory (safety fallback / emergency-able)
6. **Command publishing**: converted to controller commands.

## 2) What was ported as `super_compat`

File: `Controller/src/utils/yopo_bringup/scripts/super_compat_planner.py`

Implemented SUPER-style ideas in a lightweight ROS2 node:

- LiDAR occupancy accumulation with decay (rolling local map).
- Inflated obstacle field for conservative collision avoidance.
- Receding-horizon A* replanning (local 2D slice at flight height).
- Look-ahead tracking over planned path.
- Safety fallback: if planner/path unavailable, publish hover command.
- Native publish to `/so3_control/pos_cmd` (`quadrotor_msgs/PositionCommand`).

This keeps the original controller and simulator stack untouched.

## 3) Branch switching design

File: `Controller/src/utils/yopo_bringup/launch/system.launch.py`

New argument:

- `planner_method:=yopo|super_compat`

Behavior:

- `yopo`: original YOPO process (unchanged)
- `super_compat`: new planner node only

Quick start for SUPER-compatible branch:

```bash
ros2 launch yopo_bringup system.launch.py planner_method:=super_compat \
  lidar_topic:=/lidar_points odom_topic:=/sim/odom ctrl_topic:=/so3_control/pos_cmd \
  world_frame_cloud:=false
```

## 4) Test script

Generated smoke-test script:

- `Controller/src/utils/yopo_bringup/scripts/test_super_compat.sh`

It launches `super_compat_system`, publishes a goal, and verifies:

- `/sim/odom`
- `/lidar_points_world`
- `/so3_control/pos_cmd`

## 5) Scope and compatibility notes

- Existing YOPO method and files are preserved; only branch extension was added.
- The implementation is self-contained in current repository. If `SUPER/` is deleted, `super_compat` still runs.
- The current port focuses on robust compatibility and testability in this workspace.
- SUPER's full corridor and nonlinear trajectory optimizer internals are not copied 1:1; the branch reproduces its key method pattern (map -> search -> safe command with fallback) in a ROS2-friendly lightweight adaptation.
