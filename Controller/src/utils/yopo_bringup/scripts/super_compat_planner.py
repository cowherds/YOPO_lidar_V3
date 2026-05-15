#!/usr/bin/env python3
import heapq
import math
from dataclasses import dataclass
from typing import Dict, Iterable, List, Optional, Set, Tuple

import rclpy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from quadrotor_msgs.msg import PositionCommand
from rclpy.node import Node
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2


GridCell = Tuple[int, int]


@dataclass
class PlannerConfig:
    map_resolution: float
    planning_horizon: float
    obstacle_inflation: float
    map_decay_sec: float
    flight_height: float
    max_speed: float
    lookahead_distance: float
    planning_rate_hz: float
    control_rate_hz: float
    goal_tolerance: float
    world_frame_cloud: bool
    start_clearance: float
    use_default_goal: bool


class SuperCompatPlanner(Node):
    """
    SUPER-style compatibility planner for YOPO_lidar_V3.

    This node is intentionally lightweight and self-contained:
    - Occupancy map from LiDAR points (rolling, time-decayed).
    - A* global-local path search on a local 2D slice.
    - Replan loop + safety fallback (hover when locally blocked).
    - Publishes `quadrotor_msgs/PositionCommand` for existing SO3 controller.
    """

    def __init__(self) -> None:
        super().__init__("super_compat_planner")

        self.declare_parameter("odom_topic", "/sim/odom")
        self.declare_parameter("lidar_topic", "/lidar_points_world")
        self.declare_parameter("ctrl_topic", "/so3_control/pos_cmd")
        self.declare_parameter("map_resolution", 0.35)
        self.declare_parameter("planning_horizon", 16.0)
        self.declare_parameter("obstacle_inflation", 0.7)
        self.declare_parameter("map_decay_sec", 2.0)
        self.declare_parameter("flight_height", 2.0)
        self.declare_parameter("max_speed", 2.2)
        self.declare_parameter("lookahead_distance", 1.4)
        self.declare_parameter("planning_rate_hz", 8.0)
        self.declare_parameter("control_rate_hz", 50.0)
        self.declare_parameter("goal_tolerance", 0.8)
        self.declare_parameter("world_frame_cloud", False)
        self.declare_parameter("start_clearance", 1.0)
        self.declare_parameter("use_default_goal", False)
        self.declare_parameter("default_goal", [10.0, 0.0, 2.0])

        self.cfg = PlannerConfig(
            map_resolution=float(self.get_parameter("map_resolution").value),
            planning_horizon=float(self.get_parameter("planning_horizon").value),
            obstacle_inflation=float(self.get_parameter("obstacle_inflation").value),
            map_decay_sec=float(self.get_parameter("map_decay_sec").value),
            flight_height=float(self.get_parameter("flight_height").value),
            max_speed=float(self.get_parameter("max_speed").value),
            lookahead_distance=float(self.get_parameter("lookahead_distance").value),
            planning_rate_hz=float(self.get_parameter("planning_rate_hz").value),
            control_rate_hz=float(self.get_parameter("control_rate_hz").value),
            goal_tolerance=float(self.get_parameter("goal_tolerance").value),
            world_frame_cloud=bool(self.get_parameter("world_frame_cloud").value),
            start_clearance=float(self.get_parameter("start_clearance").value),
            use_default_goal=bool(self.get_parameter("use_default_goal").value),
        )

        goal_param = self.get_parameter("default_goal").value
        self.goal = [float(goal_param[0]), float(goal_param[1]), float(goal_param[2])]
        self.goal_active = self.cfg.use_default_goal

        self.odom: Optional[Odometry] = None
        self.occupancy_ts: Dict[GridCell, float] = {}
        self.current_path: List[Tuple[float, float]] = []
        self.path_ready = False
        self.last_cmd_id = 0
        self.last_warn_time = 0.0
        self.last_wait_goal_info_time = 0.0

        odom_topic = str(self.get_parameter("odom_topic").value)
        lidar_topic = str(self.get_parameter("lidar_topic").value)
        ctrl_topic = str(self.get_parameter("ctrl_topic").value)

        self.create_subscription(Odometry, odom_topic, self._on_odom, 10)
        self.create_subscription(PointCloud2, lidar_topic, self._on_lidar, 10)
        self.create_subscription(PoseStamped, "/move_base_simple/goal", self._on_goal, 10)
        self.cmd_pub = self.create_publisher(PositionCommand, ctrl_topic, 10)

        self.create_timer(1.0 / max(self.cfg.planning_rate_hz, 1e-3), self._plan_once)
        self.create_timer(1.0 / max(self.cfg.control_rate_hz, 1e-3), self._publish_cmd)

        self.get_logger().info(
            f"SUPER-compat planner ready. odom={odom_topic}, lidar={lidar_topic}, ctrl={ctrl_topic}"
        )

    def _on_odom(self, msg: Odometry) -> None:
        self.odom = msg

    def _on_goal(self, msg: PoseStamped) -> None:
        self.goal = [msg.pose.position.x, msg.pose.position.y, msg.pose.position.z or self.cfg.flight_height]
        self.goal_active = True
        self.path_ready = False
        self.get_logger().info(f"New goal: ({self.goal[0]:.2f}, {self.goal[1]:.2f}, {self.goal[2]:.2f})")

    def _on_lidar(self, msg: PointCloud2) -> None:
        if self.odom is None:
            return
        now_t = self.get_clock().now().nanoseconds * 1e-9
        ox, oy, oz = self._odom_pos()
        z_center = self.cfg.flight_height
        z_band = 1.5

        for px, py, pz in self._iter_xyz(msg):
            if self.cfg.world_frame_cloud:
                wx, wy, wz = px, py, pz
            else:
                wx, wy, wz = self._body_to_world(px, py, pz)
            if abs(wz - z_center) > z_band:
                continue
            cell = self._world_to_grid(wx, wy)
            self.occupancy_ts[cell] = now_t

        self._purge_stale(now_t)

    def _plan_once(self) -> None:
        if self.odom is None:
            return
        if not self.goal_active:
            now_t = self.get_clock().now().nanoseconds * 1e-9
            if now_t - self.last_wait_goal_info_time > 5.0:
                self.get_logger().info("Waiting for goal on /move_base_simple/goal")
                self.last_wait_goal_info_time = now_t
            return

        sx, sy, _ = self._odom_pos()
        gx, gy = self.goal[0], self.goal[1]
        if math.hypot(gx - sx, gy - sy) < self.cfg.goal_tolerance:
            self.current_path = [(sx, sy)]
            self.path_ready = True
            return

        start = self._world_to_grid(sx, sy)
        goal = self._world_to_grid(gx, gy)

        blocked = self._inflate_obstacles(self._valid_obstacles())
        blocked = self._clear_around_start(blocked, start)
        path_cells = self._astar(start, goal, blocked)
        if not path_cells:
            self.path_ready = False
            now_t = self.get_clock().now().nanoseconds * 1e-9
            if now_t - self.last_warn_time > 1.0:
                self.get_logger().warn("A* failed in local horizon, hold current position.")
                self.last_warn_time = now_t
            return

        world_path = [self._grid_to_world(c[0], c[1]) for c in path_cells]
        self.current_path = self._smooth_path(world_path)
        self.path_ready = True

    def _publish_cmd(self) -> None:
        if self.odom is None:
            return

        x, y, z = self._odom_pos()
        yaw = self._odom_yaw()
        vx, vy, vz = self._odom_vel()

        cmd = PositionCommand()
        cmd.header.stamp = self.get_clock().now().to_msg()
        cmd.trajectory_flag = PositionCommand.TRAJECTORY_STATUS_READY
        cmd.trajectory_id = self.last_cmd_id
        self.last_cmd_id += 1

        if not self.goal_active:
            self._fill_hover_cmd(cmd, x, y, z, yaw)
            self.cmd_pub.publish(cmd)
            return

        if not self.path_ready or not self.current_path:
            self._fill_hover_cmd(cmd, x, y, z, yaw)
            self.cmd_pub.publish(cmd)
            return

        target_x, target_y = self._lookahead_target((x, y), self.current_path, self.cfg.lookahead_distance)
        dx = target_x - x
        dy = target_y - y
        dist = math.hypot(dx, dy)
        if dist < 1e-3:
            self._fill_hover_cmd(cmd, x, y, z, yaw)
            self.cmd_pub.publish(cmd)
            return

        speed = min(self.cfg.max_speed, dist * 1.2)
        ux, uy = dx / dist, dy / dist
        cmd.position.x = target_x
        cmd.position.y = target_y
        cmd.position.z = self.cfg.flight_height
        cmd.velocity.x = ux * speed
        cmd.velocity.y = uy * speed
        cmd.velocity.z = 0.0
        cmd.acceleration.x = (cmd.velocity.x - vx) * 0.8
        cmd.acceleration.y = (cmd.velocity.y - vy) * 0.8
        cmd.acceleration.z = -vz * 0.8
        cmd.yaw = math.atan2(uy, ux)
        cmd.yaw_dot = (cmd.yaw - yaw) * 0.5

        self.cmd_pub.publish(cmd)

    def _fill_hover_cmd(self, cmd: PositionCommand, x: float, y: float, z: float, yaw: float) -> None:
        cmd.position.x = x
        cmd.position.y = y
        cmd.position.z = self.cfg.flight_height if z < 0.5 else z
        cmd.velocity.x = 0.0
        cmd.velocity.y = 0.0
        cmd.velocity.z = 0.0
        cmd.acceleration.x = 0.0
        cmd.acceleration.y = 0.0
        cmd.acceleration.z = 0.0
        cmd.yaw = yaw
        cmd.yaw_dot = 0.0

    def _odom_pos(self) -> Tuple[float, float, float]:
        assert self.odom is not None
        p = self.odom.pose.pose.position
        return p.x, p.y, p.z

    def _odom_vel(self) -> Tuple[float, float, float]:
        assert self.odom is not None
        v = self.odom.twist.twist.linear
        return v.x, v.y, v.z

    def _odom_yaw(self) -> float:
        assert self.odom is not None
        q = self.odom.pose.pose.orientation
        siny = 2.0 * (q.w * q.z + q.x * q.y)
        cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        return math.atan2(siny, cosy)

    def _body_to_world(self, x: float, y: float, z: float) -> Tuple[float, float, float]:
        assert self.odom is not None
        p = self.odom.pose.pose.position
        q = self.odom.pose.pose.orientation
        qw, qx, qy, qz = q.w, q.x, q.y, q.z
        r00 = 1.0 - 2.0 * (qy * qy + qz * qz)
        r01 = 2.0 * (qx * qy - qz * qw)
        r02 = 2.0 * (qx * qz + qy * qw)
        r10 = 2.0 * (qx * qy + qz * qw)
        r11 = 1.0 - 2.0 * (qx * qx + qz * qz)
        r12 = 2.0 * (qy * qz - qx * qw)
        r20 = 2.0 * (qx * qz - qy * qw)
        r21 = 2.0 * (qy * qz + qx * qw)
        r22 = 1.0 - 2.0 * (qx * qx + qy * qy)
        wx = r00 * x + r01 * y + r02 * z + p.x
        wy = r10 * x + r11 * y + r12 * z + p.y
        wz = r20 * x + r21 * y + r22 * z + p.z
        return wx, wy, wz

    def _world_to_grid(self, x: float, y: float) -> GridCell:
        r = self.cfg.map_resolution
        return int(round(x / r)), int(round(y / r))

    def _grid_to_world(self, gx: int, gy: int) -> Tuple[float, float]:
        r = self.cfg.map_resolution
        return gx * r, gy * r

    def _valid_obstacles(self) -> Set[GridCell]:
        if self.odom is None:
            return set()
        x, y, _ = self._odom_pos()
        c = self._world_to_grid(x, y)
        max_cell = int(self.cfg.planning_horizon / self.cfg.map_resolution)
        out: Set[GridCell] = set()
        for cell in self.occupancy_ts.keys():
            if abs(cell[0] - c[0]) <= max_cell and abs(cell[1] - c[1]) <= max_cell:
                out.add(cell)
        return out

    def _inflate_obstacles(self, obstacles: Set[GridCell]) -> Set[GridCell]:
        inf_cells = int(math.ceil(self.cfg.obstacle_inflation / self.cfg.map_resolution))
        out: Set[GridCell] = set()
        for ox, oy in obstacles:
            for dx in range(-inf_cells, inf_cells + 1):
                for dy in range(-inf_cells, inf_cells + 1):
                    if dx * dx + dy * dy <= inf_cells * inf_cells:
                        out.add((ox + dx, oy + dy))
        return out

    def _clear_around_start(self, blocked: Set[GridCell], start: GridCell) -> Set[GridCell]:
        clear_cells = int(math.ceil(self.cfg.start_clearance / self.cfg.map_resolution))
        out = set(blocked)
        for dx in range(-clear_cells, clear_cells + 1):
            for dy in range(-clear_cells, clear_cells + 1):
                if dx * dx + dy * dy <= clear_cells * clear_cells:
                    out.discard((start[0] + dx, start[1] + dy))
        return out

    def _purge_stale(self, now_t: float) -> None:
        stale = [k for k, t in self.occupancy_ts.items() if now_t - t > self.cfg.map_decay_sec]
        for k in stale:
            del self.occupancy_ts[k]

    def _astar(self, start: GridCell, goal: GridCell, blocked: Set[GridCell]) -> List[GridCell]:
        if start in blocked:
            blocked = set(blocked)
            blocked.discard(start)
        if goal in blocked:
            return []

        max_range = int(self.cfg.planning_horizon / self.cfg.map_resolution) + 2

        def in_bound(c: GridCell) -> bool:
            return abs(c[0] - start[0]) <= max_range and abs(c[1] - start[1]) <= max_range

        openset: List[Tuple[float, GridCell]] = []
        heapq.heappush(openset, (0.0, start))
        came_from: Dict[GridCell, GridCell] = {}
        g_score: Dict[GridCell, float] = {start: 0.0}
        visited: Set[GridCell] = set()
        best_node = start
        best_h = math.hypot(goal[0] - start[0], goal[1] - start[1])

        neigh = [(-1, -1), (-1, 0), (-1, 1), (0, -1), (0, 1), (1, -1), (1, 0), (1, 1)]
        while openset:
            _, cur = heapq.heappop(openset)
            if cur in visited:
                continue
            visited.add(cur)
            cur_h = math.hypot(goal[0] - cur[0], goal[1] - cur[1])
            if cur_h < best_h:
                best_h = cur_h
                best_node = cur
            if cur == goal:
                return self._reconstruct_path(came_from, cur)

            for dx, dy in neigh:
                nxt = (cur[0] + dx, cur[1] + dy)
                if nxt in blocked or not in_bound(nxt):
                    continue
                step = math.sqrt(2.0) if dx != 0 and dy != 0 else 1.0
                tentative = g_score[cur] + step
                if tentative < g_score.get(nxt, 1e18):
                    came_from[nxt] = cur
                    g_score[nxt] = tentative
                    h = math.hypot(goal[0] - nxt[0], goal[1] - nxt[1])
                    heapq.heappush(openset, (tentative + h, nxt))
        if best_node != start:
            return self._reconstruct_path(came_from, best_node)
        return []

    @staticmethod
    def _reconstruct_path(came_from: Dict[GridCell, GridCell], cur: GridCell) -> List[GridCell]:
        path = [cur]
        while cur in came_from:
            cur = came_from[cur]
            path.append(cur)
        path.reverse()
        return path

    @staticmethod
    def _smooth_path(path: List[Tuple[float, float]]) -> List[Tuple[float, float]]:
        if len(path) <= 2:
            return path
        out = [path[0]]
        for i in range(1, len(path) - 1):
            x0, y0 = out[-1]
            x1, y1 = path[i]
            x2, y2 = path[i + 1]
            v1 = (x1 - x0, y1 - y0)
            v2 = (x2 - x1, y2 - y1)
            if abs(v1[0] * v2[1] - v1[1] * v2[0]) > 1e-3:
                out.append(path[i])
        out.append(path[-1])
        return out

    @staticmethod
    def _lookahead_target(
        pos_xy: Tuple[float, float],
        path_xy: List[Tuple[float, float]],
        lookahead: float,
    ) -> Tuple[float, float]:
        px, py = pos_xy
        best_i = 0
        best_d = 1e18
        for i, (x, y) in enumerate(path_xy):
            d = (x - px) * (x - px) + (y - py) * (y - py)
            if d < best_d:
                best_d = d
                best_i = i
        travel = 0.0
        for i in range(best_i, len(path_xy) - 1):
            x0, y0 = path_xy[i]
            x1, y1 = path_xy[i + 1]
            seg = math.hypot(x1 - x0, y1 - y0)
            if travel + seg >= lookahead:
                ratio = (lookahead - travel) / max(seg, 1e-6)
                return x0 + ratio * (x1 - x0), y0 + ratio * (y1 - y0)
            travel += seg
        return path_xy[-1]

    @staticmethod
    def _iter_xyz(msg: PointCloud2) -> Iterable[Tuple[float, float, float]]:
        return point_cloud2.read_points(msg, field_names=("x", "y", "z"), skip_nans=True)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = SuperCompatPlanner()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
