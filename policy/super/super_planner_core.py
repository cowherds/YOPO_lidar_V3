"""SUPER SuperPlanner core (PlanFromRest / ReplanOnce) — Python adaptation."""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from enum import Enum, auto
from typing import List, Optional, Set, Tuple

from super_astar import GridAStar
from super_map import MapConfig, RollingOccupancyMap
from super_path_utils import path_delta, smooth_path

PathXY = List[Tuple[float, float]]


class PlanRetCode(Enum):
    SUCCESS = auto()
    FAILED = auto()
    NO_NEED = auto()
    EMER = auto()
    FINISH = auto()


@dataclass
class PlannerCoreConfig:
    map: MapConfig = field(default_factory=MapConfig)
    goal_tolerance: float = 0.8
    path_commit_delta_m: float = 0.8
    receding_horizon_m: float = 8.0


@dataclass
class PlanState:
    current_path: PathXY = field(default_factory=list)
    pending_path: Optional[PathXY] = None
    path_ready: bool = False
    goal_xy: Tuple[float, float] = (0.0, 0.0)
    goal_valid: bool = False
    connected_to_goal: bool = False


class SuperPlannerCore:
    """
    Port of SUPER/super_planner SuperPlanner planning front-end:
    - rolling occupancy map
    - inflated A* within planning horizon
    - goal/start snapping to nearest free cell
    - replan with path commit threshold
    - direct pursuit fallback (backup-lite)
    """

    def __init__(self, cfg: Optional[PlannerCoreConfig] = None) -> None:
        self.cfg = cfg or PlannerCoreConfig()
        self.map = RollingOccupancyMap(self.cfg.map)
        self.astar = GridAStar()
        self.state = PlanState()

    def set_goal(self, gx: float, gy: float) -> bool:
        blocked = self._blocked_set((gx, gy))
        snapped = self.map.nearest_free_xy(gx, gy, blocked)
        if snapped is None:
            self.state.goal_valid = False
            return False
        self.state.goal_xy = snapped
        self.state.goal_valid = True
        self.state.connected_to_goal = False
        return True

    def close_to_goal(self, sx: float, sy: float) -> bool:
        gx, gy = self.state.goal_xy
        return math.hypot(gx - sx, gy - sy) < self.cfg.goal_tolerance

    def plan_from_rest(self, sx: float, sy: float) -> PlanRetCode:
        if not self.state.goal_valid:
            return PlanRetCode.FAILED
        if self.close_to_goal(sx, sy):
            self.state.current_path = [(sx, sy)]
            self.state.path_ready = True
            self.state.connected_to_goal = True
            return PlanRetCode.FINISH

        blocked = self._blocked_set((sx, sy))
        start_free = self.map.nearest_free_xy(sx, sy, blocked)
        if start_free is None:
            return PlanRetCode.EMER
        sx, sy = start_free

        path = self._search_path(sx, sy)
        if not path:
            path = smooth_path([(sx, sy), self.state.goal_xy])
            if not path:
                return PlanRetCode.FAILED
            self.state.connected_to_goal = False
        else:
            self.state.connected_to_goal = path[-1] == self.state.goal_xy

        self.state.current_path = path
        self.state.path_ready = True
        self.state.pending_path = None
        return PlanRetCode.SUCCESS

    def replan_once(self, sx: float, sy: float, new_goal: bool) -> PlanRetCode:
        if not self.state.goal_valid:
            return PlanRetCode.FAILED
        if self.close_to_goal(sx, sy):
            self.state.connected_to_goal = True
            return PlanRetCode.FINISH

        if (
            not new_goal
            and self.state.path_ready
            and self.state.connected_to_goal
            and self.state.current_path
        ):
            return PlanRetCode.NO_NEED

        path = self._search_path(sx, sy)
        if not path:
            if self.state.path_ready and self.state.current_path:
                return PlanRetCode.EMER
            path = smooth_path([(sx, sy), self.state.goal_xy])
            if not path:
                return PlanRetCode.FAILED
            self.state.connected_to_goal = False
        else:
            self.state.connected_to_goal = path[-1] == self.state.goal_xy

        self._commit_pending(path)
        return PlanRetCode.SUCCESS if self.state.path_ready else PlanRetCode.FAILED

    def reset_path_on_new_goal(self) -> None:
        self.state.current_path = []
        self.state.pending_path = None
        self.state.path_ready = False
        self.state.connected_to_goal = False

    def _blocked_set(self, center_xy: Tuple[float, float]) -> Set[Tuple[int, int]]:
        raw = self.map.cells_in_horizon(center_xy)
        blocked = self.map.inflate(raw)
        start = self.map.world_to_grid(center_xy[0], center_xy[1])
        return self.map.clear_around(blocked, start)

    def _search_path(self, sx: float, sy: float) -> PathXY:
        gx, gy = self.state.goal_xy
        start = self.map.world_to_grid(sx, sy)
        goal = self.map.world_to_grid(gx, gy)
        blocked = self._blocked_set((sx, sy))
        max_cell = int(self.cfg.map.planning_horizon / self.cfg.map.resolution) + 2
        cells = self.astar.search(start, goal, blocked, max_cell)
        if not cells:
            return []
        return smooth_path([self.map.grid_to_world(c[0], c[1]) for c in cells])

    def _commit_pending(self, pending: PathXY) -> None:
        if not pending:
            return
        if not self.state.current_path:
            self.state.current_path = pending
            self.state.path_ready = True
            self.state.pending_path = None
            return
        if path_delta(self.state.current_path, pending) < self.cfg.path_commit_delta_m:
            self.state.pending_path = None
            return
        self.state.current_path = pending
        self.state.path_ready = True
        self.state.pending_path = None
