"""2D grid A* (SUPER path_search/astar 2D slice at cruise height)."""

from __future__ import annotations

import heapq
import math
from typing import Dict, List, Set, Tuple

GridCell = Tuple[int, int]


class GridAStar:
    NEIGH = [(-1, -1), (-1, 0), (-1, 1), (0, -1), (0, 1), (1, -1), (1, 0), (1, 1)]

    def search(
        self,
        start: GridCell,
        goal: GridCell,
        blocked: Set[GridCell],
        max_range_cells: int,
    ) -> List[GridCell]:
        if start in blocked:
            blocked = set(blocked)
            blocked.discard(start)
        if goal in blocked:
            return []

        def in_bound(c: GridCell) -> bool:
            return (
                abs(c[0] - start[0]) <= max_range_cells
                and abs(c[1] - start[1]) <= max_range_cells
            )

        openset: List[Tuple[float, GridCell]] = []
        heapq.heappush(openset, (0.0, start))
        came_from: Dict[GridCell, GridCell] = {}
        g_score: Dict[GridCell, float] = {start: 0.0}
        visited: Set[GridCell] = set()
        best_node = start
        best_h = math.hypot(goal[0] - start[0], goal[1] - start[1])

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
                return self._reconstruct(came_from, cur)

            for dx, dy in self.NEIGH:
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
            return self._reconstruct(came_from, best_node)
        return []

    @staticmethod
    def _reconstruct(came_from: Dict[GridCell, GridCell], cur: GridCell) -> List[GridCell]:
        path = [cur]
        while cur in came_from:
            cur = came_from[cur]
            path.append(cur)
        path.reverse()
        return path
