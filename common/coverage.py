"""探索後巡邏的目標挑選（S02；負責：B）：對應 diagrams/class_coverage.puml 的 common.coverage。

「看過」＝相機在某個位姿朝向它（水平視角 fov_rad 內）、距離在 view_min_m～view_radius_m、中間沒有占據或
未知格擋住視線（D23）；車壓過的地面（driven_radius_m 內）也算。
雷射在小場地裡幾步就能把地圖填滿，但相機沒有近看過、障礙物背面也沒掃到，所以不能只看地圖。
另外，「空地直接接到未知」代表障礙物有一面還沒掃到（掃到的話那裡會是占據格）；
這種面要有一個走過的位置從正面看過它，才算處理過。
"""
from __future__ import annotations

import math
from collections.abc import Callable
from dataclasses import dataclass

import numpy as np

from common.types import Pose2D

_FREE_BELOW = 50        # 占據機率低於此值且非未知（-1）才算空地
_RAYS = 720
_NEAR_M = 0.1           # 車身所在的這段不檢查遮擋
_VIEW_SPACING_M = 0.1   # 走過的位置相距不到這個值就不重複記
_MIN_TRAVEL_M = 0.2     # 目標至少離目前位置這麼遠
_SKIP_RADIUS_M = 0.25   # 試過的目標附近不再選
_FRONT_COS = 0.5        # 視線與面法向夾角小於 60° 才算從正面看
_SNAP_M = 0.25          # 沿牆航點不能開時，最多往旁邊移這麼遠
_VIEW_YAW_RAD = math.radians(20)   # 同一位置朝向差不到這個值就不重複記
_HEADINGS = np.linspace(-math.pi, math.pi, 24, endpoint=False)   # 候選朝向


@dataclass
class Grid:
    """占據格網（同 nav_msgs/OccupancyGrid）：data[row=y, col=x]，-1 未知、0–100。"""

    data: np.ndarray
    resolution_m: float
    origin_x_m: float
    origin_y_m: float


class CoveragePlanner:
    def __init__(self, view_radius_m: float, min_gain_m2: float,
                 candidate_spacing_m: float, max_cost: int, min_face_cells: int,
                 fov_rad: float = 2.0 * math.pi, view_min_m: float = 0.0, driven_radius_m: float = 0.0,
                 visited_radius_m: float = 0.0, visited_weight: float = 1.0, avoid_radius_m: float = 0.0) -> None:
        self.view_radius_m = view_radius_m
        self.min_gain_m2 = min_gain_m2
        self.candidate_spacing_m = candidate_spacing_m
        self.max_cost = max_cost
        self.min_face_cells = min_face_cells
        self.fov_rad = fov_rad
        self.view_min_m = view_min_m
        self.driven_radius_m = driven_radius_m
        self.visited_radius_m = visited_radius_m
        self.visited_weight = visited_weight
        self.avoid_radius_m = avoid_radius_m
        self._views: list[tuple[float, float, float | None]] = []   # (x, y, 朝向)；朝向 None 表示四面都看
        self._visits: list[tuple[float, float]] = []
        self._skipped: list[tuple[float, float]] = []
        self._avoided: list[tuple[float, float]] = []      # 失敗或剛停過的位置：avoid_radius_m 內不選候選（D38）
        self._stuck_count = 0
        # 視線結果只跟地圖與相機位姿有關：任務中地圖不變而視角一直累積，不快取的話耗時跟著成長
        self._cache_map: Grid | None = None
        self._cache: dict[tuple, np.ndarray] = {}
        angles = np.linspace(0.0, 2.0 * math.pi, _RAYS, endpoint=False)
        self._cos = np.cos(angles)[:, None]
        self._sin = np.sin(angles)[:, None]

    def add_view(self, x_m: float, y_m: float, yaw_rad: float | None = None) -> None:
        """記下相機的一個位姿。"""
        for x, y, yaw in self._views:
            if (math.hypot(x_m - x, y_m - y) < _VIEW_SPACING_M and
                    (yaw is None if yaw_rad is None else
                     yaw is not None and abs(math.remainder(yaw_rad - yaw, math.tau)) < _VIEW_YAW_RAD)):
                return
        self._views.append((x_m, y_m, yaw_rad))

    def add_visit(self, x_m: float, y_m: float) -> None:
        """記下車走過的位置。"""
        if all(math.hypot(x_m - x, y_m - y) >= _VIEW_SPACING_M for x, y in self._visits):
            self._visits.append((x_m, y_m))

    def uncovered_m2(self, free_map: Grid) -> float:
        return float(self._uncovered(free_map).sum()) * free_map.resolution_m ** 2

    def candidates(self, free_map: Grid, cost_map: Grid, x_m: float,
                   y_m: float) -> list[tuple[float, Pose2D]]:
        """值得去的可開空地 (收穫 m², 目標)，依「收穫÷(1＋直線距離)」由大到小；實際路徑交給 PathRanking。"""
        uncovered = self._uncovered(free_map)
        faces, normals = self._pending_faces(free_map)
        height, width = free_map.data.shape
        step = max(1, int(round(self.candidate_spacing_m / free_map.resolution_m)))
        found: list[tuple[float, float, Pose2D]] = []
        for row in range(step // 2, height, step):
            for col in range(step // 2, width, step):
                if not 0 <= free_map.data[row, col] < _FREE_BELOW:
                    continue
                gx = free_map.origin_x_m + (col + 0.5) * free_map.resolution_m
                gy = free_map.origin_y_m + (row + 0.5) * free_map.resolution_m
                distance = math.hypot(gx - x_m, gy - y_m)
                if distance < _MIN_TRAVEL_M or not self._drivable(cost_map, gx, gy):
                    continue
                if any(math.hypot(gx - sx, gy - sy) < _SKIP_RADIUS_M for sx, sy in self._skipped):
                    continue
                if any(math.hypot(gx - ax, gy - ay) < self.avoid_radius_m for ax, ay in self._avoided):
                    continue
                gain, face_count, heading = self._best_heading(free_map, uncovered, faces, normals, gx, gy)
                if gain < self.min_gain_m2 and face_count < self.min_face_cells:
                    continue
                # 一格未掃描面（約 5 cm 寬）當作 0.05 m² 的收穫，讓它不會被大片空地完全蓋過
                value = gain + 0.05 * face_count
                if any(math.hypot(gx - vx, gy - vy) < self.visited_radius_m for vx, vy in self._visits):
                    value *= self.visited_weight     # 沒去過的地方優先
                found.append((value / (1.0 + distance), value, Pose2D(gx, gy, heading)))
        found.sort(key=lambda item: -item[0])
        return [(value, goal) for _, value, goal in found]

    def _best_heading(self, free_map: Grid, uncovered: np.ndarray, faces, normals: np.ndarray,
                      x_m: float, y_m: float) -> tuple[float, int, float]:
        """在 (x_m, y_m) 朝哪裡看收穫最多：(看得到的未看過面積, 未掃描面格數, 朝向)。"""
        visible = self._visible(free_map, x_m, y_m)
        res = free_map.resolution_m
        face_seen = visible[faces[0], faces[1]] & self._in_front(free_map, faces, normals, x_m, y_m)
        rows, cols = np.nonzero(visible & uncovered)
        rows = np.concatenate([rows, faces[0][face_seen]])
        cols = np.concatenate([cols, faces[1][face_seen]])
        is_face = np.arange(len(rows)) >= len(rows) - int(face_seen.sum())
        dx = free_map.origin_x_m + (cols + 0.5) * res - x_m
        dy = free_map.origin_y_m + (rows + 0.5) * res - y_m
        far = np.hypot(dx, dy) >= self.view_min_m
        bearing, is_face = np.arctan2(dy, dx)[far], is_face[far]
        inside = np.cos(bearing[None, :] - _HEADINGS[:, None]) >= math.cos(min(self.fov_rad / 2, math.pi)) - 1e-9
        cells = (inside & ~is_face).sum(axis=1)
        face_cells = (inside & is_face).sum(axis=1)
        k = int(np.argmax(cells * res ** 2 + 0.05 * face_cells))
        return float(cells[k]) * res ** 2, int(face_cells[k]), float(_HEADINGS[k])

    def skip(self, goal: Pose2D) -> None:
        """試過的目標（到了或到不了）不再選。"""
        self._skipped.append((goal.x, goal.y))
        self._stuck_count = 0

    def avoid(self, x_m: float, y_m: float) -> None:
        """這個位置附近（avoid_radius_m 內）不再選候選：放棄的目標、或探索結束時車停的位置（D38）。"""
        self._avoided.append((x_m, y_m))

    def fail(self, goal: Pose2D, car_stuck: bool, max_retries: int) -> bool:
        """目標失敗。車自己卡住（沒動就失敗）不是目標的錯：前 max_retries 次保留，回傳 True。放棄時附近也不再選（avoid）。"""
        if car_stuck and self._stuck_count < max_retries:
            self._stuck_count += 1
            return True
        self.skip(goal)
        self.avoid(goal.x, goal.y)
        return False

    def perimeter_goals(self, free_map: Grid, cost_map: Grid, wall_offset_m: float, spacing_m: float,
                        x_m: float, y_m: float) -> list[Pose2D]:
        """沿四面牆內側繞一圈的航點（首尾同一點），從離 (x_m, y_m) 最近的點開始，車頭朝下一點。

        外框取空地座標的第 1–99 百分位再內縮 wall_offset_m，假設牆大致平行地圖座標軸。
        不能開的航點往旁邊找，找不到就略過。
        """
        free = (free_map.data >= 0) & (free_map.data < _FREE_BELOW)
        rows, cols = np.nonzero(free)
        if len(rows) == 0:
            return []
        res = free_map.resolution_m
        xs = free_map.origin_x_m + (cols + 0.5) * res
        ys = free_map.origin_y_m + (rows + 0.5) * res
        x0, x1 = np.percentile(xs, [1, 99]) + (wall_offset_m, -wall_offset_m)
        y0, y1 = np.percentile(ys, [1, 99]) + (wall_offset_m, -wall_offset_m)
        if x1 <= x0 or y1 <= y0:
            return []
        drivable = np.array([self._drivable(cost_map, x, y) for x, y in zip(xs, ys)])
        xs, ys = xs[drivable], ys[drivable]
        if len(xs) == 0:
            return []
        corners = [(x0, y0), (x1, y0), (x1, y1), (x0, y1), (x0, y0)]
        points: list[tuple[float, float]] = []
        for (ax, ay), (bx, by) in zip(corners, corners[1:]):
            count = max(1, int(math.ceil(math.hypot(bx - ax, by - ay) / spacing_m)))
            for i in range(count):
                tx, ty = ax + (bx - ax) * i / count, ay + (by - ay) * i / count
                distance = np.hypot(xs - tx, ys - ty)
                k = int(distance.argmin())
                point = (float(xs[k]), float(ys[k]))
                if distance[k] <= _SNAP_M and all(math.dist(point, p) >= spacing_m / 2 for p in points):
                    points.append(point)
        if len(points) < 2:
            return []
        start = min(range(len(points)), key=lambda i: math.dist(points[i], (x_m, y_m)))
        loop = points[start:] + points[:start] + [points[start]]
        goals = [Pose2D(a[0], a[1], math.atan2(b[1] - a[1], b[0] - a[0])) for a, b in zip(loop, loop[1:])]
        goals.append(Pose2D(loop[-1][0], loop[-1][1], goals[-1].yaw))
        return goals

    def _pending_faces(self, free_map: Grid) -> tuple[tuple[np.ndarray, np.ndarray], np.ndarray]:
        """還沒被正面看過的「空地接未知」格子，與各格由未知指向空地的方向。"""
        free = (free_map.data >= 0) & (free_map.data < _FREE_BELOW)
        unknown = np.pad(free_map.data < 0, 1)
        height, width = free_map.data.shape
        normal_x = np.zeros((height, width))
        normal_y = np.zeros((height, width))
        touching = np.zeros((height, width), dtype=bool)
        for dy in (-1, 0, 1):
            for dx in (-1, 0, 1):
                neighbour = unknown[1 + dy:1 + dy + height, 1 + dx:1 + dx + width]
                normal_x -= dx * neighbour
                normal_y -= dy * neighbour
                if abs(dx) + abs(dy) == 1:
                    touching |= neighbour
        rows, cols = np.nonzero(free & touching)
        normals = np.stack([normal_x[rows, cols], normal_y[rows, cols]], axis=1)
        pending = np.ones(len(rows), dtype=bool)
        for x, y, yaw in self._views:
            seen = self._visible(free_map, x, y, yaw)[rows, cols]
            pending &= ~(seen & self._in_front(free_map, (rows, cols), normals, x, y))
        return (rows[pending], cols[pending]), normals[pending]

    def _in_front(self, free_map: Grid, cells: tuple[np.ndarray, np.ndarray], normals: np.ndarray,
                  x_m: float, y_m: float) -> np.ndarray:
        rows, cols = cells
        dx = x_m - (free_map.origin_x_m + (cols + 0.5) * free_map.resolution_m)
        dy = y_m - (free_map.origin_y_m + (rows + 0.5) * free_map.resolution_m)
        length = np.hypot(dx, dy) * np.hypot(normals[:, 0], normals[:, 1])
        return dx * normals[:, 0] + dy * normals[:, 1] > _FRONT_COS * np.maximum(length, 1e-9)

    def _drivable(self, cost_map: Grid, x_m: float, y_m: float) -> bool:
        col = int(math.floor((x_m - cost_map.origin_x_m) / cost_map.resolution_m))
        row = int(math.floor((y_m - cost_map.origin_y_m) / cost_map.resolution_m))
        height, width = cost_map.data.shape
        return 0 <= row < height and 0 <= col < width and 0 <= cost_map.data[row, col] <= self.max_cost

    def _uncovered(self, free_map: Grid) -> np.ndarray:
        free = (free_map.data >= 0) & (free_map.data < _FREE_BELOW)
        for x, y, yaw in self._views:
            free &= ~self._visible(free_map, x, y, yaw)
        if self.driven_radius_m > 0.0 and self._visits:
            res = free_map.resolution_m
            xs = free_map.origin_x_m + (np.arange(free.shape[1]) + 0.5) * res
            ys = free_map.origin_y_m + (np.arange(free.shape[0]) + 0.5) * res
            for x, y in self._visits:
                free &= np.hypot(xs[None, :] - x, ys[:, None] - y) > self.driven_radius_m
        return free

    def _visible(self, free_map: Grid, x_m: float, y_m: float, yaw_rad: float | None = None) -> np.ndarray:
        """沒被擋住的格子；給 yaw_rad 時只算相機看得到的扇形（視角與最近距離）。結果有快取，不可改寫。"""
        if free_map is not self._cache_map:
            self._cache_map, self._cache = free_map, {}
        key = (x_m, y_m, yaw_rad, self.fov_rad, self.view_min_m)
        visible = self._cache.get(key)
        if visible is None:
            visible = self._cache[key] = self._raycast(free_map, x_m, y_m, yaw_rad)
        return visible

    def _raycast(self, free_map: Grid, x_m: float, y_m: float, yaw_rad: float | None) -> np.ndarray:
        res = free_map.resolution_m
        height, width = free_map.data.shape
        distance = np.arange(0.0, self.view_radius_m + res / 4, res / 2)
        cols = np.floor((x_m + self._cos * distance - free_map.origin_x_m) / res).astype(int)
        rows = np.floor((y_m + self._sin * distance - free_map.origin_y_m) / res).astype(int)
        inside = (cols >= 0) & (cols < width) & (rows >= 0) & (rows < height)
        values = free_map.data[np.clip(rows, 0, height - 1), np.clip(cols, 0, width - 1)]
        clear = inside & (((values >= 0) & (values < _FREE_BELOW)) | (distance < _NEAR_M))
        seen = np.logical_and.accumulate(clear, axis=1) & inside
        if yaw_rad is not None:
            facing = self._cos * math.cos(yaw_rad) + self._sin * math.sin(yaw_rad)
            seen &= (facing >= math.cos(min(self.fov_rad / 2, math.pi)) - 1e-9) & (distance >= self.view_min_m)
        visible = np.zeros((height, width), dtype=bool)
        visible[rows[seen], cols[seen]] = True
        return visible


class PathRanking:
    """依實際路徑長度挑目標：分數＝收穫÷(1＋路徑長)。

    路徑不會比直線短，所以直線分數是上限：照上限由大到小問，剩下的上限贏不了目前最好的就停。
    使用方式：goal 不是 None 時查它的路徑長度，用 report 回報（沒有路回報 None）。
    """

    def __init__(self, candidates: list[tuple[float, Pose2D]], x_m: float, y_m: float) -> None:
        self._queue = [(value / (1.0 + math.hypot(goal.x - x_m, goal.y - y_m)), value, goal)
                       for value, goal in candidates]
        self._queue.sort(key=lambda item: item[0])      # 最大的在尾端
        self._from = (x_m, y_m)
        self._best_score = 0.0
        self.best: Pose2D | None = None
        self.no_path = 0
        self.goal: Pose2D | None = None     # 下一個要查路徑長度的候選
        self._advance()

    def _advance(self) -> None:
        """剩下的上限贏不了目前最好的就不再查。"""
        more = bool(self._queue) and self._queue[-1][0] > self._best_score
        self.goal = self._queue[-1][2] if more else None

    def report(self, length_m: float | None) -> None:
        _, value, goal = self._queue.pop()
        if length_m is None:
            self.no_path += 1
            self._advance()
            return
        straight = math.hypot(goal.x - self._from[0], goal.y - self._from[1])
        score = value / (1.0 + max(length_m, straight))
        if score > self._best_score:
            self.best, self._best_score = goal, score
        self._advance()


class NoPathError(RuntimeError):
    """還有值得看的地方，但問到的路徑都到不了（車卡住、規劃器還沒啟用、查詢逾時）。不是「看完了」。"""


class CoverageSearch:
    """任務中的搜尋（S23）：下一個該去看哪裡，取代人工填的視點。

    地圖與相機位姿由呼叫端餵進來；路徑長度也由呼叫端查（例如 Nav2 的 ComputePathToPose）。
    """

    def __init__(self, planner: CoveragePlanner, max_no_path: int = 20) -> None:
        """max_no_path：一條路都還沒找到時，最多查這麼多個候選就放棄（查詢會卡住呼叫端）。"""
        self._planner = planner
        self._max_no_path = max_no_path
        self._maps: tuple[Grid, Grid] | None = None
        self._camera_seen = False

    @property
    def ready(self) -> bool:
        """地圖、costmap 與至少一個相機位姿都到了。"""
        return self._maps is not None and self._camera_seen

    def update_maps(self, free_map: Grid, cost_map: Grid) -> None:
        self._maps = (free_map, cost_map)

    def set_fov(self, fov_rad: float) -> None:
        """相機水平視角（由 camera_info 算）。"""
        self._planner.fov_rad = fov_rad

    def observe(self, car: Pose2D, camera: Pose2D | None) -> None:
        """記下車與相機目前在 map 的位姿；還沒有相機 TF 時 camera 給 None。"""
        self._planner.add_visit(car.x, car.y)
        if camera is not None:
            self._planner.add_view(camera.x, camera.y, camera.yaw)
            self._camera_seen = True

    def next_goal(self, pose: Pose2D, path_length: Callable[[Pose2D], float | None]) -> Pose2D | None:
        """「收穫÷(1＋路徑長)」最高的目標；None 表示沒有值得再看的地方。

        path_length(goal) 回傳從目前位置規劃到 goal 的路徑長（m），沒有路回 None。
        """
        if not self.ready:
            # 不能回 None：呼叫端會當成「整個場地都看過了」。沒有相機位姿時給目標，等於沒在記看過哪裡
            raise RuntimeError("還沒有地圖、costmap 或相機位姿（檢查 camera_info 與相機 TF）")
        ranking = PathRanking(self._planner.candidates(*self._maps, pose.x, pose.y), pose.x, pose.y)
        while ranking.goal is not None:
            if ranking.best is None and ranking.no_path >= self._max_no_path:
                break
            ranking.report(path_length(ranking.goal))
        if ranking.best is None and ranking.no_path:
            raise NoPathError(f"{ranking.no_path} 個候選都規劃不到路徑")
        return ranking.best

    def done(self, goal: Pose2D) -> None:
        """到了的目標，之後不再給。"""
        self._planner.skip(goal)

    def fail(self, goal: Pose2D, car_stuck: bool, max_retries: int) -> bool:
        """到不了的目標。車自己卡住不是目標的錯：前 max_retries 次保留並回 True。"""
        return self._planner.fail(goal, car_stuck, max_retries)

