"""costmap 用的障礙處理（S02；決策 D17、D19；負責：B）：對應 diagrams/class_obstacles.puml、class_explore.puml（GoalSnapper） 的 common.obstacles。

雷射只看得到一個高度。底部比雷射切面寬的物體（模擬的角錐：切面 0.43 m、底面 0.60 m）要靠加寬避開；
垂直的牆不需要。只加寬「外框兩邊都不超過 max_size_m、且沒有碰到地圖邊界」的占據連通塊。
"""
from __future__ import annotations

import math

import numpy as np

from common.coverage import Grid

_OCCUPIED = 50


class ObstaclePadder:
    def __init__(self, max_size_m: float, pad_m: float) -> None:
        self.max_size_m = max_size_m
        self.pad_m = pad_m

    def _small_components(self, grid: Grid, min_cells: int = 1):
        """逐一回傳孤立小障礙（8 連通、邊長 ≤ max_size_m、不貼格網邊緣、至少 min_cells 格）的格子清單；牆壁與大結構不回傳。"""
        for cells, small in self._components(grid):
            if small and len(cells) >= min_cells:
                yield cells

    def _components(self, grid: Grid):
        """逐一回傳占據格的 8 連通塊（格子清單, 是否為小障礙：邊長 ≤ max_size_m 且不貼格網邊緣）。"""
        height, width = grid.data.shape
        occupied = grid.data >= _OCCUPIED
        visited = np.zeros_like(occupied)
        max_cells = self.max_size_m / grid.resolution_m
        for row, col in zip(*np.nonzero(occupied)):
            if visited[row, col]:
                continue
            visited[row, col] = True
            cells, stack = [], [(int(row), int(col))]
            while stack:
                r, c = stack.pop()
                cells.append((r, c))
                for nr in range(max(r - 1, 0), min(r + 2, height)):
                    for nc in range(max(c - 1, 0), min(c + 2, width)):
                        if occupied[nr, nc] and not visited[nr, nc]:
                            visited[nr, nc] = True
                            stack.append((nr, nc))
            rows, cols = zip(*cells)
            yield cells, not (max(rows) - min(rows) + 1 > max_cells or max(cols) - min(cols) + 1 > max_cells
                              or min(rows) == 0 or min(cols) == 0 or max(rows) == height - 1 or max(cols) == width - 1)

    def pad(self, grid: Grid) -> Grid:
        """回傳新的格網：小障礙周圍 pad_m 內的空地改為占據；未知與原本的占據不變。"""
        data = grid.data.copy()
        height, width = data.shape
        reach = int(self.pad_m / grid.resolution_m + 1e-6)
        offsets = [(dy, dx) for dy in range(-reach, reach + 1) for dx in range(-reach, reach + 1)
                   if math.hypot(dx, dy) * grid.resolution_m <= self.pad_m + 1e-6]
        for cells in self._small_components(grid):
            for r, c in cells:
                for dy, dx in offsets:
                    nr, nc = r + dy, c + dx
                    if 0 <= nr < height and 0 <= nc < width and 0 <= data[nr, nc] < _OCCUPIED:
                        data[nr, nc] = 100
        return Grid(data, grid.resolution_m, grid.origin_x_m, grid.origin_y_m)

    def halo(self, grid: Grid, core_radius_m: float, radius_m: float, peak: int, scaling: float,
             min_cells: int = 1, size_ref: Grid | None = None) -> Grid:
        """小障礙（牆壁不算）lethal 外的「高成本膨脹帶」（非 inscribed，D39）：離障礙 core_radius_m 內是 peak，
        往外依 peak×exp(−scaling×(距離−core_radius_m)) 衰減，超過 radius_m 為 0；值 1–98，不會觸發碰撞判定。
        少於 min_cells 格的連通塊（雷射雜點）不加。

        size_ref（與 grid 同幾何的雷射地圖）給了時，「是不是小障礙」改看雷射（D45）：grid 的連通塊裡有雷射占據格時，
        只要其中有一格屬於 size_ref 的大結構（牆）就不加，否則加，不管深度把連通塊加大到多大；連通塊裡沒有雷射格
        （只有深度看得到的低矮障礙）時照舊看它自己的大小。"""
        out = np.zeros_like(grid.data, dtype=np.int16)
        height, width = out.shape
        reach = int(radius_m / grid.resolution_m + 1e-6)
        peak = min(int(peak), 98)
        if size_ref is None:
            components = self._small_components(grid, min_cells)
        else:
            if size_ref.data.shape != grid.data.shape:
                raise ValueError("size_ref 要和 grid 同一個幾何（先 regrid）")
            laser_small = np.zeros(size_ref.data.shape, dtype=bool)
            laser_wall = np.zeros(size_ref.data.shape, dtype=bool)
            for cells, small in self._components(size_ref):
                rows, cols = zip(*cells)
                (laser_small if small else laser_wall)[rows, cols] = True
            components = []
            for cells, small in self._components(grid):
                if len(cells) < min_cells:
                    continue
                rows, cols = zip(*cells)
                if laser_wall[rows, cols].any():
                    continue
                if laser_small[rows, cols].any() or small:
                    components.append(cells)
        for cells in components:
            rows = np.array([c[0] for c in cells])
            cols = np.array([c[1] for c in cells])
            for dy in range(-reach, reach + 1):
                for dx in range(-reach, reach + 1):
                    dist = math.hypot(dx, dy) * grid.resolution_m
                    if dist > radius_m + 1e-9:
                        continue
                    value = peak if dist <= core_radius_m else int(round(peak * math.exp(-scaling * (dist - core_radius_m))))
                    if value < 1:
                        continue
                    r, c = rows + dy, cols + dx
                    inside = (r >= 0) & (r < height) & (c >= 0) & (c < width)
                    np.maximum.at(out, (r[inside], c[inside]), value)
        return Grid(out, grid.resolution_m, grid.origin_x_m, grid.origin_y_m)

    def regrid(self, grid: Grid, like: Grid) -> Grid:
        """把 grid 依世界座標對到 like 的幾何（解析度、原點、大小）上，最近鄰取樣；對不到的格為 0（D39）。
        膨脹帶要用 /team/padded_map 的幾何發布：StaticLayer 收到和主 costmap 幾何不同的地圖會把整張 costmap
        調整大小並清掉其他靜態層，幾何一致才不會互相清除。"""
        height, width = like.data.shape
        cols = np.arange(width)
        rows = np.arange(height)
        x = like.origin_x_m + (cols + 0.5) * like.resolution_m
        y = like.origin_y_m + (rows + 0.5) * like.resolution_m
        src_c = np.floor((x - grid.origin_x_m) / grid.resolution_m + 1e-9).astype(int)
        src_r = np.floor((y - grid.origin_y_m) / grid.resolution_m + 1e-9).astype(int)
        ok_c = (src_c >= 0) & (src_c < grid.data.shape[1])
        ok_r = (src_r >= 0) & (src_r < grid.data.shape[0])
        out = np.zeros((height, width), dtype=np.int16)
        if ok_c.any() and ok_r.any():
            out[np.ix_(ok_r, ok_c)] = grid.data[np.ix_(src_r[ok_r], src_c[ok_c])]
        return Grid(out, like.resolution_m, like.origin_x_m, like.origin_y_m)


class GoalSnapper:
    """把探索目標挪到最近的「可停靠格」：全域 costmap 已知、可通行，且離不可通行格至少 min_clearance_m。

    explore_lite 的邊界格是「緊鄰空地的未知格」，目標取這些未知格的平均位置，所以目標常落在未知或
    障礙旁（實車建圖 2026-12-15 run 3：三次規劃失敗的目標格在 costmap 的值是 100、99、-1）。
    Nav2 的 Lattice 規劃器對這種目標一律失敗。找不到離不可通行格 min_clearance_m 的格子時，退而求其次
    只要求可通行；半徑內都沒有就回 None，由呼叫端原樣轉發。
    """

    def __init__(self, min_clearance_m: float, max_radius_m: float, impassable: int = 99) -> None:
        self.min_clearance_m = min_clearance_m
        self.max_radius_m = max_radius_m
        self.impassable = impassable

    def snap(self, costmap: Grid, x: float, y: float) -> tuple[float, float] | None:
        """回傳（x, y）；本來就可停靠就原樣回傳。"""
        res = costmap.resolution_m
        height, width = costmap.data.shape
        row = int(math.floor((y - costmap.origin_y_m) / res))
        col = int(math.floor((x - costmap.origin_x_m) / res))
        reach = int(math.ceil(self.max_radius_m / res))
        clear = int(math.ceil(self.min_clearance_m / res))
        margin = reach + clear
        r0, r1 = max(row - margin, 0), min(row + margin + 1, height)
        c0, c1 = max(col - margin, 0), min(col + margin + 1, width)
        if r0 >= r1 or c0 >= c1:
            return None
        window = costmap.data[r0:r1, c0:c1]
        blocked = window >= self.impassable
        passable = (window >= 0) & ~blocked
        near = np.zeros(window.shape, dtype=bool)        # 離不可通行格不到 min_clearance_m
        by, bx = np.nonzero(blocked)
        for dy in range(-clear, clear + 1):
            for dx in range(-clear, clear + 1):
                if math.hypot(dx, dy) * res > self.min_clearance_m + 1e-6:
                    continue
                ny, nx = by + dy, bx + dx
                keep = (ny >= 0) & (ny < window.shape[0]) & (nx >= 0) & (nx < window.shape[1])
                near[ny[keep], nx[keep]] = True
        for ok in (passable & ~near, passable):
            ys, xs = np.nonzero(ok)
            wy, wx = ys + r0, xs + c0
            dist = np.hypot(wx - col, wy - row) * res
            within = dist <= self.max_radius_m + 1e-6
            if not within.any():
                continue
            if row - r0 >= 0 and col - c0 >= 0 and row < r1 and col < c1 and ok[row - r0, col - c0]:
                return x, y
            k = np.argmin(np.where(within, dist, np.inf))
            return (costmap.origin_x_m + (wx[k] + 0.5) * res, costmap.origin_y_m + (wy[k] + 0.5) * res)
        return None


class RotationGate:
    """車在轉的時候不收深度點雲（D47）。

    第七趟實車建圖（2026-12-21）：深度影像的時間戳比實際拍攝晚，車原地轉時用時間戳查 TF 投影，點會被轉歪
    （−0.6 rad/s 時偏 +2.5～+4.5°，左轉中位 −3.5°、最大 −10°）；單一延遲 τ 校正不了（每張最佳 τ 四分位 −8～+257 ms），
    所以改成擋掉：影像時間戳往前 settle_s 內只要有一筆 |角速度| ≥ max_angular_radps 就不收。
    max_angular_radps ≤ 0＝停用。最近 1 s 內沒有角速度資料時放行（等同沒有閘門），由呼叫端警告。
    """

    _STALE_S = 1.0

    def __init__(self, max_angular_radps: float, settle_s: float) -> None:
        if settle_s < 0:
            raise ValueError(f"settle_s 不可為負，收到 {settle_s}")
        self.max_angular_radps = max_angular_radps
        self.settle_s = settle_s
        self._samples: list[tuple[float, float]] = []

    def add(self, stamp_s: float, angular_radps: float) -> None:
        self._samples.append((stamp_s, abs(angular_radps)))
        keep_from = stamp_s - max(self.settle_s, self._STALE_S) - 1.0
        while self._samples and self._samples[0][0] < keep_from:
            self._samples.pop(0)

    def has_data(self, stamp_s: float) -> bool:
        return any(abs(t - stamp_s) <= self._STALE_S for t, _ in self._samples)

    def ok(self, stamp_s: float) -> bool:
        if self.max_angular_radps <= 0 or not self.has_data(stamp_s):
            return True
        return all(w < self.max_angular_radps for t, w in self._samples if stamp_s - self.settle_s <= t <= stamp_s)


class DepthMemory:
    """記住深度看到足夠多次的格子（map 座標），costmap 重置後可以再標回去（D17）。

    全域 costmap 在地圖尺寸改變或恢復行為清除時會忘掉所有標記，而低矮障礙只有深度相機近距離看得到。
    同一格要在 min_hits 個「相隔至少 min_interval_s」的影格看到才算；記住後不再移除。
    給了相機位姿（x、y、yaw）時，兩次計數之間位姿還要變動至少 min_move_m 或 min_turn_rad（D41）：靜止的車重複看到
    同一個假訊號（第四趟實車建圖的深度飛點）不會湊滿次數，要從不同位置也看到才算；min_move_m、min_turn_rad 為 0 即停用。
    """

    def __init__(self, resolution_m: float, min_hits: int, min_interval_s: float,
                 min_move_m: float = 0.0, min_turn_rad: float = 0.0, clear_min_misses: int = 0,
                 clear_heights_m: tuple[float, ...] = (0.07, 0.16), clear_angle_rad: float = math.radians(2.0),
                 clear_margin_m: float = 0.12, clear_min_beyond: int = 3,
                 clear_min_range_m: float = 0.3, clear_max_range_m: float = 2.0) -> None:
        self.resolution_m = resolution_m
        self.min_hits = min_hits
        self.min_interval_s = min_interval_s
        self.min_move_m = min_move_m
        self.min_turn_rad = min_turn_rad
        # 清除（D43）：clear_min_misses 為 0 即停用
        self.clear_min_misses = clear_min_misses
        self.clear_heights_m = clear_heights_m
        self.clear_angle_rad = clear_angle_rad
        self.clear_margin_m = clear_margin_m
        self.clear_min_beyond = clear_min_beyond
        self.clear_min_range_m = clear_min_range_m
        self.clear_max_range_m = clear_max_range_m
        self._misses: dict[tuple[int, int], tuple[int, float]] = {}      # 格 → (連續「看穿了」的次數, 上次計數時間)
        # 格 → (次數, 上次計數時間, 上次計數時的位姿)
        self._hits: dict[tuple[int, int], tuple[int, float, tuple[float, float, float] | None]] = {}

    def _moved(self, last: tuple[float, float, float] | None, pose: tuple[float, float, float] | None) -> bool:
        if (self.min_move_m <= 0 and self.min_turn_rad <= 0) or last is None or pose is None:
            return True
        turn = abs(math.remainder(pose[2] - last[2], math.tau))
        return math.hypot(pose[0] - last[0], pose[1] - last[1]) >= self.min_move_m or turn >= self.min_turn_rad

    def add(self, points_xy: np.ndarray, stamp_s: float, pose: tuple[float, float, float] | None = None) -> None:
        """加入一個影格的障礙點（N×2，map 座標，公尺）；同一格同一影格只算一次。pose＝相機 (x, y, yaw)。"""
        cells = np.unique(np.floor(points_xy / self.resolution_m).astype(int), axis=0)
        for cell in map(tuple, cells):
            hits, last_s, last_pose = self._hits.get(cell, (0, -math.inf, None))
            if stamp_s - last_s >= self.min_interval_s and self._moved(last_pose, pose):
                self._hits[cell] = (hits + 1, stamp_s, pose)

    def clear_seen(self, origin_xyz: np.ndarray, points_xyz: np.ndarray, stamp_s: float) -> int:
        """清掉被「看穿」的記憶格（D43）；回傳這次移除的格數。points_xyz 是這個影格的所有深度點（N×3，不分高度，
        和記憶同一個座標），origin_xyz 是相機在該座標的位置。

        記憶只增不減時，SLAM 修正留下的舊的一批、已經被搬走的物體都清不掉。對每個已確認的格，朝它（在 clear_heights_m 的
        每個高度）看過去，取視線上（夾角 ≤ clear_angle_rad）的深度點：
        - 有點落在格的距離 ±clear_margin_m 內＝還在，連續次數歸零；
        - 沒有點在格前面（擋住視線）、而且格後面至少有 clear_min_beyond 個點（視線穿過去打到更遠處）＝這次看穿了；
          連續 clear_min_misses 次（相隔至少 min_interval_s）才移除，所有高度都看穿才算；
        - 其他（沒有點、被擋住、格不在距離範圍）不算證據，什麼都不動。
        """
        if self.clear_min_misses <= 0 or not len(points_xyz):
            return 0
        keys = [cell for cell, (hits, _, _) in self._hits.items() if hits >= self.min_hits]
        if not keys:
            return 0
        origin = np.asarray(origin_xyz, dtype=float)
        centers = (np.array(keys, dtype=float) + 0.5) * self.resolution_m
        rays = points_xyz.astype(float) - origin
        rho = np.linalg.norm(rays, axis=1)
        valid = rho > 1e-6
        rays, rho = rays[valid] / rho[valid, None], rho[valid]
        cos_tol = math.cos(self.clear_angle_rad)
        n = len(keys)
        hit = np.zeros(n, bool)
        free_all = np.ones(n, bool)
        in_range = np.ones(n, bool)
        for height in self.clear_heights_m:
            target = np.column_stack([centers, np.full(n, height)]) - origin
            dist = np.linalg.norm(target, axis=1)
            in_range &= (dist >= self.clear_min_range_m) & (dist <= self.clear_max_range_m)
            unit = target / np.maximum(dist, 1e-6)[:, None]
            for lo in range(0, n, 256):
                block = slice(lo, min(n, lo + 256))
                cone = (unit[block] @ rays.T) >= cos_tol                          # K×N：視線上的點
                near = np.abs(rho[None, :] - dist[block, None]) <= self.clear_margin_m
                front = rho[None, :] < dist[block, None] - self.clear_margin_m
                behind = rho[None, :] > dist[block, None] + self.clear_margin_m
                hit[block] |= (cone & near).any(axis=1)
                free_all[block] &= (~(cone & front).any(axis=1)) & ((cone & behind).sum(axis=1) >= self.clear_min_beyond)
        removed = 0
        for i, cell in enumerate(keys):
            if not in_range[i]:
                continue
            if hit[i]:
                self._misses.pop(cell, None)
            elif free_all[i]:
                count, last_s = self._misses.get(cell, (0, -math.inf))
                if stamp_s - last_s >= self.min_interval_s:
                    count += 1
                    self._misses[cell] = (count, stamp_s)
                    if count >= self.clear_min_misses:
                        self._hits.pop(cell, None)
                        self._misses.pop(cell, None)
                        removed += 1
        return removed

    def confirmed(self) -> np.ndarray:
        """記住的格子中心（M×2，公尺）。"""
        cells = [cell for cell, (hits, _, _) in self._hits.items() if hits >= self.min_hits]
        return (np.array(cells, dtype=float).reshape(-1, 2) + 0.5) * self.resolution_m

    def merge(self, grid: Grid) -> Grid:
        """回傳新的格網：記住的格子改為占據（格網外的忽略），其他不變。"""
        data = grid.data.copy()
        cells = np.floor((self.confirmed() - (grid.origin_x_m, grid.origin_y_m)) / grid.resolution_m).astype(int)
        col, row = cells[:, 0], cells[:, 1]
        inside = (col >= 0) & (col < data.shape[1]) & (row >= 0) & (row < data.shape[0])
        data[row[inside], col[inside]] = 100
        return Grid(data, grid.resolution_m, grid.origin_x_m, grid.origin_y_m)

    def window(self, center_x_m: float, center_y_m: float, half_size_m: float) -> Grid:
        """以 (center_x_m, center_y_m) 為中心、邊長 2×half_size_m 的占據格網（D44）：記住的格子為 100，其餘 0。

        給局部 costmap 的取代式層（StaticLayer）：每次整張取代，不累積，所以記憶的座標對應改變（SLAM 修正）後
        舊位置不會殘留。格網對齊 resolution_m 的整數倍，格子與 add() 的格子完全重合；沒有記憶時回傳全 0。
        """
        res = self.resolution_m
        col0 = math.floor((center_x_m - half_size_m) / res)
        row0 = math.floor((center_y_m - half_size_m) / res)
        size = max(1, math.ceil(2.0 * half_size_m / res))
        data = np.zeros((size, size), dtype=np.int8)
        for (col, row), (hits, _, _) in self._hits.items():
            if hits >= self.min_hits and 0 <= col - col0 < size and 0 <= row - row0 < size:
                data[row - row0, col - col0] = 100
        return Grid(data, res, col0 * res, row0 * res)


class FlyingPixelFilter:
    """深度圖的飛點濾除（D41）。

    深度相機在深度不連續處（物體邊緣對遠處背景）會內插出介於前景與背景之間的假深度，反投影後是浮在空中、
    實體不存在的點。第四趟實車建圖（2026-12-19）：金字塔旁遠處暗色背景的邊緣，靜止的車每 0.5 s 左右就看到
    幾十個這樣的像素，3 次就被深度記憶確認成障礙，而且記憶不移除。
    做法：每個有效像素看 window×window 鄰域內有效像素的深度極差，超過 max(abs_m, rel×深度) 就不要（邊緣的真點也會
    被削掉約 window//2 個像素，物體內部不受影響）。無效像素（NaN、≤ 0）不算深度跳變，只是自己被濾掉。
    """

    def __init__(self, window: int, abs_m: float, rel: float) -> None:
        if window < 3 or window % 2 == 0:
            raise ValueError(f"window 必須是 ≥ 3 的奇數，收到 {window}")
        self.window = window
        self.abs_m = abs_m
        self.rel = rel

    def keep(self, depth_m: np.ndarray) -> np.ndarray:
        """depth_m：H×W 深度（m），NaN 或 ≤ 0 是無效。回傳同形狀的布林遮罩：True＝保留。"""
        depth = np.asarray(depth_m, dtype=np.float32)
        valid = np.isfinite(depth) & (depth > 0)
        low = np.where(valid, depth, np.inf).astype(np.float32)
        high = np.where(valid, depth, -np.inf).astype(np.float32)
        r = self.window // 2
        height, width = depth.shape
        pad_low = np.pad(low, r, constant_values=np.inf)
        pad_high = np.pad(high, r, constant_values=-np.inf)
        nearest = low.copy()
        farthest = high.copy()
        for dy in range(self.window):
            for dx in range(self.window):
                if dy == r and dx == r:
                    continue
                np.minimum(nearest, pad_low[dy:dy + height, dx:dx + width], out=nearest)
                np.maximum(farthest, pad_high[dy:dy + height, dx:dx + width], out=farthest)
        with np.errstate(invalid="ignore"):
            jump = farthest - nearest
            limit = np.maximum(self.abs_m, self.rel * depth)
            return valid & (jump <= limit)


class SelfFilter:
    """車體座標（x 向前、y 向左、z 向上，m）框內的深度點是自己的爪子（D27）。

    框只對伸出的 HOME 姿勢有效；框內的真障礙也會被濾掉。
    """

    def __init__(self, min_x_m: float, max_x_m: float, half_width_m: float, max_z_m: float) -> None:
        self.min_x_m = min_x_m
        self.max_x_m = max_x_m
        self.half_width_m = half_width_m
        self.max_z_m = max_z_m

    def keep(self, points: np.ndarray) -> np.ndarray:
        """N×3 點中要保留的遮罩。"""
        x, y, z = np.asarray(points, dtype=float).T
        return ~((x >= self.min_x_m) & (x <= self.max_x_m) & (np.abs(y) <= self.half_width_m)
                 & (z <= self.max_z_m))
