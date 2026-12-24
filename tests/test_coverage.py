"""CoveragePlanner：挑「還沒近距離看過」的空地（S02）。"""
import math
import unittest

import numpy as np

from common.coverage import CoveragePlanner, CoverageSearch, Grid, NoPathError, PathRanking
from common.types import Pose2D

RES = 0.05


def first(p: CoveragePlanner, free: Grid, cost: Grid, x: float, y: float):
    """直線距離排名第一的候選（還沒問規劃器之前）。"""
    found = p.candidates(free, cost, x, y)
    return found[0][1] if found else None


def room(size_m: float = 3.0, block=None) -> Grid:
    """size_m 見方、全空的格網；block=(x0, x1, y0, y1) 填成占據。原點在 (0, 0)。"""
    n = int(round(size_m / RES))
    data = np.zeros((n, n), dtype=np.int16)
    if block:
        x0, x1, y0, y1 = (int(round(v / RES)) for v in block)
        data[y0:y1, x0:x1] = 100
    return Grid(data, RES, 0.0, 0.0)


def planner(**kwargs) -> CoveragePlanner:
    params = {"view_radius_m": 1.2, "min_gain_m2": 0.1, "candidate_spacing_m": 0.2, "max_cost": 40, "min_face_cells": 4}
    params.update(kwargs)
    return CoveragePlanner(**params)


class CoverageSearchTest(unittest.TestCase):
    """任務一的搜尋（S23）：下一個 SEARCH 目標由地圖與相機看過的範圍決定。"""

    POSE = Pose2D(0.5, 0.5, 0.0)

    def search(self, free=None, **kwargs) -> CoverageSearch:
        s = CoverageSearch(planner(**kwargs))
        free = free or room()
        s.update_maps(free, free)
        # 要有相機位姿才給目標；視角 90°、貼著角落朝外看，幾乎不蓋到任何面積
        s.set_fov(math.pi / 2)
        s.observe(self.POSE, Pose2D(0.05, 0.05, -3 * math.pi / 4))
        return s

    def straight(self, goal: Pose2D) -> float:
        return math.hypot(goal.x - self.POSE.x, goal.y - self.POSE.y)

    def test_without_maps_fails_loudly_instead_of_reporting_nothing_left(self):
        with self.assertRaises(RuntimeError):
            CoverageSearch(planner()).next_goal(self.POSE, self.straight)

    def test_without_any_camera_view_fails_loudly(self):
        s = CoverageSearch(planner())
        s.update_maps(room(), room())
        s.observe(self.POSE, None)          # 只有車的位置，相機 TF／camera_info 沒到
        self.assertFalse(s.ready)
        with self.assertRaises(RuntimeError):
            s.next_goal(self.POSE, self.straight)

    def test_gives_a_goal_in_an_unseen_room(self):
        self.assertIsNotNone(self.search().next_goal(self.POSE, self.straight))

    def test_long_planned_path_changes_the_choice(self):
        s = self.search()
        near = s.next_goal(self.POSE, self.straight)
        # 直線很近、但規劃出的路徑很長（中間隔著牆）
        detour = lambda g: 100.0 if math.dist((g.x, g.y), (near.x, near.y)) < 0.5 else self.straight(g)
        other = s.next_goal(self.POSE, detour)
        self.assertGreaterEqual(math.dist((other.x, other.y), (near.x, near.y)), 0.5)

    def test_no_path_anywhere_is_not_reported_as_nothing_left(self):
        with self.assertRaises(NoPathError):
            self.search().next_goal(self.POSE, lambda _goal: None)

    def test_stops_asking_after_too_many_unreachable_candidates(self):
        asked = []
        s = CoverageSearch(planner(), max_no_path=5)
        s.update_maps(room(), room())
        s.observe(self.POSE, Pose2D(0.05, 0.05, -3 * math.pi / 4))
        with self.assertRaises(NoPathError):
            s.next_goal(self.POSE, lambda g: asked.append(g))
        self.assertEqual(len(asked), 5)

    def test_stuck_car_keeps_the_goal_until_retries_run_out(self):
        s = self.search()
        goal = s.next_goal(self.POSE, self.straight)
        self.assertTrue(s.fail(goal, car_stuck=True, max_retries=1))
        self.assertEqual(s.next_goal(self.POSE, self.straight), goal)
        self.assertFalse(s.fail(goal, car_stuck=True, max_retries=1))
        self.assertNotEqual(s.next_goal(self.POSE, self.straight), goal)

    def test_set_fov_reaches_the_planner(self):
        p = planner()
        CoverageSearch(p).set_fov(math.pi / 2)
        self.assertEqual(p.fov_rad, math.pi / 2)

    def test_done_goal_is_not_offered_again(self):
        s = self.search()
        goal = s.next_goal(self.POSE, self.straight)
        s.done(goal)
        again = s.next_goal(self.POSE, self.straight)
        self.assertGreater(math.dist((again.x, again.y), (goal.x, goal.y)), 0.2)

    def test_observed_views_reduce_to_nothing_left(self):
        s = self.search(free=room(1.0), view_radius_m=2.0)
        self.assertIsNotNone(s.next_goal(self.POSE, self.straight))
        for x in (0.25, 0.5, 0.75):
            for y in (0.25, 0.5, 0.75):
                for k in range(8):
                    camera = Pose2D(x, y, k * math.pi / 4)
                    s.observe(Pose2D(x, y, camera.yaw), camera)
        self.assertIsNone(s.next_goal(self.POSE, self.straight))


class VisibilityCacheTest(unittest.TestCase):
    """視線結果要快取（任務中地圖不變、視角一直累積），地圖換了要重算。"""

    def test_same_map_does_not_recast_old_views(self):
        p = planner()
        casts = []
        real = p._raycast
        p._raycast = lambda *a: (casts.append(1), real(*a))[1]
        free = room()
        for x in (0.5, 1.0, 1.5):
            p.add_view(x, 1.0, 0.0)
        first_value = p.uncovered_m2(free)
        count = len(casts)
        self.assertEqual(p.uncovered_m2(free), first_value)
        self.assertEqual(len(casts), count)

    def test_new_map_is_not_served_from_the_old_cache(self):
        p, fresh = planner(), planner()
        for q in (p, fresh):
            q.add_view(0.5, 1.0, 0.0)
        p.uncovered_m2(room())
        walled = room(block=(1.0, 1.2, 0.0, 3.0))
        self.assertEqual(p.uncovered_m2(walled), fresh.uncovered_m2(walled))


class PerimeterTest(unittest.TestCase):
    def test_loop_passes_all_four_walls_at_the_offset_and_closes(self):
        goals = planner().perimeter_goals(room(), room(), 0.4, 0.7, 0.5, 0.5)
        self.assertEqual((goals[0].x, goals[0].y), (goals[-1].x, goals[-1].y))
        for edge in (lambda g: g.x, lambda g: g.y, lambda g: 3.0 - g.x, lambda g: 3.0 - g.y):
            self.assertTrue(any(abs(edge(g) - 0.4) < 0.1 for g in goals))
        for g in goals:  # 都在離牆約 offset 的那一圈上，不穿過場中央
            self.assertLess(min(g.x, g.y, 3.0 - g.x, 3.0 - g.y), 0.55)

    def test_loop_starts_at_the_nearest_point_and_faces_the_next(self):
        goals = planner().perimeter_goals(room(), room(), 0.4, 0.7, 2.6, 2.6)
        self.assertLess(math.hypot(goals[0].x - 2.6, goals[0].y - 2.6), 0.3)
        a, b = goals[0], goals[1]
        self.assertAlmostEqual(a.yaw, math.atan2(b.y - a.y, b.x - a.x))

    def test_points_in_high_cost_move_aside_or_are_dropped(self):
        cost = room(block=(2.2, 3.0, 0.8, 2.2))  # 右牆中段整塊不能開
        goals = planner().perimeter_goals(room(), cost, 0.4, 0.7, 0.5, 0.5)
        for g in goals:
            self.assertFalse(2.2 <= g.x <= 3.0 and 0.8 <= g.y <= 2.2, (g.x, g.y))

    def test_no_loop_without_free_space(self):
        unknown = Grid(np.full((20, 20), -1, dtype=np.int16), RES, 0.0, 0.0)
        self.assertEqual(planner().perimeter_goals(unknown, unknown, 0.4, 0.7, 0.0, 0.0), [])


class FailureTest(unittest.TestCase):
    def test_goal_is_kept_while_the_car_itself_is_stuck_then_given_up(self):
        p = planner()
        goal = first(p, room(), room(), 0.3, 0.3)
        self.assertTrue(p.fail(goal, True, 2))
        self.assertTrue(p.fail(goal, True, 2))
        self.assertEqual(first(p, room(), room(), 0.3, 0.3), goal)
        self.assertFalse(p.fail(goal, True, 2))
        self.assertNotEqual(first(p, room(), room(), 0.3, 0.3), goal)

    def test_goal_that_failed_after_the_car_moved_is_skipped_at_once(self):
        p = planner()
        goal = first(p, room(), room(), 0.3, 0.3)
        self.assertFalse(p.fail(goal, False, 2))
        self.assertNotEqual(first(p, room(), room(), 0.3, 0.3), goal)


class AvoidTest(unittest.TestCase):
    """D38：放棄的目標、探索結束時車停的位置，附近不再選候選。"""

    def test_candidates_near_an_avoided_position_are_not_offered(self):
        p = planner(avoid_radius_m=0.5)
        p.avoid(1.5, 1.5)
        found = p.candidates(room(), room(), 0.2, 0.2)
        self.assertTrue(found)
        self.assertTrue(all(math.hypot(g.x - 1.5, g.y - 1.5) >= 0.5 for _, g in found))

    def test_negative_control_without_avoid_the_same_area_is_offered(self):
        p = planner(avoid_radius_m=0.5)
        found = p.candidates(room(), room(), 0.2, 0.2)
        self.assertTrue(any(math.hypot(g.x - 1.5, g.y - 1.5) < 0.5 for _, g in found))

    def test_default_radius_zero_changes_nothing(self):
        p = planner()
        p.avoid(1.5, 1.5)
        self.assertTrue(any(math.hypot(g.x - 1.5, g.y - 1.5) < 0.5 for _, g in p.candidates(room(), room(), 0.2, 0.2)))

    def test_given_up_goal_avoids_its_neighbourhood_but_a_retry_does_not(self):
        p = planner(avoid_radius_m=0.5)
        goal = first(p, room(), room(), 0.3, 0.3)
        self.assertTrue(p.fail(goal, True, 2))        # 車自己卡住：保留，不 avoid
        self.assertEqual(first(p, room(), room(), 0.3, 0.3), goal)
        self.assertFalse(p.fail(goal, False, 2))      # 放棄：附近不再選
        self.assertTrue(all(math.hypot(g.x - goal.x, g.y - goal.y) >= 0.5
                            for _, g in p.candidates(room(), room(), 0.3, 0.3)))


class CoveragePlannerTest(unittest.TestCase):
    def test_everything_uncovered_before_any_view(self):
        self.assertAlmostEqual(planner().uncovered_m2(room()), 9.0, delta=0.05)

    def test_no_goal_when_one_view_covers_the_room(self):
        p = planner(view_radius_m=3.0)
        p.add_view(1.5, 1.5)
        self.assertLess(p.uncovered_m2(room()), 0.05)
        self.assertIsNone(first(p, room(), room(), 1.5, 1.5))

    def test_cells_beyond_radius_stay_uncovered(self):
        p = planner(view_radius_m=0.5)
        p.add_view(1.5, 1.5)
        self.assertAlmostEqual(p.uncovered_m2(room()), 9.0 - math.pi * 0.25, delta=0.15)

    def test_back_of_obstacle_is_not_covered_even_within_radius(self):
        blocked = room(block=(1.3, 1.7, 1.3, 1.7))
        p = planner(view_radius_m=3.0)
        p.add_view(0.3, 1.5)  # 障礙在中間；右側背面距離只有約 1.5 m，但看不到
        self.assertGreater(p.uncovered_m2(blocked), 0.3)
        goal = first(p, blocked, blocked, 0.3, 1.5)
        self.assertIsNotNone(goal)
        behind = planner(view_radius_m=3.0)
        behind.add_view(0.3, 1.5)
        behind.add_view(goal.x, goal.y)
        self.assertLess(behind.uncovered_m2(blocked), p.uncovered_m2(blocked) - 0.3)

    def test_unknown_cells_are_not_counted(self):
        grid = room()
        grid.data[:, 30:] = -1
        self.assertAlmostEqual(planner().uncovered_m2(grid), 4.5, delta=0.05)

    def test_goal_avoids_high_cost_cells(self):
        cost = room()
        cost.data[:, 30:] = 99  # 右半邊車開不進去
        p = planner(view_radius_m=0.6)
        p.add_view(0.5, 0.5)
        goal = first(p, room(), cost, 0.5, 0.5)
        self.assertLess(goal.x, 1.5)

    def test_no_goal_when_every_cell_is_high_cost(self):
        cost = room()
        cost.data[:] = 99
        self.assertIsNone(first(planner(), room(), cost, 0.5, 0.5))

    def test_cost_map_with_different_origin_is_sampled_by_world_coordinates(self):
        cost = Grid(np.full((100, 100), 99, dtype=np.int16), RES, -1.0, -1.0)
        cost.data[20:40, 20:40] = 0  # 世界座標 0–1 m 的方塊可以開
        goal = first(planner(view_radius_m=0.4), room(), cost, 0.1, 0.1)
        self.assertTrue(0.0 <= goal.x <= 1.0 and 0.0 <= goal.y <= 1.0, goal)

    def test_skipped_goal_is_not_offered_again(self):
        p = planner(view_radius_m=0.6)
        p.add_view(0.5, 0.5)
        initial = first(p, room(), room(), 0.5, 0.5)
        p.skip(initial)
        second = first(p, room(), room(), 0.5, 0.5)
        self.assertGreater(math.hypot(second.x - initial.x, second.y - initial.y), 0.25)

    def _block_with_unscanned_east_face(self) -> Grid:
        grid = room(block=(1.3, 1.7, 1.3, 1.7))   # 西、南、北三面已掃到（占據）
        grid.data[27:33, 27:34] = -1              # 內部與東面沒掃到：東側空地直接接到未知
        return grid

    def test_unscanned_obstacle_face_gets_a_goal_in_front_of_it(self):
        grid = self._block_with_unscanned_east_face()
        p = planner(view_radius_m=3.0, min_gain_m2=10.0)   # 面積規則關掉，只看未掃描面
        for view in ((0.3, 1.5), (1.5, 0.3), (1.5, 2.7)):  # 從西、南、北看過，都在東面的背側
            p.add_view(*view)
        goal = first(p, grid, grid, 1.5, 2.7)
        self.assertIsNotNone(goal)
        self.assertGreater(goal.x, 1.7)

    def test_face_already_viewed_from_front_is_not_revisited(self):
        grid = self._block_with_unscanned_east_face()
        p = planner(view_radius_m=3.0, min_gain_m2=10.0)
        p.add_view(2.5, 1.5)
        self.assertIsNone(first(p, grid, grid, 2.5, 1.5))


class CameraViewTest(unittest.TestCase):
    """「看過」以相機視角判斷（D23）：只有朝向前方、不太近的格子才算。"""

    def camera(self, **kwargs) -> CoveragePlanner:
        return planner(view_radius_m=1.0, fov_rad=math.radians(90), view_min_m=0.3, **kwargs)

    def cell_uncovered(self, p, x, y) -> bool:
        return bool(p._uncovered(room())[int(y / RES), int(x / RES)])

    def test_view_covers_only_the_sector_the_camera_faces(self):
        p = self.camera()
        p.add_view(1.5, 1.5, 0.0)                 # 朝 +x
        self.assertFalse(self.cell_uncovered(p, 2.1, 1.5))
        self.assertTrue(self.cell_uncovered(p, 0.9, 1.5))    # 背後
        self.assertTrue(self.cell_uncovered(p, 1.5, 2.1))    # 側面 90°

    def test_cells_closer_than_min_range_are_not_seen(self):
        p = self.camera()
        p.add_view(1.5, 1.5, 0.0)
        self.assertTrue(self.cell_uncovered(p, 1.65, 1.5))

    def test_turning_in_place_adds_a_new_view(self):
        p = self.camera()
        p.add_view(1.5, 1.5, 0.0)
        p.add_view(1.5, 1.5, math.pi)
        self.assertFalse(self.cell_uncovered(p, 0.9, 1.5))

    def test_floor_the_car_drove_over_counts_as_covered(self):
        p = self.camera(driven_radius_m=0.15)
        p.add_visit(1.5, 1.5)
        self.assertFalse(self.cell_uncovered(p, 1.6, 1.5))
        self.assertTrue(self.cell_uncovered(p, 1.8, 1.5))

    def test_candidate_heading_faces_what_is_still_unseen(self):
        grid = room()
        p = self.camera()
        for x in (0.4, 1.0, 1.6, 2.2):            # 左半邊都看過了
            for y in (0.3, 0.9, 1.5, 2.1, 2.7):
                for yaw in range(4):
                    if x < 1.2:
                        p.add_view(x, y, yaw * math.pi / 2)
        goal = first(p, grid, grid, 0.5, 1.5)
        self.assertLess(abs(math.atan2(math.sin(goal.yaw), math.cos(goal.yaw))), math.radians(60))

    def test_places_already_visited_rank_lower(self):
        grid = room()
        p = self.camera(visited_radius_m=0.3, visited_weight=0.5)
        before = {(g.x, g.y): v for v, g in p.candidates(grid, grid, 0.3, 0.3)}
        best = max(before, key=before.get)
        p.add_visit(*best)
        after = {(g.x, g.y): v for v, g in p.candidates(grid, grid, 0.3, 0.3)}
        self.assertAlmostEqual(after[best], before[best] * 0.5, delta=0.06)


class PathRankingTest(unittest.TestCase):
    """依規劃器回報的實際路徑長度挑目標。候選是 (看得到的收穫, 目標)。"""

    NEAR = (1.0, Pose2D(1.0, 0.0, 0.0))    # 直線 1 m
    FAR = (1.0, Pose2D(2.0, 0.0, 0.0))     # 直線 2 m

    def run_ranking(self, candidates, lengths):
        ranking, asked = PathRanking(candidates, 0.0, 0.0), []
        while ranking.goal is not None:
            asked.append(ranking.goal.x)
            ranking.report(lengths[ranking.goal.x])
        return ranking, asked

    def test_long_detour_loses_to_a_farther_but_shorter_path(self):
        ranking, _ = self.run_ranking([self.NEAR, self.FAR], {1.0: 5.0, 2.0: 2.0})
        self.assertEqual(ranking.best, self.FAR[1])

    def test_candidate_without_path_is_dropped(self):
        ranking, _ = self.run_ranking([self.NEAR, self.FAR], {1.0: None, 2.0: 2.0})
        self.assertEqual(ranking.best, self.FAR[1])
        self.assertEqual(ranking.no_path, 1)

    def test_no_goal_when_nothing_has_a_path(self):
        ranking, _ = self.run_ranking([self.NEAR, self.FAR], {1.0: None, 2.0: None})
        self.assertIsNone(ranking.best)

    def test_stops_asking_once_the_rest_cannot_win(self):
        ranking, asked = self.run_ranking([self.NEAR, self.FAR], {1.0: 1.0, 2.0: 2.0})
        self.assertEqual((ranking.best, asked), (self.NEAR[1], [1.0]))


if __name__ == "__main__":
    unittest.main()
