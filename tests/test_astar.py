import unittest

from mrta.astar import AStarPlanner, astar, manhattan
from mrta.grid import Grid


def grid_from(rows, charger=(0, 0)):
    """rows[0] is the TOP row; '#' is an obstacle."""
    h, w = len(rows), len(rows[0])
    obstacles = {(x, h - 1 - y) for y, row in enumerate(rows) for x, ch in enumerate(row) if ch == "#"}
    return Grid(w, h, obstacles, charger)


class AStarTests(unittest.TestCase):
    def test_open_grid_length_equals_manhattan(self):
        g = Grid(8, 8, set(), (0, 0))
        p = astar(g, (0, 0), (5, 3))
        self.assertEqual(len(p) - 1, manhattan((0, 0), (5, 3)))
        self.assertEqual((p[0], p[-1]), ((0, 0), (5, 3)))

    def test_path_is_contiguous_and_avoids_obstacles(self):
        g = grid_from(["....#....",
                       "....#....",
                       "....#....",
                       "........."])
        p = astar(g, (0, 0), (8, 3))
        self.assertTrue(all(g.passable(c) for c in p))
        self.assertTrue(all(manhattan(a, b) == 1 for a, b in zip(p, p[1:])))

    def test_detours_around_wall_and_costs_more_than_manhattan(self):
        g = grid_from(["..#..",
                       "..#..",
                       "..#..",
                       "....."])
        # start bottom-left (0,0), goal bottom-right (4,0): row 0 is free, but go for the top goal
        p = astar(g, (0, 3), (4, 3))
        self.assertEqual(len(p) - 1, 10)      # down 3, across 4, up 3
        self.assertGreater(len(p) - 1, manhattan((0, 3), (4, 3)))

    def test_unreachable_goal_returns_none(self):
        g = grid_from([".#.",
                       ".#.",
                       ".#."])
        self.assertIsNone(astar(g, (0, 0), (2, 0)))

    def test_start_equals_goal(self):
        g = Grid(3, 3, set(), (0, 0))
        self.assertEqual(astar(g, (1, 1), (1, 1)), [(1, 1)])

    def test_blocked_or_out_of_bounds_endpoints(self):
        g = grid_from([".#.", "..."])
        self.assertIsNone(astar(g, (0, 0), (1, 1)))      # goal is a shelf
        self.assertIsNone(astar(g, (1, 1), (0, 0)))      # start is a shelf
        self.assertIsNone(astar(g, (0, 0), (9, 9)))      # out of bounds

    def test_optimal_on_a_maze(self):
        g = grid_from(["....#....",
                       ".##.#.##.",
                       ".#..#..#.",
                       ".#.###.#.",
                       ".#.....#.",
                       "...###..."])
        planner = AStarPlanner(g)
        n = planner.length((0, 0), (8, 5))
        # compare against plain BFS distance
        from collections import deque
        dist, q = {(0, 0): 0}, deque([(0, 0)])
        while q:
            c = q.popleft()
            for nb in g.neighbors(c):
                if nb not in dist:
                    dist[nb] = dist[c] + 1
                    q.append(nb)
        self.assertEqual(n, dist.get((8, 5)))

    def test_planner_cache_is_consistent(self):
        g = Grid(6, 6, {(2, 2), (2, 3)}, (0, 0))
        pl = AStarPlanner(g)
        self.assertEqual(pl.path((0, 0), (5, 5)), pl.path((0, 0), (5, 5)))


if __name__ == "__main__":
    unittest.main()
