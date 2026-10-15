import unittest

from mrta.astar import AStarPlanner
from mrta.config import RobotConfig
from mrta.feasibility import check
from mrta.grid import Grid, Task

# open 12x1 corridor: charger at x=0, so distances are exact
GRID = Grid(12, 1, set(), (0, 0))
RC = RobotConfig(move_cost=1.0, service_cost=0.5, reserve=5.0)


def task(x=5, service=4, deadline=100, priority=3):
    return Task(0, (x, 0), priority, service, deadline)


class FeasibilityTests(unittest.TestCase):
    def setUp(self):
        self.pl = AStarPlanner(GRID)

    def test_energy_includes_path_service_and_return(self):
        f = check(self.pl, RC, (0, 0), 100.0, task(x=5, service=4), now=0)
        self.assertTrue(f.ok)
        self.assertEqual((f.path_len, f.return_len), (5, 5))
        self.assertAlmostEqual(f.energy, 5 + 5 + 4 * 0.5)
        self.assertAlmostEqual(f.battery_after, 100 - 12.0)

    def test_battery_too_low_is_rejected(self):
        # needs 12% + 5% reserve = 17%
        self.assertEqual(check(self.pl, RC, (0, 0), 16.9, task(), 0).reason, "battery")
        self.assertFalse(check(self.pl, RC, (0, 0), 16.9, task(), 0).ok)

    def test_battery_boundary_is_accepted(self):
        self.assertTrue(check(self.pl, RC, (0, 0), 17.0, task(), 0).ok)

    def test_return_trip_counts(self):
        # robot already at the task: outbound is free, return of 11 cells still needs battery
        f = check(self.pl, RC, (11, 0), 14.0, task(x=11, service=2), 0)
        self.assertEqual(f.path_len, 0)
        self.assertEqual(f.return_len, 11)
        self.assertFalse(f.ok)        # 11 + 1.0 = 12 -> after = 2 < reserve 5

    def test_deadline_too_tight_is_rejected(self):
        # finish = now + 5 + 4 = 9
        self.assertEqual(check(self.pl, RC, (0, 0), 100.0, task(deadline=8), 0).reason, "deadline")

    def test_deadline_boundary_is_accepted(self):
        f = check(self.pl, RC, (0, 0), 100.0, task(deadline=9), 0)
        self.assertTrue(f.ok)
        self.assertEqual((f.finish, f.slack), (9, 0))

    def test_later_start_can_miss_deadline(self):
        t = task(deadline=20)
        self.assertTrue(check(self.pl, RC, (0, 0), 100.0, t, now=11).ok)
        self.assertFalse(check(self.pl, RC, (0, 0), 100.0, t, now=12).ok)

    def test_unreachable_task_is_rejected(self):
        g = Grid(5, 1, {(2, 0)}, (0, 0))
        f = check(AStarPlanner(g), RC, (0, 0), 100.0, Task(0, (4, 0), 3, 2, 100), 0)
        self.assertEqual((f.ok, f.reason), (False, "unreachable"))


if __name__ == "__main__":
    unittest.main()
