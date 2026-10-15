import unittest

from mrta.config import GridConfig, SimConfig, TaskConfig
from mrta.evaluation import POLICY_NAMES, SEEDS, run_experiment, summarize
from mrta.grid import (ConfigError, Grid, ObstacleConflictError, UnreachableTaskError, build_warehouse,
                       generate_tasks, shared_warehouse)
from mrta.policies import Candidate, make_policy
from mrta.feasibility import Feasibility
from mrta.grid import Task
from mrta.scoring import ScoreContext
from mrta.simulation import simulate


class PolicyRunTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.cfg = SimConfig()
        cls.results = run_experiment(cls.cfg)

    def test_all_policies_complete_on_every_seed(self):
        self.assertEqual(len(self.results), len(SEEDS) * len(POLICY_NAMES))   # 30 simulations
        for r in self.results:
            self.assertEqual(len(r.tasks), 18)
            self.assertLessEqual(r.metrics["ticks"], self.cfg.max_ticks)
            self.assertEqual(r.metrics["missed_deadlines"], 0, (r.policy, r.seed))
            self.assertTrue(all(row[5] >= 0 for row in r.log), "battery went negative")

    def test_completed_tasks_met_their_deadline_and_were_assigned_once(self):
        for r in self.results:
            seen = set()
            for a in r.assignments:
                self.assertNotIn(a.task, seen)
                seen.add(a.task)
            for k in r.tasks:
                if k.status == "done":
                    self.assertLessEqual(k.completed_at, k.deadline)
                else:
                    self.assertIsNone(k.completed_at)

    def test_same_seed_is_reproducible(self):
        again = run_experiment(self.cfg, seeds=(10,))
        first = [r for r in self.results if r.seed == 10]
        for a, b in zip(first, again):
            self.assertEqual(a.metrics, b.metrics)
            self.assertEqual(a.log, b.log)

    def test_utility_assignments_expose_the_score_terms(self):
        r = next(r for r in self.results if r.policy == "utility")
        self.assertTrue(r.assignments)
        for a in r.assignments:
            self.assertEqual(set(a.terms), set("PUBDC"))
            self.assertAlmostEqual(sum(a.weighted.values()), a.score)

    def test_summary_has_one_row_per_policy(self):
        s = summarize(self.results)
        self.assertEqual(set(s), set(POLICY_NAMES))
        self.assertTrue(all(v["runs"] == 10 for v in s.values()))


class SelectionTests(unittest.TestCase):
    CTX = ScoreContext(30, 8, 1, 5, 5.0)

    def cands(self):
        def c(rid, tid, prio, path):
            return Candidate(rid, Task(tid, (1, 1), prio, 3, 99), Feasibility(True, "ok", path, 5, 0, 80, 0, 10))
        return [c(0, 0, 1, 2), c(0, 1, 5, 20), c(1, 2, 3, 6)]

    def test_nearest_picks_shortest_path(self):
        self.assertEqual(make_policy("nearest").select(self.cands(), self.CTX)[0].task.id, 0)

    def test_priority_only_picks_highest_priority(self):
        self.assertEqual(make_policy("priority").select(self.cands(), self.CTX)[0].task.id, 1)

    def test_unknown_policy_name_raises(self):
        with self.assertRaises(ValueError):
            make_policy("random")


class LayoutAndTaskTests(unittest.TestCase):
    def test_layout_is_fixed_and_seed_independent(self):
        g = shared_warehouse()
        self.assertEqual(g.obstacles, build_warehouse(GridConfig()).obstacles)
        for seed in (10, 20, 30):
            tasks = generate_tasks(g, seed)
            self.assertTrue(all(g.passable(t.pos) and t.pos != g.charger for t in tasks))
        self.assertNotEqual([t.pos for t in generate_tasks(g, 10)], [t.pos for t in generate_tasks(g, 20)])

    def test_layout_respects_constraints(self):
        cfg = GridConfig()
        g = shared_warehouse()
        self.assertNotIn(g.charger, g.obstacles)
        self.assertEqual(len(g.reachable_from(g.charger)), len(g.free_cells()))
        self.assertTrue(cfg.min_blocks * 8 <= len(g.obstacles) <= cfg.max_blocks * 8)

    def test_obstacle_on_charger_raises(self):
        with self.assertRaises(ObstacleConflictError):
            Grid(5, 5, {(0, 0)}, (0, 0))

    def test_invalid_dimensions_and_counts_raise(self):
        with self.assertRaises(ConfigError):
            Grid(0, 5, set(), (0, 0))
        with self.assertRaises(ConfigError):
            Grid(5, 5, set(), (9, 9))
        with self.assertRaises(ConfigError):
            build_warehouse(GridConfig(width=8, height=8, min_blocks=10))
        with self.assertRaises(ConfigError):
            generate_tasks(shared_warehouse(), 1, TaskConfig(n_tasks=0))
        with self.assertRaises(ConfigError):
            generate_tasks(Grid(4, 4, set(), (0, 0)), 1, TaskConfig(n_tasks=18))   # 15 free cells

    def test_isolated_free_cells_are_skipped_not_used(self):
        # column x=2 is a wall, so the right side is unreachable
        g = Grid(6, 4, {(2, y) for y in range(4)}, (0, 0))
        tasks = generate_tasks(g, 1, TaskConfig(n_tasks=5))
        self.assertTrue(all(t.pos[0] < 2 for t in tasks))

    def test_exception_hierarchy(self):
        self.assertTrue(issubclass(UnreachableTaskError, ConfigError))
        self.assertTrue(issubclass(ObstacleConflictError, ConfigError))


if __name__ == "__main__":
    unittest.main()
