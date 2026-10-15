import math
import unittest

from mrta.config import ScoringConfig
from mrta.feasibility import Feasibility
from mrta.grid import Task
from mrta.scoring import ScoreContext, utility

CTX = ScoreContext(max_path=30, max_service=8, min_priority=1, max_priority=5, reserve=5.0)


def feas(path_len=10, battery_after=60.0, slack=10):
    return Feasibility(True, "ok", path_len, 10, 0.0, battery_after, 0, slack)


def task(priority=3, service=4):
    return Task(0, (1, 1), priority, service, 100)


class ScoringTests(unittest.TestCase):
    def test_weights_match_the_pdf_and_sum_to_one(self):
        w = ScoringConfig().weights()
        self.assertEqual(w, {"P": 0.30, "U": 0.25, "B": 0.20, "D": 0.15, "C": 0.10})
        self.assertAlmostEqual(sum(w.values()), 1.0)

    def test_total_is_weighted_sum_of_exposed_terms(self):
        b = utility(feas(), task(), CTX)
        manual = 0.30 * b.terms["P"] + 0.25 * b.terms["U"] + 0.20 * b.terms["B"] \
            + 0.15 * b.terms["D"] + 0.10 * b.terms["C"]
        self.assertAlmostEqual(b.total, manual)
        self.assertAlmostEqual(sum(b.weighted.values()), b.total)

    def test_terms_computed_as_documented(self):
        b = utility(feas(path_len=10, battery_after=60, slack=10), task(priority=4, service=4), CTX)
        self.assertAlmostEqual(b.terms["P"], 0.75)
        self.assertAlmostEqual(b.terms["U"], math.exp(-10 / 20))
        self.assertAlmostEqual(b.terms["B"], (60 - 5) / 95)
        self.assertAlmostEqual(b.terms["D"], 1 - 10 / 30)
        self.assertAlmostEqual(b.terms["C"], 1 - (10 + 4) / (30 + 8))

    def test_terms_stay_in_unit_interval_at_extremes(self):
        best = utility(feas(0, 100.0, 0), task(5, 1), CTX)
        worst = utility(feas(30, 5.0, 10_000), task(1, 8), CTX)
        for b in (best, worst):
            for v in b.terms.values():
                self.assertTrue(0.0 <= v <= 1.0)
            self.assertTrue(0.0 <= b.total <= 1.0)
        self.assertAlmostEqual(best.terms["P"], 1.0)
        self.assertAlmostEqual(worst.terms["P"], 0.0)
        self.assertGreater(best.total, worst.total)

    def test_out_of_range_inputs_are_clipped(self):
        b = utility(feas(path_len=500, battery_after=500.0, slack=-3), task(), CTX)
        self.assertEqual(b.terms["D"], 0.0)
        self.assertEqual(b.terms["B"], 1.0)
        self.assertEqual(b.terms["U"], 1.0)      # negative slack treated as zero slack

    def test_monotonicity(self):
        base = utility(feas(), task(), CTX).total
        self.assertGreater(utility(feas(), task(priority=5), CTX).total, base)       # priority
        self.assertGreater(utility(feas(slack=0), task(), CTX).total, base)          # urgency
        self.assertGreater(utility(feas(battery_after=90), task(), CTX).total, base)  # battery
        self.assertGreater(utility(feas(path_len=3), task(), CTX).total, base)       # path
        self.assertGreater(utility(feas(), task(service=2), CTX).total, base)        # completion

    def test_explain_mentions_every_term(self):
        text = utility(feas(), task(), CTX).explain()
        for k in "PUBDC":
            self.assertIn(k + "=", text)


if __name__ == "__main__":
    unittest.main()
