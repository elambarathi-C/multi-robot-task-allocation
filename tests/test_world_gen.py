import sys
import unittest
import xml.etree.ElementTree as ET
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "mrta_ros"))

from mrta.config import SimConfig  # noqa: E402
from mrta.grid import generate_tasks, shared_warehouse  # noqa: E402
from mrta_ros.world_gen import generate_world_sdf, robot_offset, shelf_runs  # noqa: E402


class WorldGenTests(unittest.TestCase):
    def setUp(self):
        self.cfg = SimConfig()
        self.grid = shared_warehouse(self.cfg.grid)
        self.tasks = generate_tasks(self.grid, 10, self.cfg.tasks, self.cfg.deadlines)
        self.root = ET.fromstring(generate_world_sdf(self.grid, self.tasks, 3))

    def test_shelf_runs_cover_every_obstacle_exactly_once(self):
        cells = {(x, y) for x0, x1, y in shelf_runs(self.grid) for x in range(x0, x1 + 1)}
        self.assertEqual(cells, set(self.grid.obstacles))

    def test_world_is_valid_xml_with_expected_models(self):
        names = [m.get("name") for m in self.root.iter("model")]
        self.assertEqual(sum(n.startswith("shelf_") for n in names), len(shelf_runs(self.grid)))
        self.assertEqual(sum(n.startswith("task_") for n in names), 18)
        self.assertEqual([n for n in names if n.startswith("robot")], ["robot0", "robot1", "robot2"])
        self.assertIn("charger", names)

    def test_each_robot_has_a_namespaced_planar_move_plugin(self):
        plugins = [p for p in self.root.iter("plugin") if p.get("filename") == "libgazebo_ros_planar_move.so"]
        self.assertEqual(sorted(p.find("ros/namespace").text for p in plugins),
                         ["robot0", "robot1", "robot2"])

    def test_robot_offsets_stay_inside_the_charger_cell(self):
        offs = [robot_offset(i, 3)[0] for i in range(3)]
        self.assertEqual(len(set(offs)), 3)
        self.assertTrue(all(abs(o) < 0.5 - 0.14 for o in offs))


if __name__ == "__main__":
    unittest.main()
