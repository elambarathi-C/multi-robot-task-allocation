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

    def test_every_task_and_robot_has_a_text_label(self):
        labels = {p.get("name"): p for p in self.root.iter("plugin")
                  if p.get("filename") == "libmrta_text_label.so"}
        for t in self.tasks:                      # static "task_<n>" labels
            lab = labels[f"label_task_{t.id}"]
            self.assertEqual(lab.find("text").text, f"task_{t.id}")
            self.assertIsNone(lab.find("topic"))
        for i in range(3):                        # live robot labels: name + battery, then activity
            lab = labels[f"label_robot{i}"]
            self.assertEqual(lab.find("topic").text, f"/robot{i}/label")
            self.assertEqual(lab.find("text").text, f"robot{i} 100.0%")
            status = labels[f"label_robot{i}_status"]
            self.assertEqual(status.find("topic").text, f"/robot{i}/status")
            self.assertEqual(status.find("text").text, "idle")
        self.assertEqual(len(labels), 18 + 3 * 2)
        self.assertNotIn("\n", "".join(p.find("text").text for p in labels.values()))  # single line

    def test_robot_dock_offsets_are_distinct_symmetric_and_wide_enough_for_labels(self):
        offs = [robot_offset(i, 3)[0] for i in range(3)]
        self.assertEqual(len(set(offs)), 3)
        self.assertAlmostEqual(sum(offs), 0.0)                  # centred on the charger cell
        self.assertTrue(all(b - a >= 1.2 for a, b in zip(offs, offs[1:])))
        self.assertEqual(robot_offset(0, 1), (0.0, 0.0))        # a single robot sits on the cell

    def test_robot_labels_use_robot_colours_and_task_labels_are_black(self):
        by_name = {p.get("name"): p for p in self.root.iter("plugin")}
        self.assertEqual(by_name["label_task_0"].find("color").text, "0.0 0.0 0.0")
        colours = {by_name[f"label_robot{i}"].find("color").text for i in range(3)}
        self.assertEqual(len(colours), 3)
        for i in range(3):                        # status line matches its robot's colour
            self.assertEqual(by_name[f"label_robot{i}_status"].find("color").text,
                             by_name[f"label_robot{i}"].find("color").text)


if __name__ == "__main__":
    unittest.main()
