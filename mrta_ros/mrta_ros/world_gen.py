"""Generate the Gazebo Classic (SDF 1.6) world from the same Grid the planner uses.

Pure Python (no ROS imports) so it can be tested anywhere. 1 grid cell = 1 m; cell (cx, cy)
has its centre at world (cx + 0.5, cy + 0.5). Robots are kinematic boxes driven by
libgazebo_ros_planar_move (no collisions, matching the spec: collision avoidance is out of
scope). Shelves are static boxes merged per contiguous row run.
"""
from __future__ import annotations

ROBOT_COLORS = ((0.90, 0.25, 0.20), (0.15, 0.50, 0.85), (0.20, 0.70, 0.35),
                (0.95, 0.65, 0.15), (0.60, 0.35, 0.90))
# priority 1 (low) .. 5 (critical): green -> red
PRIORITY_COLORS = {1: (0.2, 0.75, 0.3), 2: (0.6, 0.8, 0.2), 3: (0.95, 0.85, 0.2),
                   4: (0.95, 0.55, 0.15), 5: (0.9, 0.15, 0.15)}
ROBOT_SIZE = 0.28           # metres
DOCK_SPACING = 1.6          # metres between robots parked at the charger, so their labels do not overlap
LABEL_HEIGHT_ROBOT = 0.34   # character height in metres
LABEL_HEIGHT_TASK = 0.30


def cell_center(cell) -> tuple:
    return cell[0] + 0.5, cell[1] + 0.5


def robot_offset(index: int, n_robots: int) -> tuple:
    """(dx, dy) of robot `index` while parked at the charger. In the simulation all robots share
    the charger cell; Gazebo shows a wider dock. The node fades this offset out within one cell
    of the charger, so away from it every robot sits exactly on its simulated cell."""
    return (index - (n_robots - 1) / 2.0) * DOCK_SPACING, 0.0


def robot_start(grid, index: int, n_robots: int) -> tuple:
    cx, cy = cell_center(grid.charger)
    dx, dy = robot_offset(index, n_robots)
    return cx + dx, cy + dy


def shelf_runs(grid) -> list:
    """Merge horizontally adjacent obstacle cells: [(x_start, x_end_inclusive, y), ...]."""
    runs = []
    for y in range(grid.height):
        x = 0
        while x < grid.width:
            if (x, y) in grid.obstacles:
                x0 = x
                while x + 1 < grid.width and (x + 1, y) in grid.obstacles:
                    x += 1
                runs.append((x0, x, y))
            x += 1
    return runs


def _color(rgb, a=1.0) -> str:
    r, g, b = rgb
    return f"<ambient>{r} {g} {b} {a}</ambient><diffuse>{r} {g} {b} {a}</diffuse>"


def _box_model(name, x, y, z, sx, sy, sz, rgb) -> str:
    return (f'<model name="{name}"><static>true</static><pose>{x:.3f} {y:.3f} {z:.3f} 0 0 0</pose>'
            f'<link name="link"><collision name="c"><geometry><box><size>{sx} {sy} {sz}</size></box>'
            f'</geometry></collision><visual name="v"><geometry><box><size>{sx} {sy} {sz}</size></box>'
            f'</geometry><material>{_color(rgb)}</material></visual></link></model>')


LABEL_PLUGIN = "libmrta_text_label.so"   # from the mrta_gazebo_text package (gzclient only)


def label_visual(name: str, text: str, z: float, height: float, topic: str | None = None,
                 rgb=(0.0, 0.0, 0.0), dy: float = 0.0, visual_name: str = "label") -> str:
    """Tiny sphere carrying a text-label plugin (Gazebo Classic has no SDF text). The plugin
    divides out the sphere's node scale, so `height` is the real character height in metres.
    Labels are single-line (MovableText does not break lines); `dy` shifts it north in the
    top-down view."""
    topic_xml = f"<topic>{topic}</topic>" if topic else ""
    return (f'<visual name="{visual_name}"><pose>0 {dy} {z} 0 0 0</pose>'
            f'<cast_shadows>false</cast_shadows>'
            f'<geometry><sphere><radius>0.002</radius></sphere></geometry>'
            f'<plugin name="label_{name}" filename="{LABEL_PLUGIN}"><text>{text}</text>'
            f'<height>{height}</height><color>{rgb[0]} {rgb[1]} {rgb[2]}</color>{topic_xml}'
            f'</plugin></visual>')


def robot_label_topic(index: int) -> str:
    """Line 1 above a robot: its name and battery percentage."""
    return f"/robot{index}/label"


def robot_status_topic(index: int) -> str:
    """Line 2 above a robot: what it is doing (task, charging, idle...)."""
    return f"/robot{index}/status"


def robot_model(index: int, grid, n_robots: int) -> str:
    x, y = robot_start(grid, index, n_robots)
    rgb = ROBOT_COLORS[index % len(ROBOT_COLORS)]
    ns = f"robot{index}"
    text_rgb = tuple(round(c * 0.8, 2) for c in rgb)
    label = (label_visual(ns, f"{ns} 100.0%", 0.32, LABEL_HEIGHT_ROBOT, robot_label_topic(index),
                          text_rgb, dy=0.25)
             + label_visual(f"{ns}_status", "idle", 0.32, LABEL_HEIGHT_ROBOT,
                            robot_status_topic(index), text_rgb, dy=0.25 + 0.42,
                            visual_name="status"))
    return f"""<model name="{ns}"><pose>{x:.3f} {y:.3f} 0.14 0 0 0</pose>
  <link name="base_link"><gravity>false</gravity>
    <inertial><mass>5</mass><inertia><ixx>0.1</ixx><iyy>0.1</iyy><izz>0.1</izz><ixy>0</ixy><ixz>0</ixz><iyz>0</iyz></inertia></inertial>
    <visual name="body"><geometry><box><size>{ROBOT_SIZE} {ROBOT_SIZE} 0.2</size></box></geometry><material>{_color(rgb)}</material></visual>
    {label}
  </link>
  <plugin name="planar_move" filename="libgazebo_ros_planar_move.so">
    <ros><namespace>{ns}</namespace></ros>
    <update_rate>100</update_rate>
    <publish_rate>30</publish_rate>
    <publish_odom>true</publish_odom>
    <publish_odom_tf>false</publish_odom_tf>
    <odometry_frame>odom</odometry_frame>
    <robot_base_frame>base_link</robot_base_frame>
    <odometry_source>1</odometry_source>
  </plugin>
</model>"""


def task_marker(task) -> str:
    x, y = cell_center(task.pos)
    r = 0.14 + 0.03 * task.priority
    return (f'<model name="task_{task.id}"><static>true</static><pose>{x:.3f} {y:.3f} 0.08 0 0 0</pose>'
            f'<link name="link"><visual name="v"><geometry><cylinder><radius>{r:.2f}</radius>'
            f'<length>0.16</length></cylinder></geometry><material>{_color(PRIORITY_COLORS[task.priority])}'
            f'</material></visual>'
            f'{label_visual(f"task_{task.id}", f"task_{task.id}", 0.3, LABEL_HEIGHT_TASK, dy=0.3)}'
            f'</link></model>')


def generate_world_sdf(grid, tasks, n_robots: int = 3) -> str:
    parts = ['<?xml version="1.0"?>', '<sdf version="1.6"><world name="warehouse">',
             '<include><uri>model://sun</uri></include>',
             '<include><uri>model://ground_plane</uri></include>',
             f'<gui><camera name="user_camera"><pose>{grid.width / 2:.1f} {grid.height / 2:.1f} '
             f'{max(grid.width, grid.height) * 1.5:.1f} 0 1.5708 1.5708</pose></camera></gui>']
    for i, (x0, x1, y) in enumerate(shelf_runs(grid)):
        n = x1 - x0 + 1
        parts.append(_box_model(f"shelf_{i}", x0 + n / 2.0, y + 0.5, 0.6, n * 0.96, 0.9, 1.2,
                                (0.45, 0.47, 0.52)))
    cx, cy = cell_center(grid.charger)
    dock_width = (n_robots - 1) * DOCK_SPACING + 1.0          # pad under the parked robots
    parts.append(_box_model("charger", cx, cy, 0.01, dock_width, 0.98, 0.02, (0.95, 0.82, 0.25)))
    parts += [task_marker(t) for t in tasks]
    parts += [robot_model(i, grid, n_robots) for i in range(n_robots)]
    parts.append("</world></sdf>")
    return "\n".join(parts)


def main() -> None:
    import argparse
    from pathlib import Path

    from ._path import ensure_mrta_importable
    ensure_mrta_importable()
    from mrta.config import SimConfig
    from mrta.grid import generate_tasks, shared_warehouse

    ap = argparse.ArgumentParser(description="write the Gazebo world for a seed")
    ap.add_argument("--seed", type=int, default=10)
    ap.add_argument("--out", default="warehouse.world")
    args = ap.parse_args()
    cfg = SimConfig()
    grid = shared_warehouse(cfg.grid)
    tasks = generate_tasks(grid, args.seed, cfg.tasks, cfg.deadlines)
    Path(args.out).write_text(generate_world_sdf(grid, tasks, cfg.robots.n_robots))
    print("wrote", args.out)


if __name__ == "__main__":
    main()
