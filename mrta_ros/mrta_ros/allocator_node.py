"""ROS 2 node: run the allocator, then drive the Gazebo robots along the simulated schedule.

The pure-Python simulator (`mrta.simulation`) decides who does what and when. This node
replays that timeline in Gazebo: every tick (`tick_sec` seconds of sim time) each robot's
target is the cell it occupies in the simulation, interpolated between ticks, and a
feed-forward + proportional controller sends `cmd_vel` to libgazebo_ros_planar_move.
Gazebo odometry closes the loop, so the robots visibly move through the aisles.

Topics (namespace robotN): cmd_vel (out), odom (in), battery (std_msgs/Float32),
state, label and status (std_msgs/String; label/status are the two text lines drawn above the
robot in Gazebo). Global: /allocation (std_msgs/String, one line per decision).
EXTENSION POINT: robot-robot collision avoidance would modify the target here.
"""
from __future__ import annotations

import math

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from std_msgs.msg import Float32, String

from ._args import parse_run_args
from ._path import ensure_mrta_importable
from .world_gen import cell_center, robot_label_topic, robot_offset, robot_status_topic

ensure_mrta_importable()
from mrta.config import SimConfig  # noqa: E402
from mrta.grid import generate_tasks, shared_warehouse  # noqa: E402
from mrta.policies import make_policy  # noqa: E402
from mrta.simulation import simulate  # noqa: E402


STATE_TEXT = {"idle": "idle", "return": "to charger", "charge": "charging",
              "retired": "done"}


class AllocatorNode(Node):
    def __init__(self):
        super().__init__("allocator_node")
        self.declare_parameter("seed", 10)
        self.declare_parameter("policy", "utility")
        self.declare_parameter("tick_sec", 1.0)          # sim seconds per simulator tick (1 cell/s)
        self.declare_parameter("kp", 3.0)                # position gain (1/s)
        self.declare_parameter("max_speed", 4.0)         # m/s clamp
        self.declare_parameter("startup_delay", 3.0)     # sim seconds after odom is up
        self.declare_parameter("delete_markers", True)   # remove a task's marker when done
        self.declare_parameter("exit_when_done", False)

        seed, policy, self.tick_sec, _ = parse_run_args(
            self.get_parameter("seed").value, self.get_parameter("policy").value,
            self.get_parameter("tick_sec").value)
        self.kp = float(self.get_parameter("kp").value)
        self.max_speed = float(self.get_parameter("max_speed").value)
        self.startup_delay = float(self.get_parameter("startup_delay").value)
        self.exit_when_done = bool(self.get_parameter("exit_when_done").value)

        cfg = SimConfig()
        grid = shared_warehouse(cfg.grid)
        tasks = generate_tasks(grid, seed, cfg.tasks, cfg.deadlines)
        self.result = simulate(grid, tasks, make_policy(policy, cfg.scoring), cfg, seed)
        self.n = cfg.robots.n_robots
        m = self.result.metrics
        self.get_logger().info(
            f"policy={policy} seed={seed}: simulated {m['completed']}/{m['tasks']} tasks, "
            f"{m['ticks']} ticks, {m['total_distance']} cells travelled")

        # per-robot trajectory, battery and state per tick, from the simulator's execution log
        self.last = max(row[0] for row in self.result.log)
        self.traj = {i: [None] * (self.last + 1) for i in range(self.n)}
        self.bat = {i: [0.0] * (self.last + 1) for i in range(self.n)}
        self.state = {i: [""] * (self.last + 1) for i in range(self.n)}
        self.task = {i: [-1] * (self.last + 1) for i in range(self.n)}
        for tick, rid, x, y, st, battery, task_id in self.result.log:
            self.traj[rid][tick] = (x, y)
            self.bat[rid][tick] = battery
            self.state[rid][tick] = st
            self.task[rid][tick] = task_id
        self.offsets = [robot_offset(i, self.n) for i in range(self.n)]
        self.charger = grid.charger

        # events by tick: decisions and completions
        self.events: dict = {}
        for a in self.result.assignments:
            self.events.setdefault(a.tick, []).append(
                ("assign", f"t={a.tick} robot{a.robot} -> task {a.task} (priority {a.priority}, "
                           f"path {a.path_len}, battery after {a.battery_after:.1f}%, "
                           f"slack {a.slack}) {a.explanation}"))
        for k in self.result.tasks:
            if k.completed_at is not None:
                self.events.setdefault(k.completed_at, []).append(
                    ("done", f"t={k.completed_at} task {k.id} completed "
                             f"(deadline {k.deadline})", k.id))

        self.odom = {}
        self.cmd_pub, self.bat_pub, self.state_pub, self.label_pub = {}, {}, {}, {}
        self.status_pub = {}
        self.label_text = {i: None for i in range(self.n)}
        self.label_sent = {i: -1e9 for i in range(self.n)}
        for i in range(self.n):
            ns = f"/robot{i}"
            self.cmd_pub[i] = self.create_publisher(Twist, f"{ns}/cmd_vel", 10)
            self.bat_pub[i] = self.create_publisher(Float32, f"{ns}/battery", 10)
            self.state_pub[i] = self.create_publisher(String, f"{ns}/state", 10)
            self.label_pub[i] = self.create_publisher(String, robot_label_topic(i), 10)
            self.status_pub[i] = self.create_publisher(String, robot_status_topic(i), 10)
            self.create_subscription(Odometry, f"{ns}/odom", self._odom_cb(i), 10)
        self.alloc_pub = self.create_publisher(String, "/allocation", 10)

        self.delete_client = None
        if self.get_parameter("delete_markers").value:
            from gazebo_msgs.srv import DeleteEntity
            self.DeleteEntity = DeleteEntity
            self.delete_client = self.create_client(DeleteEntity, "/delete_entity")

        self.t0 = None
        self.travelled = {i: 0.0 for i in range(self.n)}   # metres, integrated from /robotN/odom
        self.err_max = {i: 0.0 for i in range(self.n)}     # |odom - target| in metres
        self.err_max_at = {i: None for i in range(self.n)}  # (tick, odom, target) of the worst error
        self.err_sum = {i: 0.0 for i in range(self.n)}
        self.err_n = 0
        self.deleted = 0
        self.processed = -1
        self.prev_state = {i: None for i in range(self.n)}
        self.finished = False
        self.create_timer(0.05, self._on_timer)

    def _odom_cb(self, i):
        def cb(msg):
            p = msg.pose.pose.position
            if i in self.odom and self.t0 is not None:
                self.travelled[i] += math.hypot(p.x - self.odom[i][0], p.y - self.odom[i][1])
            self.odom[i] = (p.x, p.y)
        return cb

    def _position(self, i, ticks):
        """World position of robot i at fractional tick `ticks`: its simulated cell (linearly
        interpolated), plus the charger-dock offset faded out over one cell from the charger."""
        k = min(int(ticks), self.last)
        nxt = min(k + 1, self.last)
        frac = ticks - k if k < self.last else 0.0
        (x0, y0), (x1, y1) = self.traj[i][k], self.traj[i][nxt]
        cx = x0 + (x1 - x0) * frac
        cy = y0 + (y1 - y0) * frac
        weight = max(0.0, 1.0 - abs(cx - self.charger[0]) - abs(cy - self.charger[1]))
        ox, oy = self.offsets[i]
        wx, wy = cell_center((cx, cy))
        return wx + ox * weight, wy + oy * weight

    def _target(self, i, ticks, running):
        """Target position and feed-forward velocity (finite difference of the target path);
        no feed-forward until the replay runs, so robots hold still during the start delay."""
        pos = self._position(i, ticks)
        if not running:
            return pos, (0.0, 0.0)
        h = 0.02                                    # ticks
        nxt = self._position(i, min(ticks + h, float(self.last)))
        dt = (min(ticks + h, float(self.last)) - ticks) * self.tick_sec
        if dt <= 0.0:
            return pos, (0.0, 0.0)
        return pos, ((nxt[0] - pos[0]) / dt, (nxt[1] - pos[1]) / dt)

    def _on_timer(self):
        if self.finished:
            return
        now = self.get_clock().now().nanoseconds / 1e9
        if self.t0 is None:
            for i in range(self.n):             # show the initial labels while waiting for odometry
                self._publish_label(i, 0, now)
            if len(self.odom) < self.n or now <= 0.0:
                return
            self.t0 = now + self.startup_delay
            self.get_logger().info("all robots online; replay starts in "
                                   f"{self.startup_delay:.1f}s of sim time")
        running = now >= self.t0
        ticks = max(0.0, (now - self.t0) / self.tick_sec)
        k = min(int(ticks), self.last)
        while self.processed < k:           # never skip an event if a timer tick is late
            self.processed += 1
            self._emit_events(self.processed)
        for i in range(self.n):
            (tx, ty), (fx, fy) = self._target(i, ticks, running)
            ox, oy = self.odom[i]
            err = math.hypot(tx - ox, ty - oy)
            if err > self.err_max[i]:
                self.err_max[i] = err
                self.err_max_at[i] = (round(ticks, 2), (round(ox, 2), round(oy, 2)),
                                      (round(tx, 2), round(ty, 2)))
            self.err_sum[i] += err
            vx = fx + self.kp * (tx - ox)
            vy = fy + self.kp * (ty - oy)
            speed = math.hypot(vx, vy)
            if speed > self.max_speed:
                vx, vy = vx * self.max_speed / speed, vy * self.max_speed / speed
            cmd = Twist()
            cmd.linear.x, cmd.linear.y = vx, vy
            self.cmd_pub[i].publish(cmd)
            self.bat_pub[i].publish(Float32(data=float(self.bat[i][k])))
            self._publish_label(i, k, now)
        self.err_n += 1
        if ticks >= self.last + 2:
            self._finish()

    def _publish_label(self, i, tick, now):
        """Text shown above robot i in Gazebo: name, battery %, current task or activity."""
        tid, st = self.task[i][tick], self.state[i][tick]
        if tid >= 0:
            status = f"{'at' if st == 'service' else 'to'} task_{tid}"
        else:
            status = STATE_TEXT.get(st, st or "idle")
        text = (f"robot{i} {self.bat[i][tick]:.1f}%", status)
        # resend about once a second so a gzclient that starts late still gets the current text
        if text != self.label_text[i] or now - self.label_sent[i] > 1.0:
            self.label_pub[i].publish(String(data=text[0]))
            self.status_pub[i].publish(String(data=text[1]))
            self.label_text[i], self.label_sent[i] = text, now

    def _emit_events(self, tick):
        for i in range(self.n):
            st = self.state[i][tick]
            if st != self.prev_state[i]:
                self.state_pub[i].publish(String(data=st))
                self.get_logger().info(f"t={tick} robot{i} state={st} "
                                       f"battery={self.bat[i][tick]:.1f}% pos={self.traj[i][tick]}")
                self.prev_state[i] = st
        for ev in self.events.get(tick, []):
            self.get_logger().info(ev[1])
            self.alloc_pub.publish(String(data=ev[1]))
            if ev[0] == "done":
                self._delete_marker(ev[2])

    def _delete_marker(self, task_id):
        if self.delete_client is None or not self.delete_client.service_is_ready():
            return
        req = self.DeleteEntity.Request()
        req.name = f"task_{task_id}"
        future = self.delete_client.call_async(req)

        def done(f):
            if f.result() is not None and f.result().success:
                self.deleted += 1
            else:
                self.get_logger().warning(f"could not delete marker task_{task_id}")
        future.add_done_callback(done)

    def _finish(self):
        self.finished = True
        for i in range(self.n):
            self.cmd_pub[i].publish(Twist())
        m = self.result.metrics
        self.get_logger().info(
            f"replay finished: {m['completed']}/{m['tasks']} tasks "
            f"({m['completion_rate']:.1f}%), high-priority {m['high_priority_rate']:.1f}%, "
            f"makespan {m['makespan']} ticks")
        for i in range(self.n):
            self.get_logger().info(
                f"robot{i}: simulated {sum(1 for a, b in zip(self.traj[i], self.traj[i][1:]) if a != b)} "
                f"cell moves, Gazebo odometry travelled {self.travelled[i]:.1f} m, tracking error "
                f"mean {self.err_sum[i] / max(self.err_n, 1):.3f} m / max {self.err_max[i]:.3f} m "
                f"(at tick/odom/target {self.err_max_at[i]}), "
                f"final position {self.odom[i][0]:.2f}, {self.odom[i][1]:.2f}")
        self.get_logger().info(f"task markers removed in Gazebo: {self.deleted}/{m['completed']}")
        if self.exit_when_done:
            raise SystemExit(0)


def main(args=None):
    rclpy.init(args=args)
    node = AllocatorNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, SystemExit):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
