# Multi-Robot Task Allocation

Centralized, explainable task allocation for 3 robots and 18 tasks in an obstacle-filled warehouse:
A* paths, battery and deadline feasibility checks, and a normalized utility score. Three policies
(Nearest-Task, Priority-Only, Normalized Utility) are compared over seeds 10-100. A ROS 2 / Gazebo
front end shows the robots moving.

Specification: `Multi-Robot Task Allocation.pdf` (course presentation).

## Layout

```
mrta/            pure Python core (no ROS imports): config, grid, astar, feasibility, scoring,
                 policies, simulation, evaluation, __main__ (entry point)
mrta_ros/        ROS 2 Humble ament_python package: world generator, allocator node, launch file
mrta_gazebo_text/  ament_cmake package: Gazebo visual plugin that draws the text labels (C++)
tests/           unittest suite (56 tests)
outputs/         generated CSVs and plots
```

## Tested environment

| Component | Version |
|---|---|
| Ubuntu (WSL2 distro `Ubuntu-22.04`) | 22.04.5 |
| ROS 2 | Humble |
| **Gazebo Classic** | **11.10.2** (`gazebo --version`) |
| Python (WSL / Windows) | 3.10.12 / 3.14 (core and tests pass on both) |

Gazebo Classic has no `ros_gz_bridge` (that targets Gazebo Fortress/Ignition). On Humble + gazebo11
the bridge between Gazebo and ROS 2 is **`gazebo_ros_pkgs`**: Gazebo plugins that publish and
subscribe to ROS 2 topics directly. This project uses `libgazebo_ros_planar_move.so` (cmd_vel in,
odometry out), plus `libgazebo_ros_init`/`factory` from `gazebo.launch.py` (clock, delete_entity).

## Install

Core, tests and evaluation need only Python 3.10+ and matplotlib (plots; the numbers need nothing):

```bash
pip install -r requirements.txt
```

ROS 2 / Gazebo (Ubuntu 22.04, e.g. WSL2 with WSLg for the GUI):

```bash
sudo apt install ros-humble-desktop ros-humble-gazebo-ros-pkgs python3-colcon-common-extensions \
                 build-essential cmake
```

`build-essential` and `cmake` are needed because `mrta_gazebo_text` is a small C++ plugin. It uses the
Gazebo and OGRE headers that come with `gazebo_ros_pkgs` (`libgazebo-dev`).

## Reproduce the evaluation

From the repository root (no ROS needed):

```bash
python -m mrta            # 10 seeds x 3 policies = 30 simulations, table + comparison with the PDF
python -m mrta --sweep    # also prints completion vs deadline tightness
python -m unittest discover -s tests -t .
```

Writes to `outputs/`: `runs.csv` (per seed and policy), `summary.csv`, `execution_log.csv` (tick, robot,
position, state, battery, task for every run), `assignments.csv` (every decision with the utility
terms), `comparison.png`, `battery.png` (battery vs time, seed 10, all policies).
Everything is seeded (`random.Random(seed)`), so reruns are identical.

## Launch the Gazebo simulation

Run these in a WSL distro that has ROS 2 Humble, which here is **`Ubuntu-22.04`**, not the default
`Ubuntu` distro (26.04, no ROS: `colcon: command not found`). Open it from PowerShell with
`wsl -d Ubuntu-22.04`, or pick "Ubuntu-22.04" in Windows Terminal's tab menu.

```bash
cd /mnt/c/Users/elam2/OneDrive/Documents/project/AI   # the repo root, as seen from WSL
source /opt/ros/humble/setup.bash
colcon build --base-paths mrta_ros mrta_gazebo_text \
  --build-base ~/mrta_ws/build --install-base ~/mrta_ws/install
source ~/mrta_ws/install/setup.bash
export MRTA_ROOT=$PWD                            # lets the node import the `mrta` package

ros2 launch mrta_ros sim.launch.py seed:=10 policy:=utility gui:=true
```

Use `MRTA_ROOT`, not `PYTHONPATH`: putting the repo root on `PYTHONPATH` made `ros2` itself crash with
`PackageNotFoundError: ros2cli` when the repo is on the Windows drive (`/mnt/c/...`).

Arguments: `seed` (10-100 or any int), `policy` (`nearest|priority|utility`), `gui` (`true` opens
gzclient), `tick_sec` (sim seconds per grid move; default 1.0, i.e. 1 m/s; use `2.0` for half that
speed, `0.5` for a fast run), `exit_when_done`. Arguments are validated before Gazebo starts (a
bad `policy`, `seed`, `tick_sec` or `gui` fails in under a second with a one-line message). If
`mrta_gazebo_text` is not built, the launch prints a warning and runs without labels. The replay
starts about 3 s after the robots come online. Zoom out with the mouse wheel if the whole warehouse
is not in view.

**What you see in Gazebo**

- Each robot has a label in its own colour: `robotN <battery>%` with its current activity on the line
  above (`to task_5`, `at task_5` while servicing, `to charger`, `charging`, `idle`, `done`). It
  updates every tick.
- Every task marker is named `task_<n>` (the id used in the logs and CSVs). The marker colour is the
  priority, green (1) to red (5), and its size grows with priority. A marker disappears when its task
  is completed, so the markers left at the end are the tasks that were never done.
- Robots are parked side by side on the yellow charger dock at the start and end. In the simulation
  they share one charger cell, so the dock spacing is only visual: the offset fades out within one
  cell of the charger and away from it every robot sits exactly on its simulated cell.

How it works: the launch file writes the world (shelves, charger, 18 task markers, 3 robots) from the
same `Grid` the planner uses. `allocator_node` runs the pure-Python simulation for the chosen seed and
policy, then drives each robot along its simulated cell sequence with a feed-forward + proportional
controller on `/robotN/cmd_vel`, closed on `/robotN/odom`; the robots hold still until the replay
starts. Published: `/robotN/battery` (Float32), `/robotN/state` (String), `/robotN/label` and
`/robotN/status` (the two label lines), `/allocation` (one line per decision, with the score
breakdown). Gazebo Classic has no 3D text in SDF, so `mrta_gazebo_text` is a visual plugin built on
Gazebo's `MovableText`: static text for tasks, live text from a ROS 2 topic for robots. It only runs
in `gzclient`; headless runs (`gui:=false`) show no labels but behave identically.

Shutdown note: when the launch ends, `gzserver` can take a few seconds to exit; stale `gzclient`
windows from earlier runs can interfere with a new run, so close the old Gazebo window first.

**What was verified.** Clean `colcon build` of both packages, then headless runs
(`gui:=false exit_when_done:=true tick_sec:=0.5`) for all three policies: nearest (seed 20), priority
(seed 30) and utility (seed 40). Each exited cleanly, removed the marker of every completed task
(11/11, 6/6, 11/11), and parked every robot back on its dock slot. Gazebo odometry distance matched
the simulated moves to within 1-4 m per robot over 36-79 cells. Mean tracking error was 0.8-1.9 cm;
the worst case (0.76 m) is the first move out of the dock at 0.5 s/tick, and otherwise it stays below
15 cm. With the GUI (`gui:=true`, `tick_sec:=1.0`) I confirmed the labels render: each robot shows its
coloured name/battery/status text above it and each marker its `task_<n>` name. That check was a
window capture of one seed-10 utility run, not a frame-by-frame review.

## Private commit log

`tools/commit_log.py` writes `.private/commit_log.md`: for every commit, its message, author, date,
and each file added, modified, deleted or renamed with line counts (add `--patches` for full diffs).
`.private/` is gitignored, so the log is never pushed. It is rebuilt from `git log` each time, so
there are no duplicates, even after an amend or rebase.

```bash
python tools/commit_log.py                  # write or refresh the log now
python tools/commit_log.py --install-hook   # refresh it automatically after every commit
```

The hook is installed in `.git/hooks/post-commit`, which git does not version, so each clone needs
the `--install-hook` command once. It never overwrites a different existing hook.

## Interpreting the utility-score breakdown

`U(r,t) = 0.30 P + 0.25 U + 0.20 B + 0.15 D + 0.10 C`, every term normalized to [0, 1] (1 = most
attractive) and the weights sum to 1, so each weight is the maximum score share of that term and the
total is also in [0, 1].

| Term | Meaning | Normalization |
|---|---|---|
| P | priority | (priority - 1) / 4 |
| U | urgency | exp(-slack / 20), slack = deadline - earliest finish; zero slack gives 1 |
| B | battery reserve | (battery after path + service + return - reserve) / (100 - reserve) |
| D | path preference | 1 - A* path length to task / longest A* trip from the charger |
| C | faster completion | 1 - (A* length + service) / (longest trip + longest service) |

A log line reads `P=0.75*0.30 + U=0.58*0.25 + ... = 0.650`: each term is `normalized value * weight`,
and the sum is the score. In `assignments.csv` the columns `P,U,B,D,C` hold the normalized terms. Read
a decision by finding the biggest contribution: a high-priority task far away is usually driven by P
and U despite a low D; a nearly-empty battery shows up as a small B.

## Chosen parameters (the PDF does not fix these)

All live in `mrta/config.py`, each with a comment giving its reason.

| Parameter | Value | Why |
|---|---|---|
| Grid | 20 x 20 | trips of about 14 cells make battery and deadlines matter |
| Layout | one fixed map, 8-12 shelf blocks of 4x2 (64-96 cells, 16-24%), 2-cell aisles, `layout_seed=7` | single shared map, independent of the scenario seed; generator checks charger free and all free cells connected |
| Charger | cell (0, 0) | rule: free corner, so no shelf conflict |
| Battery drain | 1.0 % per move, 0.5 % per service tick, 0 idle | about 5 tasks per charge, so energy limits bind |
| Charging | +5 % per tick at the charger, robot must be full to take a task | simple, full recharge in 20 ticks |
| Battery reserve | 5 % must remain after task and return trip | safety floor |
| Deadline | `A*(charger, task) + service + slack(priority) * jitter`, slack 90/75/60/45/30 for priority 1-5, jitter U(0.7, 1.3), times `scale` | critical tasks are the time-pressured ones |
| Deadline `scale` | **0.3** | see "How the deadline scale was chosen" |
| Feasibility | battery covers path + service + return (reserve kept) **and** `now + path + service <= deadline` | per the PDF |
| Service time | 2-8 ticks | |

Tasks: 18 per seed, distinct free cells reachable from the charger, priorities 1-5; high priority
means 4 or 5. Task attributes change with the seed; the map never does.

### How the deadline scale was chosen

With the table's raw slacks (`scale=1.0`) completion was 86-92%, far above the PDF's ~54%, so the
constraints barely bound. I swept `scale` (below) and set the default to 0.3, a regime where deadlines
clearly bind and results are in the PDF's range. **This was chosen after seeing the sweep, to
stress the policies. It was not fitted to the PDF's numbers**, and no parameter was tuned to any policy.

## Results (measured, seeds 10-100, 30 simulations)

| Policy | Mean completion % | Std | Tasks done | High-priority % | Mean makespan (ticks) |
|---|---|---|---|---|---|
| Nearest-Task | 64.44 | 5.09 | 116 / 180 | 34.58 | 55.3 |
| Priority-Only | 46.11 | 8.26 | 83 / 180 | 76.49 | 54.6 |
| Normalized Utility | 56.11 | 7.64 | 101 / 180 | 85.18 | 56.3 |

Every simulation completed, with zero missed deadlines and no negative battery on any run.

### Comparison with the PDF

| Policy | Measured | PDF | Difference |
|---|---|---|---|
| Nearest-Task | 64.44 | 53.89 | +10.55 |
| Priority-Only | 46.11 | 53.89 | -7.78 |
| Normalized Utility | 56.11 | 54.45 | +1.66 |

The PDF's 53.89% and 54.45% are 97/180 and 98/180 tasks, so its 0.56% gain is exactly **one extra
task over 10 scenarios**.

- **Claim 1: utility improves completion by 0.56%.** **Not reproduced.** In this implementation
  Nearest-Task completes 15 more tasks than utility (64.44% vs 56.11%). The sweep below shows utility
  does not beat the best baseline at any deadline scale tested.
- **Claim 2: utility matches the best baseline on high-priority completion.** **Holds, and more.**
  Utility completes 85.18% of high-priority tasks against 76.49% for the best baseline (Priority-Only);
  Nearest-Task manages 34.58%. The trade-off is lower overall completion than Nearest-Task.
- **The two baselines are not equal here**, unlike the PDF's identical 53.89%. Nearest-Task favours
  cheap short tasks and finishes many; Priority-Only chases far critical tasks and wastes travel.

Why the numbers differ: the PDF does not give its deadline formula, battery model, layout or task
distributions, so my values differ, and the ranking turns out to depend on them. Sensitivity to
deadline tightness (mean completion %):

| `scale` | Nearest | Priority | Utility | Utility minus best baseline |
|---|---|---|---|---|
| 1.00 | 92.22 | 86.11 | 86.67 | -5.56 |
| 0.60 | 82.78 | 70.00 | 74.44 | -8.33 |
| 0.40 | 72.78 | 57.22 | 62.22 | -10.56 |
| **0.30 (default)** | 64.44 | 46.11 | 56.11 | -8.33 |
| 0.20 | 51.67 | 42.22 | 45.56 | -6.11 |
| 0.10 | 35.56 | 31.67 | 35.00 | -0.56 |

(`python -m mrta --sweep` reproduces this table.) With a standard deviation of 5-8 points over only 10
scenarios, a difference of one task (0.56 points) is far inside the noise, so the PDF's gain could not
be distinguished from zero in any case.

## Limitations

- **Only 10 randomized scenarios** (seeds 10-100); per-policy standard deviation is 5-8 points.
- **A single static shared warehouse layout**, one map for every scenario; results may not transfer to
  other layouts.
- **Static obstacles only.**
- **No physical hardware**; Gazebo robots are kinematic boxes (planar-move plugin) replaying the
  simulated schedule, so Gazebo is a visualization of the decisions, not an independent test.
- The PDF's battery, charging, deadline and layout details are unspecified, so absolute numbers are
  not comparable with it (see above).
- Out of scope per the specification, left as marked `EXTENSION POINT` comments only: dynamic task
  arrivals (`Task.release` fixed at 0), decentralized auctions (`Policy` subclass), robot-robot
  collision avoidance (robots in Gazebo can pass through each other).
