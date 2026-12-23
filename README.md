# ROS 2 Manipulation Cell

[![CI](https://github.com/vishal-sasikumar/ros2-manipulation-cell/actions/workflows/ci.yml/badge.svg)](https://github.com/vishal-sasikumar/ros2-manipulation-cell/actions/workflows/ci.yml)

A simulated robot cell that picks parts off a table and places them where a job list says. A Panda arm runs in Gazebo Harmonic, MoveIt 2 plans its motions, and an operator runs the cell from a web page.

![The arm moves the green part and brings it back, while the web panel shows its live status](docs/cell_demo.gif)

## Results

| Measure | Result |
|---|---|
| Successful cycles | 50 of 50 |
| Mean cycle time | 8.3 s |
| Median cycle time | 8.0 s |
| Fastest and slowest cycle | 7.5 s and 12.3 s |

This was the first full run of the benchmark, at commit `781f98d`, without Gazebo or RViz windows, on a laptop with Ubuntu 24.04 in WSL2. No cycle needed a retry. The raw log is in [docs/benchmark.csv](docs/benchmark.csv).

The run moved one part back and forth between two known positions, in simulation. Fifty successes do not prove that the cell never fails: the true failure rate could still be up to about 6% (95% confidence).

## How it works

```mermaid
flowchart TB
  Panel[Web panel] -->|start, home, cancel| Operator[cell_operator<br>Python]
  Operator -->|PickPlace action| Skill[pick_place_node<br>C++ lifecycle node]
  Skill -->|plan and execute| MoveIt[MoveIt 2]
  Skill -->|open, close| Control[ros2_control]
  MoveIt -->|trajectory| Control
  Control --> Gazebo[Panda in Gazebo]
  Skill -->|"/diagnostics"| Panel
```

For each goal, `pick_place_node`:

1. checks the goal, and reports why if it is invalid
2. **approach:** opens the gripper and moves above the part, planned around the table
3. **grasp:** moves straight down, closes, and checks from the finger position that it holds the part
4. **lift:** moves straight up and checks the grip again
5. **place:** carries the part to its target, puts it down and backs away

| Package | Purpose |
|---|---|
| `manip_cell_interfaces` | `PickPlace` action and `CellStatus` message |
| `manip_cell_skills` | C++ lifecycle node: action server, MoveIt motions, diagnostics |
| `manip_cell_tasks` | Python task manager: job list, retries, cycle log, operator services |
| `manip_cell_panel` | Web operator panel, connected through rosbridge |
| `manip_cell_bringup` | Robot model, controllers, Gazebo world, launch files |

## Design decisions

- **Retry only while the gripper is empty.** A new attempt starts by opening the gripper. Once it may hold a part, a failure stops the job list, because a retry would drop the part.
- **Never trust a grasp without checking.** If the fingers close further than the part allows, the goal fails with `GRASP_FAILED`.
- **The held part is attached in MoveIt,** so the planner keeps the part away from the table too, and not only the hand.
- **The work runs in its own thread,** so the node still answers a cancel request while the arm moves.
- **The browser cannot command the arm.** It can read three topics and call three services. Silence counts as an error: without a heartbeat for three seconds, the panel says so.

## Problems found by testing

- **The part slid sideways in the grip.** Both fingers pushed equally hard, so nothing kept it centered. The gripper now closes, checks the width, and then holds just inside the part's surface.
- **Some random paths dipped too low.** MoveIt rejected them, because the held part would have touched the table. The node now compares several paths, keeps the shortest, and tries again if one is rejected.
- **The panel reported a dead robot while the arm was moving.** The page limited how often it received `/diagnostics`. Several nodes share that topic, so the heartbeat was sometimes dropped.

## Run it

You need Ubuntu 24.04 with ROS 2 Jazzy.

```bash
mkdir -p ~/manip_ws/src && cd ~/manip_ws/src
git clone https://github.com/vishal-sasikumar/ros2-manipulation-cell.git
cd ~/manip_ws
sudo apt update && rosdep update
rosdep install --from-paths src --ignore-src -y
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
ros2 launch manip_cell_bringup cell.launch.py
```

When the terminal shows `[pick_place_node]: Active`, open http://localhost:8000 and press **Start**.

To repeat the benchmark, start the cell with `headless:=true rviz:=false`, and run this in a second terminal:

```bash
source ~/manip_ws/install/setup.bash
ros2 run manip_cell_tasks task_manager --ros-args -p repeat:=25
```

### Docker

This runs the cell without a display:

```bash
docker build -t manip-cell .
docker run --rm --name cell manip-cell
```

Then run the job list from a second terminal:

```bash
docker exec cell bash -c 'source /ws/install/setup.bash && ros2 run manip_cell_tasks task_manager'
```

## Tests

```bash
colcon test
colcon test-result --verbose
```

There are 72 test cases: GoogleTest for the C++ code, pytest for the Python code, and a launch test that starts the whole cell and moves a part. Every push runs them in GitHub Actions, builds the Docker image, and runs the job list inside it. Stop any running cell before you run the tests.

## Limits

- Simulation only. This code has not run on a real arm.
- Part positions come from the job list. There is no camera, so the cell cannot find a part that has moved.
- MoveIt knows about the table and the held part, but not about the other parts on the table.
- Cancel is a software stop. A real cell also needs an emergency stop button.
- The heartbeat uses simulation time, so it stops when Gazebo is paused.
- A cycle counts as successful when every motion and grip check passes. The final position of the part is not measured.
