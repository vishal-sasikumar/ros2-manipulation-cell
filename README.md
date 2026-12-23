# ROS 2 Manipulation Cell

[![CI](https://github.com/vishal-sasikumar/ros2-manipulation-cell/actions/workflows/ci.yml/badge.svg)](https://github.com/vishal-sasikumar/ros2-manipulation-cell/actions/workflows/ci.yml)

A simulated pick-and-place work cell: ROS 2 Jazzy, MoveIt 2 and Gazebo Harmonic.

**Status:** in progress. Results will be added only after they are measured.

## Packages

| Package | Purpose |
|---|---|
| `manip_cell_interfaces` | The `PickPlace` action shared by all nodes |
| `manip_cell_bringup` | Robot model, controllers and launch files |
| `manip_cell_skills` | C++ lifecycle node for the pick and place skill |
| `manip_cell_tasks` | Python task manager: job list, retries and cycle log |
| `manip_cell_panel` | Web operator panel: Start, Home, Cancel and live status |

## Build

    cd ~/manip_ws
    colcon build --symlink-install
    source install/setup.bash

## Run

    ros2 launch manip_cell_bringup cell.launch.py

This opens Gazebo and RViz. Use the MotionPlanning panel in RViz to plan and execute a motion.

To run the job list, wait until the terminal shows `[pick_place_node]: Active`, then use a second terminal:

    ros2 run manip_cell_tasks task_manager

Every attempt is saved to a CSV file in `~/manip_logs`.

## Diagnostics

`pick_place_node` publishes its health on `/diagnostics` once per second:

| Status | Shows |
|---|---|
| Heartbeat | Lifecycle state, and a counter that keeps rising while the node works |
| Goals | Successes, failures by type, last and average cycle time |
| Joint limits | Distance of each arm joint to its nearest limit |

## Operator panel

The launch file also starts a web panel. Open http://localhost:8000 while the cell is running.

The browser talks to ROS through rosbridge. It can read three topics and call three services
(start, home and cancel), so it cannot command the arm directly. Only this computer can connect.

## Tests

    colcon test
    colcon test-result --verbose

The launch test starts the whole cell without windows and lets the arm move a part, so
stop any running cell first.

## Docker

Run the cell without a display:

    docker build -t manip-cell .
    docker run --rm --name cell manip-cell

Then run the job list from a second terminal:

    docker exec cell bash -c 'source /ws/install/setup.bash && ros2 run manip_cell_tasks task_manager'
