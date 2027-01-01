# esasim_ros2_sim
English | [日本語](README-ja.md)

## Overview
![A rover driving to a goal, replayed after the run](doc/replay.jpg)

Blocks and ROS 2 packages that run a ROS 2 simulation from an [EsaSim](https://esacode.com)
flow: your nodes drive a robot in a simulator under conditions you write down, and every run
leaves a recording, numbers and a pass or fail.

It is meant for evaluating nodes again and again, not for tuning them by hand: do that with
RViz and the simulator's window on your own machine, then put the result here. One run of a
flow does this:

1. starts the simulator on an EsaSim worker and spawns your URDF,
2. starts your nodes with the command you give (a `ros2 launch` line),
3. runs for a set time of simulation, once or for a list of scenarios,
4. records the joint states, the robot's pose and, if asked, a rosbag,
5. judges each scenario, and makes a 3D replay and a video of it.

The simulator is reached only through
[simulation_interfaces](https://github.com/ros-simulation/simulation_interfaces) and the
robot's own topics, so another simulator that speaks them can take its place. The one used
and tested is [mujoco_ros2_sim](https://github.com/hijimasa/mujoco_ros2_sim).

## Requirements
- Ubuntu 24.04 and ROS 2 Jazzy (the only combination tested)
- simulation_interfaces 2.1.0, built from source (the Jazzy apt package is 1.5.1)
- [mujoco_ros2_sim](https://github.com/hijimasa/mujoco_ros2_sim) and
  [simulation_ros2_utils](https://github.com/REACT-ROBOT/simulation_ros2_utils)
- rosbag2 with the mcap storage, for the Record setting
- An EsaSim workspace, and an EsaSim worker on the machine that has the ROS 2 workspace

## Installation
Build the packages in a ROS 2 workspace on the machine of the EsaSim worker.

```bash
cd ~/ros2_ws/src
git clone --branch 2.1.0 https://github.com/ros-simulation/simulation_interfaces
git clone https://github.com/REACT-ROBOT/simulation_ros2_utils
git clone https://github.com/hijimasa/mujoco_ros2_sim
git clone https://github.com/hijimasa/esasim_ros2_sim
cd ~/ros2_ws
colcon build --packages-up-to esasim_ros2_sim
source install/setup.bash
```

| Package | What it holds |
|---|---|
| `esasim_ros2_sim` | Metapackage |
| `esasim_ros2_sim_bringup` | The launch file that starts the simulator |
| `esasim_ros2_sim_bridge` | The tools the blocks run: spawning, recording, starting and stepping the simulator |
| `esasim_ros2_sim_examples` | Nodes to evaluate, as an example: `go_to_goal` drives a rover to a point, `diff_drive_cmd_vel` turns its `cmd_vel` into wheel commands |

## Setting up EsaSim
The blocks are not in EsaSim's library: you add them to your own workspace.

1. **Add the blocks.** Each folder of [blocks/](blocks/) is one block: `block.json` is its
   definition (name, ports, settings) and `backend.py` its code (`frontend.js` for a view).
   Make a block of each with EsaSim's Block Editor
   ([custom blocks](https://esacode.com/docs/custom-blocks)), or let an AI assistant do it
   through EsaSim's [MCP server](https://esacode.com/docs/mcp): its `save_block` tool takes
   the fields of `block.json` and the code.
2. **Add the robot.** Put the URDF in the project's assets, for example
   `robots/rover.urdf` (the example uses `mujoco_ros2_sim_tests/test/urdf/rover.urdf` of
   mujoco_ros2_sim).
3. **Make the flow.** [flows/rover-drive-to-goal.json](flows/rover-drive-to-goal.json) is the
   graph of the example below, in EsaSim's flow format (what the MCP server's `create_flow`
   takes). The node types that start with `ws-` are the blocks of step 1: change them if
   your workspace gave the blocks other ids.
4. **Check the Setup file.** The blocks that use ROS 2 have a setting "Setup file", the
   `setup.bash` of the workspace built above (default `~/ros2_ws/install/setup.bash`).

| Block | What it does |
|---|---|
| [ros2-simulation](blocks/ros2-simulation/) | Starts the simulator, spawns the URDF, starts your nodes, runs for a set time of simulation, and records the joint states with the robot's pose (`.jsonl`) and a rosbag |
| [evaluate-drive-to-goal](blocks/evaluate-drive-to-goal/) | Judges a recorded drive of a mobile robot: arrived at the goal, in time, upright. Gives `metrics.json`, `results.csv` and `path.csv` |
| [urdf-to-robot-model](blocks/urdf-to-robot-model/) | Turns the URDF into the robot model EsaSim's 3D view draws |
| [robot-states-to-3d-scene](blocks/robot-states-to-3d-scene/) | Turns the robot model and the recording into a 3D scene, for the 3D view and the Render block |
| [stream-diagnostics](blocks/stream-diagnostics/) | A view that measures how late live values reach the browser |

## Example: a rover drives to a goal
The example flow runs the `go_to_goal` node of `esasim_ros2_sim_examples` in five scenarios
and judges each one.

```
URDF ─┬─ ROS 2 simulation ─┬─ Evaluate drive to goal ─── numbers, table, charts
      │                    │            │
      └─ Robot model ──────┴─ Robot states to 3D scene ─┬─ 3D view
                                                        └─ Render ─── Video
```

Settings of `ros2-simulation`:

| Setting | Value |
|---|---|
| Launch | `ros2 launch esasim_ros2_sim_examples rover_go_to_goal.launch.py goal_x:={goal_x} goal_y:={goal_y}` |
| Seconds it runs | 25 |
| Entity name | rover |
| Lockstep | `/rover/joint_command` |
| Record (rosbag) | `/clock /rover/cmd_vel /rover/ground_truth /rover/joint_states /rover/joint_command` |
| Scenarios | as below |

```
near      goal_x=1  goal_y=0
diagonal  goal_x=3  goal_y=2
behind    goal_x=-2 goal_y=1
turned    goal_x=3  goal_y=2 pose="0 0 0 3.14"
far       goal_x=9  goal_y=0
```

`evaluate-drive-to-goal` has Goal `{goal_x} {goal_y}`, Tolerance 0.1, Time limit 15 and
Largest tilt 10. Its `results.csv` has one row per scenario:

| scenario | passed | final_distance_m | time_to_goal_s | max_tilt_deg |
|---|---|---|---|---|
| near | 1 | 0.049 | 2.60 | 0.79 |
| diagonal | 1 | 0.049 | 7.92 | 0.84 |
| behind | 1 | 0.049 | 6.48 | 0.57 |
| turned | 1 | 0.049 | 9.12 | 0.58 |
| far | 0 | 0.049 | 18.60 | 0.79 |

`far` arrives, but not within the 15 seconds, so the run as a whole does not pass
(`metrics.json` has `passed` 0, `scenarios_passed` 4).

## Evaluating your own nodes
- Put the command that starts your nodes in "Launch". It runs in the workspace of the Setup
  file once the robot is spawned, and is stopped with the run.
- Give your nodes `use_sim_time:=true`.
- Write the conditions in "Scenarios", one run per line: a name, then `key=value` pairs.
  - `seconds`, `pose`, `realtime_factor`, `world`, `launch` and `commands` replace the
    setting of that name.
  - Every key fills `{key}` in Launch and Commands, and in the Goal of
    `evaluate-drive-to-goal`.
  - The simulator is started afresh for each scenario. The outputs are `<name>.jsonl` each
    and `scenarios.json` with the values.
- `evaluate-drive-to-goal` judges a drive to a point. For another task, write a block that
  reads the same recording: one JSON object per line, `{"t": seconds, "<joint>": position,
  "base:x": ..., "base:y": ..., "base:z": ..., "base:yaw": ..., "base:pitch": ...,
  "base:roll": ...}`.

## How a run goes
### The start
The simulator starts paused. It plays once the robot is spawned, your nodes are up and the
rosbag recorder listens, so the time your nodes take to start is in neither the results nor
the recording.

- "Ready" means that the ROS graph (nodes, topics, publishers, subscribers) has not changed
  for the "Quiet time before the start" (2 seconds by default). Make it longer for nodes
  that start slowly. After that time plus 30 seconds the run starts anyway, and the log says
  why it waited.
- The time `t` of the recording is 0 when the simulation starts.

### Lockstep, or by the clock
By default the simulator runs by the clock, at the "Real-time factor", and does not wait for
your nodes. Two runs of the same scenario then differ a little, and more at a higher factor.

With "Lockstep" set to the topics your nodes answer on (`/rover/joint_command` in the
example), the simulator takes one step (0.02 s), waits for a new message on each topic, then
takes the next. A run then repeats itself exactly: the example gave the same recording, byte
for byte, in 10 runs on one machine and in repeated runs on EsaSim.

- The speed is that of your nodes' answers (2 to 7 times real time in the example); the
  Real-time factor is not used.
- The topic must carry one message per step. For nodes with a longer period, set
  "Lockstep: steps per cycle" (5 for a period of 0.1 s).
- A step that gets no answer within "Lockstep: timeout" goes on without it. The log and the
  result count them (`sync_unanswered`): a run where it is not 0 was not in lockstep.
- Only the topics you name are waited for. Nodes on the way to them are included; a node on
  a side branch is not.

Ten runs of the example (goal (3, 2), starting turned away, 14 s) by the clock:

| Real-time factor | Spread of the time to the goal | Final distance |
|---|---|---|
| 1 | 0.00 s | 0.047 to 0.049 m |
| 4 | 0.02 s | 0.045 to 0.047 m |
| 8 | 0.10 s | 0.037 to 0.044 m |
| 16 | 0.14 s | 0.033 to 0.039 m |

Up to 4 the differences did not change a pass or fail. Heavier nodes or a slower machine
differ at lower factors. The recording itself was complete at every factor.

### The recording
- **Joint states and pose.** Each line has the joint positions and, for a robot that moves
  over the floor, its pose at the same time of simulation. The pose is asked of the
  simulator (`/get_entity_state`) and interpolated to the time of the joint state; against
  the simulator's ground truth topic the position differed by 0.5 mm at most, at 16 times
  real time.
- **rosbag.** "Record (rosbag)" takes `all` or topic names. The output "Bags" gets a rosbag2
  folder (`metadata.yaml` and an `.mcap` file) per scenario, stamped with the simulation's
  time, from the first step of the run.

### The replay
`robot-states-to-3d-scene` computes where every link is from the recorded joints, so wheels
and arms move too. Its scene plays in EsaSim's 3D view after the run, one entry per
scenario with its pass or fail, and the Render block turns it into a video per scenario.
"Marker" draws a disc on the floor, such as the goal (`{goal_x} {goal_y}`).

## Command line tools
The tools of `esasim_ros2_sim_bridge` know nothing of EsaSim and run in a terminal as well.

```bash
# Start the simulator
ros2 launch esasim_ros2_sim_bringup sim.launch.py [backend:=mujoco] [world:=<world file>] \
    [start_paused:=true] [realtime_factor:=1.0] [gui:=true]

# Spawn a URDF through /spawn_entity
ros2 run esasim_ros2_sim_bridge spawn_urdf <robot.urdf> <name> [x y z yaw]

# Joint states, with the entity's pose, as JSON lines
ros2 run esasim_ros2_sim_bridge joint_states_jsonl --ros-args \
    -p topic:=/robot/joint_states [-p entity:=<name>] [-p rate:=30.0]

# Set a paused simulator playing once the ROS graph has settled
ros2 run esasim_ros2_sim_bridge play_when_ready --expect-change --settle 2

# Step a paused simulator in lockstep with the nodes
ros2 run esasim_ros2_sim_bridge step_sync --wait /rover/joint_command

# A URDF as the robot model of EsaSim's 3D view (esasim.robot/1)
ros2 run esasim_ros2_sim_bridge urdf_to_robot_json <robot.urdf> <out.robot.json>

# Joint commands from JSON lines on stdin
echo '{"wheel_joint": {"velocity": 2.0}}' | \
    ros2 run esasim_ros2_sim_bridge joint_commands_stdin --ros-args -p topic:=/robot/joint_command
```

Each tool's options are at the top of its source file in
[esasim_ros2_sim_bridge](esasim_ros2_sim_bridge/esasim_ros2_sim_bridge/).

## Known limits
- **Tested with one robot.** Everything here was checked with the example rover and its
  controller on mujoco_ros2_sim. Robots with meshes, other simulators and
  "Lockstep: steps per cycle" other than 1 were not.
- **Live view.** While a run goes on, the 3D view can lag by 10 seconds or more and move in
  bursts, when the worker's messages to EsaSim are late. Judge a run by its recording and
  its replay.
- **Robots with meshes in the 3D view.** A link that is a mesh goes to the view as a model
  file. Until the file has arrived the view draws a box of the link's size, and it keeps
  showing "Reading <file>…" afterwards. Boxes, cylinders and spheres are drawn at once.
- **One run at a time.** Two runs on one machine with the same ROS domain ID would see each
  other's topics.

## License
Apache-2.0
