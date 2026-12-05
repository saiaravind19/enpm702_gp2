# GP2: Patrol and Inspect in Gazebo — Team 2

ENPM702, Fall 2026 · ROS 2 Jazzy · Gazebo Harmonic · C++ (`rclcpp`)

## AI Tool Disclosure

> **TODO before submission: each member writes their own line.**
> The first version of the GP2 code in this repository was drafted with Claude (Anthropic), starting from our GP1 code, the GP2 starter and the assignment page.
>
> - **Sai Achyut Madhira:** TODO
> - **Sai Aravind Chinthanippu:** TODO
> - **Anirban Bhaumik:** TODO

---

## Team and Roles

| Member | Role | Owns | Requirements |
|---|---|---|---|
| Sai Achyut Madhira | A | `gp2_interfaces`, YAML files, `patrol_status_node`, `operator_node`, `checkpoint_frames_node`, `checkpoints.hpp` | R1, R2, R3, R7 |
| Sai Aravind Chinthanippu | B | `controller_node`, `scan_cone.hpp`, the controller on the ROSbot | R4, R5, R8 |
| Anirban Bhaumik | C | `mission_node` (+ `patrol_log_node` from GP1), launch files, logical camera with tf2 | R6, R9, R10 |
| All | — | `README.md`, `CONTRIBUTIONS.md`, `run_demo.sh`, the demo | R11 |

---

## Repository Layout

```
enpm702_gp2/
├── README.md
├── CONTRIBUTIONS.md
├── run_demo.sh                    # one world, saves evidence/demo_<world>.log
├── evidence/
├── gp2_interfaces/                # 7 messages
│   └── msg/
└── gp2_patrol/
    ├── config/                    # params_stand_in.yaml, params_gazebo.yaml
    ├── include/gp2_patrol/        # *_node.hpp, checkpoints.hpp, scan_cone.hpp, geometry.hpp
    ├── src/                       # *_node.cpp, *_main.cpp
    └── launch/                    # gp2_launch.py, stand_in_launch.py
```

The workspace also holds `gp2_bringup` and the ROSbot packages from the course repository.
For Week 1 it also holds `gp1_patrol` and `gp1_interfaces` from GP1, for the stand-in robot.

---

## Build

Clone this repository into the `src/` folder of a workspace, then from the workspace root:

```bash
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src --ignore-src -y     # the ROSbot's dependencies, once
colcon build --symlink-install --cmake-args -DCMAKE_CXX_FLAGS="-Wall -Wextra"
source install/setup.bash
```

`rosdep` needs `sudo rosdep init` and `rosdep update` once per computer (see the course page ROSbot Simulation).

`gp2_patrol/CMakeLists.txt` also adds `-pedantic-errors -Wshadow` (the course flags).

With `--symlink-install`, a change in a YAML file takes effect at the next launch with no rebuild. You can also pass a file with `params_file:=...`.

---

## Run

TODO (C, R9 and R11): the launch files, Gazebo and `run_demo.sh`.

---

## Member A — Sai Achyut Madhira: Interfaces, Parameters, Status, Operator, Frames (R1, R2, R3, R7)

### R1: `gp2_interfaces`

The GP1 messages are kept where they still fit. `InspectionReport` comes from GP1, with a fifth result and the objects. `PatrolCommand` is GP1's `StopCommand`, with `STOP` renamed `PAUSE`.

| Message | Constants | Fields |
|---|---|---|
| `DetectedObject` | — | `name` (`string`), `position` (`geometry_msgs/Point`, in `odom`) |
| `InspectionReport` | `RESULT_CLEAR=0`, `RESULT_BLOCKED=1`, `RESULT_DOOR_OPEN=2`, `RESULT_DOOR_CLOSED=3`, `RESULT_NOT_REACHED=4` | `header`, `checkpoint_id` (`uint32`), `result` (`uint8`), `range_m` (`float32`), `objects` (`DetectedObject[]`) |
| `PatrolStatus` | — | `paused` (`bool`) |
| `PatrolCommand` | `PAUSE=0`, `RESUME=1` | `header`, `command` (`uint8`), `reason` (`string`) |
| `CheckpointGoal` | — | `header`, `checkpoint_id` (`uint32`) |
| `CheckpointFeedback` | — | `header`, `checkpoint_id`, `distance_left_m`, `heading_error_rad` (`float32`) |
| `CheckpointResult` | `OUTCOME_REACHED=0`, `OUTCOME_OBSTACLE=1`, `OUTCOME_CANCELLED=2`, `OUTCOME_TIMED_OUT=3`, `OUTCOME_REJECTED=4` | `header`, `checkpoint_id`, `outcome` (`uint8`), `final_distance_m` (`float32`) |

```bash
for m in DetectedObject InspectionReport PatrolStatus PatrolCommand CheckpointGoal CheckpointFeedback CheckpointResult; do
  ros2 interface show gp2_interfaces/msg/$m; done
```

### R2: Parameters and the YAML files

- Every node declares its parameters with a default. No value comes from a constant in the code.
- The checkpoint arrays sit under `/**`, so every node reads the same table. `checkpoints.hpp` (`declare_checkpoints()`) declares them for each node that needs them: `checkpoint_ids` and `kind` (integer arrays), and `x`, `y`, `heading` and `doorway_distance_m` (double arrays). The arrays must have the same length, or the node loads no checkpoints and logs an error. The `kind` values are 0 for a room and 1 for a door.
- `params_stand_in.yaml` holds the GP1 table: (2, 0), (2, 2), (0, 2), (0, 4).
- `params_gazebo.yaml` holds the patrol world: (5.0, -0.5) east, (9.5, -1.4) south, (12.0, 0.4) north and (3.0, 0.4) north. Each heading faces its door or room. It also sets `use_sim_time: true` for every node.
- Node-specific values sit under `controller_node:`, `mission_node:`, `operator_node:` and `checkpoint_frames_node:`.
- The launch files load the file named by the argument `params_file`.

Checks:

```bash
ros2 param get /controller_node x
ros2 param get /mission_node x
ros2 launch gp2_patrol stand_in_launch.py params_file:=$PWD/src/<repo>/gp2_patrol/config/params_stand_in.yaml
```

To check that a value takes effect with no rebuild, change `kp_linear` in the file under `src/`, then launch again with `params_file:=`.

### R3: `patrol_status_node` and `operator_node`

- **`patrol_status_node`** (`patrol_status_exe`)
  - Starts paused.
  - Subscribes to `patrol_command`. `PAUSE` sets `paused` and logs `patrol paused (<reason>)`. `RESUME` clears it and logs `patrol resumed (<reason>)`. An unknown command is logged and ignored.
  - Publishes `patrol_status` at 2 Hz, and once more right after each change, so `mission_node` reacts at once.
- **`operator_node`** (`operator_exe`)
  - Sends RESUME (`start patrol`), PAUSE (`operator pause`) and RESUME (`operator resume`) on `patrol_command`.
  - The times come from `resume_time_s`, `pause_time_s` and `resume_again_time_s`.
  - A 10 Hz timer of the node clock (`create_timer`, as in Lecture 12) compares `now()` with the first nonzero reading of the clock. There is no `sleep`.
  - With `use_sim_time`, the clock reads 0 until Gazebo publishes `/clock`. So the times are simulation seconds, and each command comes at the same point of the patrol on every computer.
  - Each command is sent once and logged, for example `sent PAUSE (operator pause) at 25.0 s`. The timer stops after the third.

Checks:

```bash
ros2 run gp2_patrol patrol_status_exe
ros2 topic echo /patrol_status
ros2 topic pub --once /patrol_command gp2_interfaces/msg/PatrolCommand "{command: 1, reason: 'test resume'}"
ros2 topic pub --once /patrol_command gp2_interfaces/msg/PatrolCommand "{command: 0, reason: 'test pause'}"
```

### R7: `checkpoint_frames_node`

- Reads the checkpoint parameters and `parent_frame` (default `odom`).
- Broadcasts `checkpoint_<id>` once with a `StaticTransformBroadcaster`: the position from `x` and `y`, and the heading as a quaternion with only `z` and `w` set (`quaternion_from_yaw` in `geometry.hpp`).

```bash
ros2 run tf2_ros tf2_echo base_link checkpoint_2
ros2 run tf2_tools view_frames
```

---

## Member B — Sai Aravind Chinthanippu: Controller (R4, R5, R8)

TODO (B): R4, R5 and R8, with the gains.

---

## Member C — Anirban Bhaumik: Mission, Launch Files, Logical Camera (R6, R9, R10)

TODO (C): R6, R9 and R10, with the door and room ranges and the object positions.
