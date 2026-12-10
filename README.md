# GP2: Patrol and Inspect in Gazebo — Team 2

ENPM702, Fall 2026 · ROS 2 Jazzy · Gazebo Harmonic · C++ (`rclcpp`)

## AI Tool Disclosure

> **TODO before submission: each member writes their own line.**
> The first version of the GP2 code in this repository was drafted with Claude (Anthropic), starting from our GP1 code, the GP2 starter and the assignment page.
>
> - **Sai Aravind Chinthanippu:** I use gpt for verifying my code documentation and framing it. I also used to review my code against the requirements.
> - **Sai Achyut Madhira:** I used Claude for explaining the problem statement, It has been key support to navigate git space, since it was my first time using git. I have run to many problems, which it has helped me navigate. I used Claude as a debugging tool and to verify if my code is upto spec.
> - **Anirban Bhaumik:** I used Claude (Anthropic) to explain ROS 2 executors and callback groups, tf2, launch files and git merge/conflict concepts, to review my code against the spec, and to suggest debugging and test steps (testing `mission_node` against the stand-in by publishing results by hand, and running Gazebo headless). My `mission_node` and `run_demo.sh` started from the team's Claude draft, which I read, fixed and tested in both worlds. Claude also helped draft the wording of my README section, which I edited.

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
> [!Note]
> - `rosdep` needs `sudo rosdep init` and `rosdep update` once per computer (see the course page ROSbot Simulation).
> - `gp2_patrol/CMakeLists.txt` also adds `-pedantic-errors -Wshadow` (the course flags).
> - With `--symlink-install`, a change in a YAML file takes effect at the next launch with no rebuild. You can also pass a file with `params_file:=...`.

---

## Run

### Week 1: stand-in robot (no Gazebo)

```bash
ros2 launch gp2_patrol stand_in_launch.py
```

Starts the GP1 stand-in robot and the five GP2 executables with `params_stand_in.yaml`. The operator sends RESUME at 3 s, PAUSE at 8 s and RESUME at 12 s; the mission logs one line per checkpoint and ends with `patrol complete`.

### Week 2: Gazebo

```bash
ros2 launch gp2_patrol gp2_launch.py                                   # patrol world, Gazebo window
ros2 launch gp2_patrol gp2_launch.py world:=patrol_doors_swapped       # doors 3 and 4 swapped
ros2 launch gp2_patrol gp2_launch.py gui:=false                        # no window (less memory)
```

| Argument | Default | Values |
|---|---|---|
| `world` | `patrol` | `patrol`, `patrol_doors_swapped` |
| `gui` | `true` | `true`, `false` |
| `params_file` | `params_gazebo.yaml` | any YAML file with the same keys |

- Gazebo takes about 40–60 s to start. The operator's times (RESUME at 10 s, PAUSE at 25 s, RESUME at 30 s) are simulation time, so they start with the Gazebo clock.
- Stop with Ctrl+C. If `ps aux | grep "gz sim"` still shows a process afterwards, run `pkill -f "gz sim"`.

### Demo

```bash
./run_demo.sh                              # patrol world, Gazebo window
./run_demo.sh patrol_doors_swapped false   # swapped world, no window
./run_demo.sh stand_in                     # Week 1 stand-in, no Gazebo
```

Runs one world, saves the full log to `evidence/demo_<world>.log`, stops 5 s after `patrol complete` (or after `MAX_S` seconds, default 600), and prints a summary: operator commands, pause/cancel/resend, each checkpoint decision, the objects found and the final patrol-log counts. Exit code 0 if the patrol completed, 1 otherwise. The logs of all three runs are in `evidence/`.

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

## Member B: Sai Aravind Chinthanippu - R4, R5, R8

#### R4: Proportional Controller
Implemented `controller_node` (`controller_node.hpp`, `controller_node.cpp`, `controller_node_main.cpp`), a 20 Hz control loop driven by `odometry/filtered` in the `odom` frame.

- **Goal handling:** Unknown checkpoint IDs are rejected immediately with `OUTCOME_REJECTED`. A new goal replaces an active one, and the old goal ends with `OUTCOME_CANCELLED`.
- **Angular velocity:** `angular.z = kp_angular * bearing_error`, clamped to `±max_angular_rps`.
- **Linear velocity:** `linear.x = min(kp_linear * distance_left, max_linear_mps) * max(0.0, cos(bearing_error))`. The robot slows when it is not facing the target, which gives curved motion.
- **Final alignment:** Within `distance_tolerance_m`, the robot stops driving and turns on the spot to `checkpoint.heading`.
- **Reporting:** `CheckpointFeedback` is published at 2 Hz. `CheckpointResult` (`OUTCOME_REACHED`) is published once both the distance and yaw tolerances are met.

#### R5: Obstacle Stop, Cancel & Timeout
- **Startup wait:** The node waits for the first `odometry/filtered` pose (`has_pose_`) before driving or starting the `goal_timeout_s` clock (using `now()`). This accounts for Gazebo's ~40 s startup.
- **Obstacle stop:** While driving, it averages the finite `scan` ranges within `±cone_half_angle_deg` around `scan_forward_angle_rad`. If the average falls below `stop_range_m`, it stops with `OUTCOME_OBSTACLE`.
- **Cancel:** A message on `cancel_goal` publishes zero velocity and returns `OUTCOME_CANCELLED`. It does nothing when the robot is idle.
- **Timeout:** If a goal runs longer than `goal_timeout_s` (90 s), the node stops and publishes `OUTCOME_TIMED_OUT`.

#### R8: ROSbot in Gazebo
- **Velocity message type:** When `cmd_vel_stamped` is `true`, the node publishes `geometry_msgs/msg/TwistStamped` on `cmd_vel` in `base_link` with `header.stamp = now()`. When `false`, it publishes `Twist` for the GP1 stand-in robot.
- **Lidar alignment:** `scan_forward_angle_rad` is set to `±π` (`3.14159265` rad) because the ROSbot lidar frame is rotated 180°.

#### Controller Parameters
| Parameter | Gazebo (ROSbot) | Stand-in robot |
|-----------|-----------------|----------------|
| `cmd_vel_stamped` | `true` (`TwistStamped`) | `false` (`Twist`) |
| `kp_linear` | 0.8 | 0.8 |
| `kp_angular` | 1.5 | 1.5 |
| `max_linear_mps` | 0.5 | 0.5 |
| `max_angular_rps` | 1.0 | 1.0 |
| `distance_tolerance_m` | 0.04 | 0.04 |
| `yaw_tolerance_rad` | 0.025 | 0.025 |
| `stop_range_m` | 0.35 | 0.35 |
| `goal_timeout_s` | 90.0 | 90.0 |


---

## Member C — Anirban Bhaumik: Mission, Launch Files, Logical Camera (R6, R9, R10)

### R6: `mission_node`

- **Goals one at a time.** `send_current_goal()` publishes one `CheckpointGoal` for `current_index_` and sets `goal_in_flight_`. The next goal is sent only from `result_callback`, once a result that is not `OUTCOME_CANCELLED` arrives, so the node never loops or sleeps. After the last checkpoint it logs `patrol complete`.
- **Pause and resume.** On a pause, the node publishes `cancel_goal` if a goal is in flight. The controller answers `OUTCOME_CANCELLED`; `result_callback` clears `goal_in_flight_` but does not advance. On a resume there are two cases: if the cancelled result has already arrived, `status_callback` resends the same checkpoint; if it has not, `status_callback` waits and `result_callback` resends it when the result arrives and the patrol is no longer paused. Exactly one of the two callbacks resends.
- **Executor.** `patrol_log_node`'s timer sleeps 1.5 s to simulate slow work. With a `MultiThreadedExecutor` of 2 threads, that sleep blocks only one thread, and `mission_node`'s callbacks keep running on the other. Each node has its own default mutually exclusive callback group, so callbacks of the same node never run at the same time and their state needs no mutex.
- **Door and room decision.** The node averages the finite lidar ranges within ±`cone_half_angle_deg` of `scan_forward_angle_rad` (`average_cone_ranges()` in `scan_cone.hpp`, written by B). A door is closed if the average is at most `doorway_distance_m` + `door_tolerance_m`, otherwise open. A room is blocked if the average is below `blocked_range_m`, otherwise clear. With no finite range, a door is open and a room is clear. `OUTCOME_OBSTACLE` gives blocked; a timeout or rejection gives not reached. Beams are compared by angle (wrapped to ±π), so the cone works on the ROSbot, where straight ahead is ±π.

### R9: launch files and tuning

- `stand_in_launch.py`: the GP1 stand-in robot and the GP2 nodes with `params_stand_in.yaml`.
- `gp2_launch.py`: includes `gp2_bringup/gp2_sim.launch.py` (`world`, `gui`) and starts the GP2 nodes with `params_gazebo.yaml`. No stand-in nodes.

| Parameter | Value | Why |
|---|---|---|
| `door_tolerance_m` | 0.4 | Closed doors measured 1.5–1.6 m (limit 1.55 + 0.4 = 1.95 m); open doors 6.6 m |
| `blocked_range_m` | 1.0 | Crate measured 0.6 m; clear rooms 12.0 m |

Results (Gazebo, with the controller):

| CP | Patrol world | Swapped world |
|---|---|---|
| 1 room | clear, 12.0 m | clear, 12.0 m |
| 2 room | blocked, 0.6 m | blocked, 0.6 m |
| 3 door | door closed, 1.6 m | door open, 6.6 m |
| 4 door | door open, 6.6 m | door closed, 1.5 m |

### R10: objects from the logical camera

- **Filtering.** Each model in `logical_camera` is skipped if its name starts with one of `non_object_prefixes` (walls, pads, doors, floor, cameras, the robot). What remains are the objects.
- **Recent image only.** An image older than `camera_max_age_s` is not used.
- **Transform to `odom`.** `find_objects()` looks up `logical_camera_link` → `odom` in a tf2 `Buffer` (filled by a `TransformListener`) at the image's time stamp. If that time is not available yet, it falls back to the latest transform: the robot stands still at the checkpoint, so the pose is the same. Each object position is transformed with `tf2::doTransform` and added as a `DetectedObject`.
- **Only at the checkpoint.** Objects are added after a door or room decision, not when the goal timed out or was rejected.

| Object | Found (odom) | True (world file) | Error |
|---|---|---|---|
| fire_extinguisher (CP 1) | (7.61, 1.28) | (7.6, 1.3) | 0.02 m |
| crate (CP 2) | (9.49, −2.40) | (9.5, −2.4) | 0.01 m |
| person (CP 3) | (11.60, 1.45) | (11.6, 1.45) | 0.00 m |
| spill (CP 4) | (3.59, 1.30) | (3.6, 1.3) | 0.01 m |

All within the 0.1 m tolerance. The swapped world reports no fire_extinguisher or person, as expected.
