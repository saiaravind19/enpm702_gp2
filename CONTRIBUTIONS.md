# Contributions — GP2 Team 2

What each member wrote, tested and reviewed. Commit hashes refer to the team repository.


## Sai Achyut Madhira — Role A (R1, R2, R3, R7)

### Wrote
- TODO: say what you wrote yourself and what came from the Claude draft (see the AI disclosure).
  The files of role A:
  - `gp2_interfaces`: the seven messages (`InspectionReport` and `PatrolCommand` from GP1's `InspectionReport` and `StopCommand`), the `CMakeLists.txt` list, the maintainers in both `package.xml` files.
  - `config/params_stand_in.yaml`, `config/params_gazebo.yaml`, `include/gp2_patrol/checkpoints.hpp` (`declare_checkpoints()`).
  - `patrol_status_node` (`.hpp`, `.cpp`) and `patrol_status_main.cpp` (`patrol_status_exe`).
  - `operator_node` (`.hpp`, `.cpp`) and `operator_main.cpp` (`operator_exe`).
  - `checkpoint_frames_node` (`.hpp`, `.cpp`) and `checkpoint_frames_main.cpp` (`checkpoint_frames_exe`).

### Tested
- TODO: `ros2 interface show` of each message.
- TODO: `ros2 param get` on two nodes; a changed YAML value with no rebuild.
- TODO: `ros2 topic pub` of PAUSE and RESUME with `ros2 topic echo /patrol_status`.
- TODO: `tf2_echo base_link checkpoint_2` and `view_frames`.

### Reviewed
- TODO

---

## Sai Aravind Chinthanippu — Role B (R4, R5, R8)


### Wrote
- controller_node (.hpp, .cpp) and controller_main.cpp (controller_exe).
- Added subscribers for checkpoint_goal, odometry/filtered, scan, and cancel_goal.
- Added publishers for cmd_vel (TwistStamped), checkpoint_feedback, and checkpoint_result.
- Implemented the proportional controller with pose and yaw feedback from odometry/filtered to drive to each checkpoint's (x, y) position and final heading.
- Implemented obstacle stopping from scan, goal cancellation from cancel_goal, and drive timeout handling.
- Updated CMakeLists.txt to build controller_exe.

### Tested
- Standalone launch file testing for controller_node parameter loading and remappings in isolation.
- Tested proportional control driving and heading alignment against the Week 1 stand_in_robot_node in the terminal using ros2 topic pub on checkpoint_goal and echoing cmd_vel, checkpoint_feedback, and checkpoint_result.
- Verified obstacle stopping on scan, goal cancellation via cancel_goal, and drive timeout behavior during standalone and Week 1 integration runs.
- Tested the entire system in Gazebo with the Husarion ROSbot across both required worlds.

### Reviewed
- Reviewed PRs from A and c and merged to main.
- Validated end to end after the dev is completed before merging to main.


---

## Anirban Bhaumik — Role C (R6, R9, R10)

### Wrote
- `mission_node` (`mission_node.hpp`, `mission_node.cpp`) and `mission_main.cpp` (`mission_exe`, 2-thread `MultiThreadedExecutor`): started from the team's Claude draft, which I fixed and tested. Re-enabled the scan cone after `scan_cone.hpp` was merged. Commits `f786df8`, `9cea0b6`.
- `patrol_log_node`: ported from GP1 (written by Sai Aravind in GP1); I added the `RESULT_NOT_REACHED` count and updated the comments for the 2-thread executor. Commit `f786df8`.
- `launch/stand_in_launch.py` (adapted from my GP1 `patrol_launch.py`) and `launch/gp2_launch.py` (includes `gp2_bringup` with `world` and `gui`). Commits `dfcb075`, `6f68a39`, `0350e11`.
- `CMakeLists.txt`: `mission_exe`, and the fix for `main`, where the controller's dependency line was commented out and CMake did not parse (merge commit `ca32be9`).
- `scan_cone.hpp`: written by Sai Aravind; I committed it (co-author line) after testing it in `mission_node`. PR #3.
- `README.md`: the Run section and the Member C section (commit `8190f6b`).
- `run_demo.sh` (R11): started from the team's Claude draft; I fixed the shutdown (Ctrl+C to the whole process group), the old-log race, the world check, the exit code and the summary. One world per run, log to `evidence/`.
- Code merged through PR #5 (`mission` → `main`); README and CONTRIBUTIONS in the follow-up PR.

### Tested
- Build with `-Wall -Wextra`: no warnings, five executables.
- `patrol_log_node`: `ros2 topic pub` of a `RESULT_NOT_REACHED` report → `not reached 1`.
- Stand-in, by hand (no controller): resume, reached, pause, cancel, resume, obstacle, door, timeout → `clear 1, blocked 1, door open 1, not reached 1`, `patrol complete`.
- Stand-in, full patrol with the controller: pause → cancel → resume → resend; all four checkpoints reached within 0.039 m; `patrol complete`.
- Gazebo, patrol world and swapped world (`gui:=false`): every checkpoint within 0.038 m; door and room decisions correct in both worlds; objects within 0.02 m of the world file (see the README tables). Logs kept for `evidence/`.
- `run_demo.sh`: `stand_in`, `patrol` and `patrol_doors_swapped` (`gui false`), all `exit 0`, no processes left running; logs in `evidence/`.

### Reviewed
- `scan_cone.hpp` (Sai Aravind): checked the ±π wrap, `inf` handling and the empty scan before committing it.
- Merge of the controller (PR #4) into `mission`: found and fixed the `CMakeLists.txt` parse error on `main`.

---

## All (R11)

- `run_demo.sh`, `README.md`, `CONTRIBUTIONS.md`.
- `colcon build` with `-Wall -Wextra`: no warnings. Demo logs of the stand-in, patrol and swapped worlds in `evidence/` (`run_demo.sh`).
