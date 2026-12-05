# Contributions — GP2 Team 2

What each member wrote, tested and reviewed. Commit hashes refer to the team repository.

> TODO before submission: each member checks their section, fills in **Tested** and
> **Reviewed** with what they actually did, and adds commit or PR references.
> The first draft of the code was made with Claude (see the AI disclosure in `README.md`).

---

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

TODO (B): Wrote, Tested, Reviewed.

---

## Anirban Bhaumik — Role C (R6, R9, R10)

TODO (C): Wrote, Tested, Reviewed.

---

## All (R11)

- `run_demo.sh`, `README.md`, `CONTRIBUTIONS.md`.
- TODO: `colcon build` with `-Wall -Wextra` and no warnings; the logs in `evidence/`.
