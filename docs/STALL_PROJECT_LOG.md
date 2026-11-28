# Aegis AGV — Stall Demo Project Log (backup record)

Written 2026-11-28 so the work survives an SD-card failure. It covers what was
learned on hardware, what was built, and how to run it again from scratch.
For how the stall UI is designed, read `docs/superpowers/specs/2026-11-28-stall-ui-design.md`.
For how it was built task by task, read `docs/superpowers/plans/2026-11-28-stall-ui.md`.

---

## 1. The stall and the demo

- **Layout** (`~/agv_stall.png`): a T shape.
  - The bar is 5 m long and 1.5 m wide. The drum sits near the east (right) end.
  - The entry stem below the middle of the bar is 1.5 × 1.5 m.
  - All boundaries are yellow/black floor tape. There are no walls.
- **Home position (parking):** in the stem, facing north toward the bar, with the gripper arms
  pointing south (back). This is the user-approved "perfect" park from 2026-11-28.
- **Demo loop:**
  1. Leave Home with a forward left arc into the bar, ending facing west.
  2. Reverse onto the drum and grip it.
  3. Carry it forward to the west-end tape.
  4. Reverse to the east-end tape and drop it.
  5. Go forward empty to the west end.
  6. Reverse and grip again. Repeat steps 3–6 x times.
  7. Park back at Home with a reverse arc from the west end.

## 2. Hardware facts verified on the floor (keep these)

| Item | Value |
|---|---|
| Steering | Cytron MD20A, GPIO19 PWM / GPIO16 DIR (HIGH = right), wheel reading +44 is the bridge limit (≈40° real). The straight trim reads about +4. |
| Wheel trim "straight" | wheel reading +3.6 … +4.9 |
| Distance | GPIO26 wheel pads: 8 pads, 0.1926 m/pad (5 m = 26 counts, tape-verified 2026-11-28). The halls are dead. |
| Reverse volts | **1.28 V hold** (user request), kick 1.31 V with the drum. The tool default of 1.33 V is too fast. |
| Forward | 1.6 V normal, creep 1.55 V (\|lin\| ≤ 0.15) |
| Reverse-arc yaw coast | about 17° at 1.33 V, **about 12° at 1.28 V** |
| Forward-arc yaw coast | about 12° at 1.6 V |
| Gripped drum signature | about 0.355 m behind the rear lidar and centred. In the tools' count this is about 165 rear points at 0.08–0.25 m (about 6 when empty). |
| Gripper | 6 s close grips the drum; 6 s open releases it. Topic `/agv/gripper_cmd`. |
| Front lidar | Ignore < 0.6 m (own structure at 0.33–0.52 m). Forward is the raw −180° bearing. |
| Rear lidar | 110 mm left of the centreline. Raw 180° points straight back. |
| rpicam | Upside-down mount, pitch 18.8°, roll −2.2°, height 0.49 m (`ubuntu_ros2/cam_mount_2026-11-28.json`). Yellow tape mask. Its near view limit is about 0.57 m. |
| OAK-D Lite | Rear camera, RGB-only launch (`tools/oak_rgb_only.yaml`). Rotate 90° clockwise for an upright image. |
| IMU | BNO085, + = right. Its zero changes every boot. The lane axis this boot was IMU 6. |
| ROS domain | **42 = the real robot.** Never run sims on 42. |

## 3. User-approved motion recipes (the stall UI runs exactly these)

These were all run from `~/aegis_agv/tools` (now also in this repo under `tools/`).

- **Forward to the west-end tape** (front camera), approved "perfect":
  `lane_hop.py forward --stop-at 0.55 --coast 0.05 --xmin 0.45 --xmax 4.2 --ymin -0.45 --ymax 0.45 --bin 0.02 --min-span 0.3 --must-move --absent-ok-s 15 --lost-s 4 --max-s 40 --hold-yaw LANE --max-yaw 12 --clip 8 [--watch-drum]`
- **Reverse to the east-end tape** (rear OAK), approved "perfectttt":
  `oak_hop.py --hold-yaw LANE --max-yaw 12 --clip 8 --kick-v 1.31 --hold-v 1.28 --rest-v 1.28 [--watch-drum]`
- **Grab:** `smooth_approach.py --yes --grip --max-s 90 --max-ey 1.4 --kick-v 1.31 --hold-v 1.28 --rev-default-v 1.28`. The wheel must be straight first.
- **Leave Home:**
  1. `stall_turn.py steer 44`
  2. `stall_turn.py arc --yaw (IMU − LANE) --coast-yaw 5 --min-clear 0.03 --steer-max 44`
  3. `stall_turn.py steer 4`
- **Park:**
  1. Check the AGV is centred: neither corner of the west tape is within ±0.64 m.
  2. `lane_hop.py forward --stop-at 0.5 --coast 0.08 ... --lost-s 1.0`
  3. `stall_turn.py steer 44`
  4. `stall_turn.py revarc --yaw (LANE+90 − IMU) --coast-yaw 12` at 1.28 V
  5. `stall_turn.py steer 4`
  6. Home check: the top tape should be about 1.3–1.5 m ahead of the lens.
- **Tool changes made on 2026-11-28:**
  - `lane_hop`/`oak_hop`: `--hold-yaw` (one absolute lane heading for every leg) and `--clip`.
  - `lane_hop`: `--lost-near`. A tape lost under the near edge counts as reached. This fixed an overshoot to the table.
  - `oak_hop`: `--rest-v`.
  - `stall_turn`: new `revarc` mode with a `--rear-stop` rear-lidar guard.
- **The full run on 2026-11-28 16:38–16:50**, which the user called "everything is perfect": Home → grab → 3 loops → Home.

## 4. Lessons learned (mistakes not to repeat)

- **Never make blind pad moves to the tape ends.** Stop on the cameras: front for the west end, rear OAK for the east end.
- **A tape that disappears below the camera's near edge (about 0.57 m) means "arrived".** Treating it as "lost" kept creeping and crossed the tape.
- **Reverse coast is large.** A 0.9 s pulse at 1.33 V travelled 0.72 m.
- **Lateral centring before the reverse park arc matters.** The front-right corner swings about 0.2 m toward the top tape. A reverse jog with the heading turned 14° right moves the AGV about 0.2 m south.
- **Each leg holding its own start heading makes drift add up.** Hold one absolute lane heading instead.
- **smooth_approach halts if |wheel| > 20.** Once it swung the wheel to −26.7° at grip depth (cycle 2). The drum was at depth, and closing the gripper by command was fine.
- **Sensor readings that disagree with known constants:** stop and check by hand before moving.

## 5. The stall UI (built 2026-11-28, branch `stall-ui`)

**What it is:**
- A web page on port 8080 for unattended exhibition use.
- **Automatic tab:**
  - **Park:** asks for confirmation, then goes Home. If the drum is gripped, it drops the drum at the pickup first. It also works during a Loop.
  - **Loop:** x = 1–5. It always goes Home first.
  - **Abort:** an instant E-stop. It works at any time and never needs a PIN.
- **Manual tab:** locked behind a staff PIN. It has the same controls as `agv_console`, with hold-to-run and a 0.5 s deadman.
- **Current Operations panel:** what the AGV is doing, Idle/Busy/Error, position, drum state, and sensor health.
- **Visitor rule:** if someone is in the path, the AGV stops, waits 30 s, re-checks, and continues. After 5 tries it aborts. Behind the drum, the rear OAK camera does the person check.

**Code:** `stall/`

| Module | Role |
|---|---|
| state | persisted state (`stall/state/stall_state.json`) |
| steps | the exact approved commands and result parsing |
| runner | runs a tool subprocess; Abort uses SIGINT, then SIGKILL |
| planner | routes home from every position/drum state, and which buttons are allowed |
| health | sensor freshness and preflight checks |
| intrusion | lidar mask/corridors and OAK HOG person detector |
| mission | the state machine |
| ros_io | ROS link and Manual controls |
| web + web/index.html | UI and PIN |
| stall_supervisor | main program and `--mock` mode |
| systemd/ | boot services |

There are 285 tests, which use fakes and never touch the robot.

**Bridge change:** a new live topic, `/agv/drive_volts_forward`, used for the Manual speed slider.

**Try it without the robot:** `cd ~/aegis_agv && python3 -m stall.stall_supervisor --mock --port 8080`, then open `http://<pi-ip>:8080`. The mock staff PIN is 1234.

**Before the exhibition (Task 11, on the floor with the user):**
1. Merge `stall-ui` into the working branch on the Pi, so `~/aegis_agv/stall` exists.
2. Restart the bridge to pick up the forward-volts topic.
3. `python3 stall/set_pin.py`
4. `bash stall/systemd/install.sh` enables the services; it does not start them.
5. Calibrate the mask in Manual, with nothing within 1 m of the AGV.
6. Work through the acceptance list in the plan (Task 11):
   - Abort in every step
   - Park mid-carry
   - unplugging sensors
   - a person crouching in front and walking behind
   - power-cycling at Home
   - Loop ×1, then Loop ×5

## 6. Restart recipe without the UI (fresh boot, by hand)

```bash
cd ~/aegis_agv/ubuntu_ros2
python3 agv_motor_bridge.py --ros-args -p as5600_unwrap:=false -p steer_gear_ratio:=1.0 -p as5600_center_raw:=3791 -p steer_max_deg:=45.0 -p as5600_ccw_positive:=false -p drive_volts_reverse:=1.28 -p drive_volts_forward:=1.6
ros2 run sllidar_ros2 sllidar_node --ros-args -r __node:=sllidar_rear -r scan:=/scan_rear -p serial_port:=/dev/lidar_rear -p serial_baudrate:=460800 -p frame_id:=laser_rear -p angle_compensate:=true
ros2 launch sllidar_ros2 sllidar_c1_launch.py serial_port:=/dev/lidar_front frame_id:=laser
python3 agv_imu_node.py          # AGV still for 3 s
ros2 launch depthai_ros_driver camera.launch.py params_file:=/home/sargunjit/aegis_agv/tools/oak_rgb_only.yaml
ros2 topic pub --once /agv/brake std_msgs/msg/String "{data: release}"
```

## 7. Not in this backup

- The main checkout `~/aegis_agv` (branch `wheel-rev-sensor`) still has uncommitted changes. They include CLAUDE.md, PROGRESS.txt, the console, and the tests listed by `git status`. Commit and push them separately to back them up.
- Claude's memory notes live in `~/.claude/projects/-home-sargunjit/memory/`. Their key facts are copied into sections 2–4 above.
