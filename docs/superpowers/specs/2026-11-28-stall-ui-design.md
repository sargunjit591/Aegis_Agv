# Stall UI + Mission Supervisor — Design (2026-11-28)

## 1. Intent

The Aegis AGV will run unattended at an exhibition stall. Visitors and stall helpers with **zero
robotics knowledge** operate it from a web page. It must look polished: no random stops, no
cryptic errors. When something does go wrong, the AGV ends **stopped and safe**, and the screen
says in plain words what happened and what a staff member should do.

What it demonstrates (already working by hand on 2026-11-28, user: "perfect"): leave the Home
park spot → enter the lane → grab the drum → carry it to the west end → reverse to the east end →
drop it → go forward empty → reverse and grab again … x times → park back at Home.

## 2. Goals / non-goals / anti-goals

**Goals**
- Two tabs. **Automatic** (public): Park, Loop (x = 1..5), Abort. **Manual** (staff, behind a PIN):
  everything `rpi_os_console/agv_console_angle.py` offers.
- **Current Operations** panel: what the AGV is doing (Parked / Loop n of x + current step /
  Parking / Aborted / Manual), Idle / Busy / Error, drum state, sensor health, the last error with a
  staff instruction.
- Every automatic mission starts from Home. Loop pressed away from Home goes Home first, then
  starts. Loop pressed after Abort goes Home first.
- Park pressed with the drum gripped: drop the drum at its pickup spot (east end), then park.
- Reuse the hardware-verified step tools unchanged in behaviour (user picked approach A).
- Starts on boot with no keyboard needed.

**Non-goals**
- Full crowd safety (the stall is roped off; see the visitor rule in §10). Nav2/SLAM, free-floor navigation, multi-AGV, remote/cloud access, battery monitoring hardware.

**Anti-goals** (failure even if it "works")
- The AGV moving while the software does not know where it is.
- Visitors being able to drive, steer or grip by hand.
- A silent stop: the AGV halted with the screen still saying "Busy".
- A step-tool regression: the approved stop behaviour must not change.
- A tab or button that lets a mission start in a state the planner has no route from.

## 3. Constraints (from the project)

- Ubuntu 24.04 + ROS 2 Jazzy on the Pi 5, ROS_DOMAIN_ID 42. The bridge owns the GPIO.
  `agv_console_angle.py` (Raspberry Pi OS, direct GPIO) **cannot** run alongside it, so the
  Manual tab must go through bridge topics.
- Bridge topics: `/cmd_vel` (linear.x sign = direction, fixed speed; |lin| ≤ 0.15 = creep 1.55 V;
  angular.z = steer, + = left), `/agv/estop` (Bool), `/agv/gripper_cmd` (open/close/stop),
  `/agv/brake` (apply/release/auto), `/agv/steer_home` ("here"), `/agv/drive_volts_reverse`
  (Float32, live, cap 1.45), `/agv/status` (JSON 20 Hz). The bridge drive watchdog is 0.5 s: if
  cmd_vel stops arriving, the drive stops.
- Sensors: `/scan` front lidar, `/scan_rear` rear lidar, `/agv/imu` (JSON yaw, + = right), front
  rpicam (opened in-process by the tools via `tape_line.ColourCam`; one opener at a time), rear
  OAK `/oak/rgb/image_raw` (RGB-only launch), GPIO26 pads (claimed by `oak_hop.py`).
- IMU yaw zero changes every boot. The lane axis this boot was IMU 6; Home heading = lane + 90.
- Reverse speed: user wants 1.28 V (kick 1.31 V with the drum).
- CLAUDE.md §0.2: no safety check in any tool may be removed or weakened.

## 4. Approaches considered

- **A. Supervisor around the verified tools (CHOSEN by the user).** One service holds the state
  machine and runs each step as a subprocess with today's exact arguments; it proceeds only on
  `RESULT ok` / `RESULT: gripped` / `STOP (...)` markers. Its own safety layer sits above them.
  Trade-off: a 3–5 s pause per step while each tool opens the camera.
- B. Rewrite all steps into one in-process controller: no pauses, but re-implements the approved
  stops → re-verification on the floor, regression risk on the part that works.
- C. ROS actions + rosbridge web UI: more moving parts, no gain for one stall.

## 5. Architecture

```
 browser (stall tablet / laptop, LAN)
      │  HTTP: GET /  ·  GET /api/state (4 Hz poll)  ·  POST /api/...
 ┌────▼──────────────────────────────────────────────────────┐
 │ stall_supervisor.py  (systemd: stall-supervisor.service)    │
 │  web thread (Flask + waitress, port 8080)                   │
 │  ROS thread (rclpy node 'stall_supervisor': status/imu/      │
 │     scans/OAK freshness, estop, gripper, brake, cmd_vel for  │
 │     Manual only)                                             │
 │  mission thread  (state machine → StepRunner subprocesses)   │
 │  health thread   (sensor freshness, process liveness)        │
 │  state store     (state/stall_state.json, atomic writes)     │
 └────┬──────────────────────────────────────────────────────┘
      │ subprocess (own process group, stdout parsed live)
  lane_hop.py · oak_hop.py · smooth_approach.py · stall_turn.py · grip helper
      │ ROS topics
  agv_motor_bridge · sllidar ×2 · agv_imu_node · depthai (each its own systemd unit)
```

New files (all under `~/aegis_agv/stall/`): `stall_supervisor.py`, `mission.py` (state machine +
route planner, pure logic), `steps.py` (step table and result parsing), `health.py`,
`web/index.html` (single page, no external CDN), `config.yaml`, `systemd/*.service`,
`tests/`.

## 6. State model (persisted)

Written atomically (tmp + rename) on every transition to `~/aegis_agv/stall/state/stall_state.json`.

- `mode`: IDLE · LOOP · PARKING · ABORTED · ERROR · MANUAL
- `pose`: HOME · ARC_OUT (leaving Home) · LANE_WEST · LANE_EAST · LANE (between ends; plus
  last leg + direction) · ARC_IN (parking arc) · UNKNOWN
- `drum`: GRIPPED · AT_PICKUP (released at the east end) · IN_LANE (left where an approach was
  interrupted) · UNKNOWN
- `cycle` / `cycles_total`, `step`, `last_error`, `lane_axis_imu`, `home_imu`, `updated`.

**Busy** = a step subprocess is running or the supervisor is between steps of a mission.
**Error** = mode ERROR (needs staff). **Idle** otherwise.

On boot: if the saved state is `mode IDLE, pose HOME`, keep pose HOME (the AGV was parked when
switched off) but set `lane_axis_imu` from the new IMU zero (`lane = imu_now − 90`). Anything else
→ pose UNKNOWN, mode ERROR "Staff: put the AGV at Home and confirm".

## 7. Missions and steps

Exact commands, as run and approved on 2026-11-28. `LANE` = `lane_axis_imu`. All are run from
`~/aegis_agv/tools`.

| Step | Command (key args) | Success marker |
|---|---|---|
| steer_left | `stall_turn.py steer 44` | `STOP (done)` |
| arc_out | `stall_turn.py arc --yaw (imu − LANE) --coast-yaw 5 --min-clear 0.03 --steer-max 44` | `STOP (yaw … reached)` and final yaw within ±12° of LANE |
| steer_straight | `stall_turn.py steer 4` | `STOP (done)` |
| grab | `smooth_approach.py --yes --grip --max-s 90 --max-ey 1.4 --kick-v 1.31 --hold-v 1.28 --rev-default-v 1.28` | `RESULT: gripped` |
| carry | `lane_hop.py forward` approved preset `--stop-at 0.55 --coast 0.05 --xmin 0.45 --xmax 4.2 --ymin -0.45 --ymax 0.45 --bin 0.02 --min-span 0.3 --must-move --absent-ok-s 15 --lost-s 4 --max-s 40 --hold-yaw LANE --max-yaw 12 --clip 8 --watch-drum` (`--lost-near` default 0.15 is active: tape lost within 0.75 m = reached; this is the fix for the 16:35 overshoot and was in force for the whole approved run) | `RESULT ok` |
| return | `oak_hop.py --hold-yaw LANE --max-yaw 12 --clip 8 --kick-v 1.31 --hold-v 1.28 --rest-v 1.28 --watch-drum` | `RESULT ok` |
| drop | gripper open 6 s (status must show `grip: open` during) | helper prints `GRIP open seen open` |
| fwd_empty | carry without `--watch-drum` | `RESULT ok` |
| centre_check | if the west tape is under the camera: `oak_hop.py --max-m 0.3 --kick-v 1.28 --absent-ok-s 60 --max-s 10` back-up first; then `tape_line.py`: neither west-tape corner within ±0.64 m of the lens axis. If the north corner is inside 0.64 m (AGV too far north) → jog: `oak_hop.py --hold-yaw LANE+14 --max-yaw 25 --clip 15 --max-m 1.0` then `fwd_empty`, re-check once. South corner inside → mirror (`LANE−14`). Still off → ERROR | parsed |
| park_creep | `lane_hop.py forward --stop-at 0.5 --coast 0.08 --xmin 0.45 --xmax 4.2 --ymin -0.45 --ymax 0.45 --bin 0.02 --min-span 0.3 --must-move --lost-s 1.0 --max-s 25 --hold-yaw LANE --max-yaw 10 --clip 8` | `RESULT ok` |
| arc_in | `stall_turn.py revarc --yaw (LANE+90 − imu) --coast-yaw 12 --min-clear 0.03 --steer-max 44 --lin 0.5` (bridge reverse at 1.28 V) | `STOP (yaw right … reached)`, final yaw within ±8° of LANE+90 |
| home_check | front cam: top tape crosswise 1.2–1.6 m ahead, dir within ±8° of square | parsed; fail → ERROR (no automatic correction: only staff can fix depth in the stem) |

- **Loop(x)**: [route to HOME if not there] → steer_left → arc_out → steer_straight →
  x × (grab → carry → return → drop → fwd_empty) → park sequence from LANE_WEST
  (centre_check → park_creep → steer_left → arc_in → steer_straight → home_check).
- **Park**: route planner from current state (§8).
- **Approval status:** the full sequence Home → arc_out → grab → 3 × cycle → park was run on the floor
  2026-11-28 16:38–16:50 with exactly these commands; user: "everything is perfect". The first park
  (16:35–16:40) used ad-hoc moves; its result was approved ("perfectttt") and defines Home.
- **Voltages:** reverse 1.28 V hold / 1.31 V kick is the approved setting (user asked for 1.28 V
  mid-run; the approved loop ran on it). The tool defaults (1.33/1.30) are NOT used.
- **Drop / grip helper:** the supervisor's own gripper routine (publish `open`/`close` on
  `/agv/gripper_cmd`, 6 s, then `stop`; require `grip` = open/close in `/agv/status` within 1 s).
- Before every step: preflight (§10). After every step: update pose/drum, persist.

## 8. Route planner (Park / go-Home)

| From | Drum | Route |
|---|---|---|
| HOME | AT_PICKUP / IN_LANE | nothing |
| HOME | GRIPPED | steer_left → arc_out → steer_straight → return → drop → fwd_empty → park sequence |
| HOME | UNKNOWN | nothing; Loop blocked until staff set the drum state |
| LANE_WEST / LANE (any leg) | GRIPPED | return (to east end) → drop → fwd_empty → park sequence |
| LANE_EAST | GRIPPED | drop → fwd_empty → park sequence |
| LANE_* | not gripped | fwd_empty (to west end) → park sequence |
| ARC_OUT (interrupted) | — | steer_left → finish arc_out to LANE → fwd_empty → park sequence |
| ARC_IN (interrupted) | — | steer_left → finish arc_in to LANE+90 → steer_straight → home_check |
| interrupted grab (drum not yet gripped) | IN_LANE | fwd_empty → park sequence (drum stays; next grab finds it with `--max-ey 1.4`) |
| UNKNOWN | — | refused: "Staff: put the AGV at Home, then confirm in Manual" |

**Loop start drum rules:** GRIPPED → the first cycle starts at `carry`. AT_PICKUP / IN_LANE →
`grab` (smooth_approach finds it; `--max-ey 1.4`). Before `grab`, a `smooth_approach.py --dry-run`
must report a drum; none → ERROR "drum not found". UNKNOWN → Loop blocked (staff sets it).

**Interrupted gripper action** (Park/Abort during `grab`'s close or during `drop`): if the last
gripper command was `close` → re-close 6 s → GRIPPED; if `open` → re-open 6 s → AT_PICKUP when at
LANE_EAST, else IN_LANE. Never infer the grip from the rear lidar alone (the jaw itself gives ~150
points).

**Boot:** drum state restored as saved when the pose is restored (HOME).

Park during a running Loop: confirm dialog → stop the current step cleanly (SIGINT to the step's
process group, wait ≤ 3 s for its own `finally` stop, then SIGKILL) → plan from the state at that
moment.

## 9. Abort

- No confirmation. Publishes `/agv/estop true` immediately (bridge cuts drive, pulses brake, stops
  steer and gripper), then kills the step process group, sets mode ABORTED, keeps pose/drum.
- The screen shows "Stopped. Press Park to send it home." Loop after Abort = go Home first, then
  loop (per user).
- Leaving ABORTED (Park or Loop): publish `/agv/estop false`, confirm the bridge reports
  `estopped: false`, release the brake, then plan.
- A physical mushroom E-stop on the AGV is still recommended for the exhibition (hardware; outside
  this software).

## 10. Robustness layer (the "cross-checks")

**Before any mission and before every step (preflight)**
- Bridge status fresh (< 0.5 s), `estopped` false (unless leaving Abort), `steer_fault` null, wheel
  reading |angle| ≤ 50 and steady.
- IMU fresh, `ok` true, yaw rate ≈ 0 while standing.
- Front and rear lidar scans fresh (< 0.5 s). OAK frames fresh (< 1.5 s). rpicam openable (the step
  tool reports `camera stale` otherwise).
- Rear clear for reverse steps (rear lidar points 0.3–0.8 m behind, outside the jaw/drum zone).
- Drum state consistent with rear lidar: GRIPPED ⇔ ≥ 100 points at 0.08–0.25 m behind
  (cycle data today: 164–169 gripped, 5–7 empty).
- The bridge reverse voltage is 1.28 V (republished if not).

**During a step**
- The tools' own halts stay as they are (E-stop, stale data, heading drift, drum leaving the jaws,
  pad backstop, time limits).
- Supervisor timeout per step (tool `--max-s` + 20 s). On expiry: estop + kill → ERROR.
- Health thread: any sensor stale > 1.5 s or a node process gone → estop + kill → ERROR naming
  the part.

**Visitor in the path (user rule, 2026-11-28)**
The stall is roped off; a visitor in the path is the rare case. Rule: stop, wait 30 s, re-check,
continue when clear; at most 5 waits for the same obstruction, then Abort (ERROR "Someone is in
the AGV's path. Staff: clear the stall, then press Park").
- *Pause = clean stop + restart.* The tools have no pause, so the supervisor stops the step
  (SIGINT to its process group, the tool's own `finally` halts the AGV), waits, then re-runs the
  same step. Lane legs restart cleanly because they stop on a tape landmark; arcs restart with the
  remaining yaw computed from the IMU; `smooth_approach` re-acquires the drum. Restarted lane legs
  drop `--must-move` only when the step had already been moving.
- *Clear* = no intrusion seen continuously for 3 s after the 30 s wait. The counter resets when a
  leg completes.
- *Front (forward legs and arcs):* front lidar. Replace the blanket 0.6 m ignore with an
  own-structure mask: an angle-by-angle minimum range recorded with nothing around the AGV
  (staff "Calibrate mask" button in Manual; stored in `config.yaml`). Intrusion = ≥ 5 points
  outside the mask inside the corridor |y| ≤ 0.55 m, from the mask edge to 1.0 m ahead, and nearer
  than the step's last reported end-tape distance + 0.1 m (lane legs print it; parse it), so
  furniture beyond the end tapes never counts. On arcs the zone is 0.8 m ahead within ±45°.
- *Rear (reverse legs):* rear lidar, same corridor, outside the jaw/drum zone. With the drum
  gripped the rear lidar is blind over ±44°, so inside that cone use the rear OAK: a person
  detector on `/oak/rgb/image_raw` (rotate 90° CW), run on the CPU at ≥ 3 Hz; a person counts
  only if the bottom of their box is in the lower half of the image (near the AGV) and inside the
  lane columns. OAK frames stale > 1.5 s while reversing with the drum = treat as blocked
  (not as clear).
- The screen shows "Waiting for the path to clear — try 2 of 5" with a countdown.

**Recoverable failures (one automatic retry, then ERROR)**
- `landmark never seen` (the tape never appeared) → re-read the camera; if the target tape is
  visible and farther than the stop distance, retry the leg once. `landmark lost` → NO retry
  (the AGV may already be at or past the tape) → ERROR.
- `smooth_approach` HALT with the drum already at grip depth (dry-run shows rem within ±0.03 m and
  |ey| < 0.03) → close the gripper 6 s (what was done by hand on 2026-11-28, cycle 2).
- No motion after a kick (stall) → retry once with the kick +0.02 V (never above the bridge cap).
- arc_out / arc_in end outside the yaw window → one corrective partial arc, then ERROR.

**ERROR state**
- The AGV is stopped (estop held). The screen shows a plain sentence and a staff action, e.g.
  "The rear camera stopped sending pictures. Staff: check the rear camera cable, then press
  Park." Loop/Park are blocked until a staff PIN acknowledges the error.

**Process level**
- Each ROS node is its own systemd unit with `Restart=on-failure`. The supervisor never starts
  motion while any is restarting.
- The supervisor is a systemd unit with `Restart=always`. If it dies mid-step, the bridge's 0.5 s
  cmd_vel watchdog stops the drive; on restart it reads the saved state (mode ≠ IDLE → ERROR, pose
  as saved, marked "unconfirmed").
- One mission at a time (lock). All commands validated on the server; the page is untrusted.

## 11. Manual tab (staff, PIN)

- PIN entry (4–6 digits, stored hashed in `config.yaml`; 5 wrong tries → 60 s lockout). The tab
  auto-locks after 3 min idle.
- Opening Manual is allowed only when no mission is running. The mode becomes MANUAL. The pose
  becomes UNKNOWN as soon as any drive, steer or grip command is sent.
- Controls (mirroring `agv_console_angle.py`): drive Forward/Reverse **hold-to-run** (browser sends
  a 200 ms heartbeat; release or lost heartbeat → stop); speed slider and Set V (needs a new live
  `/agv/drive_volts_forward` topic in the bridge, like the reverse one, capped); brake
  Auto/Apply/Release; steering Go-to angle / Centre 0° / Cancel / hold Left/Right / timed run /
  Set 0° here (extra confirm); gripper hold Open/Close and timed; E-stop / Reset; live readouts
  (wheel angle, volts, direction, brake, link).
- Leaving Manual requires picking one: "The AGV is at Home now (I parked it)" → pose HOME, drum
  state asked (gripped / at pickup); or "Leave position unknown" → ERROR until confirmed.

## 12. Automatic tab + Current Operations

```
 ┌──────────── AEGIS AGV ────────────  [Automatic] [Manual 🔒] ┐
 │ CURRENT OPERATION                                           │
 │   ● BUSY   Loop 2 of 3 — carrying the drum to the far end     │
 │   Position: in lane · Drum: gripped                          │
 │   Health: Bridge ● IMU ● Front lidar ● Rear lidar ● Cams ●    │
 │                                                             │
 │   [   PARK   ]      [   LOOP   ]      [  ■ ABORT  ]           │
 │                                                             │
 │   Last message: —                                           │
 └─────────────────────────────────────────────────────────────┘
```
- Loop opens a picker with five big buttons 1–5 + Confirm. Park asks for confirmation.
  Abort is always enabled and always red.
- The server tells the page which buttons are enabled; the page never decides.
- Connection lost → full-screen "Reconnecting…" overlay. The mission continues on the AGV.

## 13. Testing

- `mission.py` and the route planner are pure logic: unit tests for every (pose, drum, mode) ×
  button combination, and for retry/ERROR transitions, using a fake StepRunner.
- Supervisor end-to-end with a fake runner (canned tool outputs from today's logs) and fake ROS
  freshness.
- Hardware acceptance (on the floor, user present): each row of §8 once, Abort in every step,
  Loop ×1, then Loop ×5, kill each sensor node mid-leg.

## 14. Decided by the user

- Approach A. Manual behind a staff PIN. Park with the drum gripped → drop at the pickup, then
  park. Loop max 5; Loop away from Home or after Abort → Home first. Abort = stop where it is.
- Stall roped off; visitor in path → stop 30 s, re-check, continue; up to 5 times, then abort;
  rear blocked by the drum → use the OAK to make sure nobody is crossing.
- Everything else: builder's call (marked below).

## 15. Builder's calls (made in this design; revisit if wrong)

- Port 8080, any browser on the LAN; layout tuned for a touch tablet.
- Polling at 4 Hz instead of websockets (simpler, survives reconnects).
- Drum left IN_LANE when Park interrupts a grab (no extra pick-and-drop).
- Lane axis after a reboot derived from the Home heading (imu − 90).
- ERROR needs a staff PIN to clear.
- Pause implemented as stop + restart of the step (the verified tools stay unchanged).
- Front intrusion uses a recorded own-structure mask instead of the blanket 0.6 m ignore.
- Person detector model/library for the OAK: the builder's choice (CPU, ≥ 3 Hz, offline, no
  OAK on-device NN because that pipeline browns out).
- "5 times" counted per obstruction (resets after each completed leg).
