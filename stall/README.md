# Stall demo supervisor

Web page that runs the AGV stall demo (Loop x, Park, Manual). One process: `stall/stall_supervisor.py`.

## Start (operator)
The supervisor and the ROS units start on boot (after `stall/systemd/install.sh` has been run once).
Manual control of the units:
- start: `sudo systemctl start agv-bridge agv-lidar-front agv-lidar-rear agv-imu agv-oak stall-supervisor`
- stop: `sudo systemctl stop stall-supervisor agv-oak agv-imu agv-lidar-front agv-lidar-rear agv-bridge`
- logs: `journalctl -u stall-supervisor -f`

Open the page at `http://<agv-ip>:8080/`. Put the AGV at Home first; after a reboot the supervisor only
trusts Home, anything else shows an ERROR asking staff to put the AGV at Home and confirm.

## Buttons
- Loop 1..5 (confirm): carries the drum out and back x times, then returns to Home.
- Park: finish the current loop step safely and go to Home (or go Home from anywhere known). Greyed out
  when the AGV is already parked at Home ("Already parked at Home.").
- Abort / STOP: stops motion at once (E-stop), always available. During a mission the mode becomes ABORTED
  and the screen names the button to press next (Park when it is out in the stall, Loop when it is at
  Home). When nothing is running the E-stop is still sent but the mode does not change.
- Manual (staff PIN): drive, steer, gripper and brake by hand. Locks itself after 180 s idle. Any
  manual motion makes the position unknown until staff confirm where the AGV is.

## Network
The page is plain HTTP on the stall LAN: keep the AGV's Wi-Fi private (do not expose port 8080 beyond it).

## Staff PIN
`python3 -m stall.set_pin` (4-6 digits, stored as a bcrypt hash in `stall/config.yaml`).
5 wrong tries lock PIN entry for 60 s.

## When the page shows ERROR
Read the sentence: it names the staff action. Typical: someone in the path (clear the stall), sensor
offline (check the unit with `systemctl status agv-<name>`), heading drifted or position unknown.
- Position unknown: the error panel's button opens Manual (PIN). Put the AGV at Home and confirm there
  ("The AGV is at Home now"); that clears the error.
- Otherwise: press the error panel's button and enter the PIN to clear the error, then press the button
  the screen names (Park when the AGV is out in the stall, Loop when it is at Home).
After a boot into ERROR the supervisor holds the E-stop until staff act.

## Calibrate the front-lidar mask
With the AGV parked, use the calibrate-mask control in Manual. Calibrate with nothing within 1 m of the
AGV, away from stall furniture. The outline is saved to
`mask:` in `stall/config.yaml`. Without it a blanket 0.6 m ignore radius is used.

## Run on a laptop (no robot, no ROS)
`python3 -m stall.stall_supervisor --mock --port 8081` then open `http://localhost:8081/`. Steps are fake
and take about 0.5 s each. Never imports rclpy. The mock has a demo staff PIN `1234` (mock only; the real supervisor uses the PIN from `set_pin`).

## Config
`stall/config.yaml` is created from `stall/config.example.yaml` on first start and is not tracked in git.
