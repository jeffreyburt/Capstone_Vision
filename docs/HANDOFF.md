# Agent handoff: current robot system

Updated 2026-12-04 (crowds hotfix). Start here; dated sections of older runbooks may describe superseded hardware.
This repository is shared by multiple workers. Git files and live service state, not chat history,
are the source of truth. See also [four-wheel drive](FOUR_WHEEL_DRIVE.md),
[keyboard driving](KEYBOARD_DRIVING.md), [motor diagnostics](MOTOR_DIAGNOSTICS.md),
[network](NETWORK.md), [head tracking](HEAD_TRACKER.md), [Pi guide](PI_GUIDE.md), and
[control black box](BLACKBOX.md).

## Machines and entry points

| Machine | Address / login | Role |
| --- | --- | --- |
| Mac | Ethernet 192.168.1.10 | Dashboard, main vision processing, sole body-command controller |
| Main Pi | `vision@192.168.1.20`; AP 192.168.50.1 | Main camera sender and robot Wi-Fi gateway |
| Robot 1 / left | `robot-pi1@192.168.50.105` | Pi 3 B+, mixed Hiwonder + TB6612 four-wheel chassis |
| Robot 2 / right | `capstone-pi2@192.168.50.12` | Existing Hiwonder four-wheel chassis and working head servos |

The Mac uses Ethernet to the main Pi and retains its Internet connection. **Do not switch
its Wi-Fi to the robot AP.** Existing SSH config uses ProxyJump via `vision@192.168.1.20`
for both robot IPs. SSH keys are already installed. Do not commit passwords/private keys or
weaken authentication to work around a deployment failure. The main Pi recently required a
power cycle after SSH rejected new connections before authentication.

Dashboard: http://localhost:8090/ (`python -m monitor`). Main vision:
`python -m vision.main --gui`. Sole chassis controller:
`python -m control.main --robots 1,2 --waypoints --arm`. This process's `--arm` permits sends;
the dashboard's keyboard/waypoint arming separately decides whether nonzero motion is requested.
Default dashboard state after restart is disarmed, with no keyboard lease or waypoint targets.

## Current drive hardware

Robot 1 logical wheel routing is FL=M3, FR=M1, RL=M4, RR=M2, signs `[+,+,-,+]` in that order.
**Logical M1 now means TB6612 channel A; damaged physical Hiwonder M1 remains zero.**
The mixed profile has no disabled logical channels and caps all wheels to 70 counts/10ms
(calibration extended to full duty 2026-11-21, see FOUR_WHEEL_DRIVE.md). Robot 1 waypoint speed
stays capped at 0.038 m/s; WASD may use up to 0.53 m/s; strafing is enabled. Commands requiring a
nonzero FR speed below 2 units hold the whole chassis. Do not remove that guard or raise the cap
above 70: the Hiwonder motors saturate near 75-80 counts/10ms. Robot 2 also caps at 70.

Canonical files:

- `robot/config/robot1_four_wheels.json`: routing, driver parameters, BCM pins, TB direction.
- `calib/motor_speed.json`: measured positive/negative speed curves and validation data.
- `robot/mixed_motors.py`: continuous mixed-driver owner and fault/low-speed behavior.
- `robot/motor_speed.py`: shared `SpeedMatch` and fractional `PrecisionPWM` implementation.
- `robot/services/capstone-drive-1-fourwheel.conf`: systemd drop-in for Robot 1.
- `robot/config/robot1_three_wheels.json`: preserved rollback/diagnostic configuration.
- `robot/config/robot2_wheels.json`: Robot 2's unchanged mapping.

All drive files are deployed in `~/capstone-drive/`. Drive units are
`capstone-drive-1.service` and `capstone-drive-2.service`, UDP port 5700, accepting motion from
the main Pi at 192.168.50.1. The four-wheel Robot 1 drop-in uses `/usr/bin/python3` plus
`PYTHONPATH=/home/robot-pi1/capstone-base/src`; its original unit/venv remains available for rollback.

Both robots were explicitly confirmed **on the floor** for this integration. No physical
motion was performed for deployment verification. Installed FR direction (+1 in config),
loaded speed matching, and floor mecanum behavior still need a supervised physical check.
Prior lifted-wheel measurements are saved in `calib/recordings/robot1_motor_speed_*.json`.

## Dashboard and ownership

- **2026-11-22 afternoon:** merged Jeffrey's `feature/fov-soft-stop` (camera-view guard; see below). Robot 1 had
  stopped driving because its drive server had latched "TB6612 encoder pulses stopped" (most likely while its 7.4 V
  supply was off: no FR power, no encoder pulses); restarting `capstone-drive-1.service` clears it. Vision's head
  feedback now re-opens a dead SSH tunnel (Robot 2 had stayed "Fresh head feedback unavailable" after a main-Pi
  reboot). With no heading history and no full fit, a single tag's own orientation now gives the heading
  (`position_source: one tag`), but only while the head is within 35 deg of forward (`SINGLE_TAG_MAX_PAN_DEG`);
  further aside the robot waits for a heading rather than risk turning on a bad one.

- **Black box (merged into main 2026-11-22):** `control.main` records every control step, an event timeline and camera snapshots to
  `logs/blackbox/<session>/` (not in Git); the dashboard's **Mark black box** button adds a note and a snapshot.
  To debug a run, start with `python tools/blackbox.py summary`, then `events` and `window --at ...`. Details and
  file formats: [control black box](BLACKBOX.md). Off: `blackbox.enabled: false` or `--no-blackbox`.

- **Camera view guard (branch `feature/fov-soft-stop`, 2026-11-22; software and simulation only, not yet run on
  the robots):** robots were leaving the main camera's image. `vision.main` now adds `view.polygon` to every
  message: the floor area where a robot's tags (heights = each robot's marker height +- half a tag) appear inside
  the image, 2% of its width from the edges. It is computed from the existing lens + floor calibration, so there
  is **no extra calibration step**; it is re-derived whenever vision reloads its geometry. Because the main camera
  is only ~0.33 m high, almost level with the tags, the view is a ~±50° wedge (the calibrated lens model stops
  being valid at 51.5° off axis, `lens_fold_radius`, so that also bounds it). With the 2026-11-22 calibration the
  tag view spans x -0.63..+0.74 m at y = 0.6 m, -1.06..+1.25 m at 1.0 m and -1.61..+1.89 m at 1.5 m, so near the
  camera it is narrower than `x_limits_m` (±0.9). The floor map draws it as a dotted blue outline.
  `control/view_guard.py` post-processes every mode's commands in `control.main`:
  - *Soft stop (all modes, including WASD):* for a robot the camera sees, the velocity part pointing out of the
    view falls linearly from full speed at `slow_m` (0.50 m) inside the edge to zero at `stop_m` (0.20 m); motion
    along the edge or inward is untouched. No-strafe chassis scale their forward speed instead. Simulated on the
    real calibration with camera delay: 0.30 m/s with 0.3 s delay stopped at 0.20 m; 0.53 m/s with 0.4 s delay at
    0.18 m. Waypoints beyond the edge stop at it (then "no camera progress" after 6 s). Needs a heading; a robot
    without one is not limited.
  - *Return (Follow, armed waypoints, plain `control.main`; never keyboard, paused, or without live calibrated
    vision):* a robot the camera has lost whose dead-reckoned estimate (last camera pose + commands actually sent
    since; now kept in every mode) is within `stop_m` of the edge or outside it drives at 0.10 m/s, heading held,
    toward a point 0.15 m inside the stop line, still avoiding the user and the other robot. It stops when the
    camera sees it again or when the estimate says it is back inside ("waiting for the camera").
  - *Watchdog:* returning ends for good once the last camera pose is older than `return_timeout_s` (4 s) or the
    estimate has moved `return_max_m` (0.6 m); the robot then stays stopped with "lost outside the camera view ...
    bring it back into view by hand or keyboard" until it is seen again.
  - Settings: `control.view_guard` in `config.yaml`. **Deploy:** restart `python -m vision.main --gui` (publishes
    the view) and the sole `control.main` on the Mac; without a `view` in the vision message the guard does
    nothing. **Rollback:** `view_guard.enabled: false` and restart both, or revert the branch.
  - Tests: `tests/test_view_guard.py` (polygon vs direct projection, soft stop, return, both watchdogs).
    Unverified on hardware: whether 0.20 m keeps the head tags detectable at the edge (tag 2/6 sit 0.10 m behind
    the centre and swing with the pan), and how far dead reckoning drifts in 4 s on the floor. First check: drive
    one robot by WASD toward a side edge at low speed and confirm it holds with its tags still detected.

- **Line formation (2026-11-22):** the robots stay on a line `control.formation.line_y_m` (1.5 m) in front of the
  camera and the user is the third corner of an equilateral triangle (side = 2h/sqrt(3), h = user's distance beyond
  the line), so it opens as the user walks away and closes as they come nearer. If the robots would cross
  `x_limits_m`, the side is capped and they step forward toward the user (still equilateral), returning to the line
  when it fits; the side never drops below `min_side_m` (0.8 m). The line distance can be set on the Calibration
  page's step 3. Without `line_y_m` the old fixed-size triangle (`distance_m`) is used.
- **Heads look up first (2026-11-22):** until a face has been seen, head tracking tilts up by `search_up_units` (100,
  about 24 deg) from where it started ("up" is the opposite of each robot's tilt direction); the main camera's aim
  takes over whenever it sees the user and the robot. Turning on **Follow user** also starts head tracking on both
  robots (engaging torque first).
- **Calibration run from the dashboard 2026-11-22 11:43 / 11:47:** floor height fitted 0.326 m vs the 0.37 m entered
  (passed the 5 cm check; the advanced checklist flags > 3 cm), then robots and Robot 2's head sweep. Previous files
  are in `calib/history/20261122_1143*` and `..._1147*`.

- **Main camera timestamps after a main-Pi reboot (2026-11-22):** the receiver kept the smallest laptop-minus-Pi clock
  offset ever seen, so after the main Pi rebooted with a different clock every frame looked ~18 h old and vision
  stalled. `camstream/receiver.py` now re-learns the offset when the sender restarts or 5 frames in a row disagree by
  over 1 s.

- **Follow user (2026-11-21):** the dashboard's floor-map panel has a **Follow user** switch (off after every
  monitor restart). With it on, `control.main --waypoints` keeps both robots in an equilateral listening
  triangle with the user (`control.formation`: 1.0 m sides, facing -90° = toward the camera, down the hallway).
  Robot centres are clamped to the hallway, `x_limits_m: [-0.52, 0.55]` (walls at -0.87 / +0.90 m, 0.35 m
  clearance) and `y_limits_m: [0.6, 6.0]`. Turning on click driving or keyboard control turns Follow off.
  Robot sides were swapped to match the physical placement: Robot 1 is on the camera's left (`side: right`,
  the user's right when facing the camera). Follow speed is 0.15 m/s for both robots.
- **Wider head tracking (2026-11-21):** Robot 2's head range and tracking limits are pan 141-641 (~±68°) and tilt
  450-812 (inside the owner-taught 433-812). Rear tag 6 is limited to its measured range only for the full fit
  (`markers.6.valid_units`); outside it, it still gives a tag-centre position. Tag-size (PnP) distances are scaled
  by `markers.size_distance_scale: 1.09` (they read 8-10% short against the floor-anchored fit at 2304x1296).
  Tag 5's centre was re-measured over pans 430-620 with the chassis still: (-0.057, 0.166, 0.227) m. Held still at
  pans 200-600, Robot 2 was located in every frame: x within 5 cm, heading within 9°, distance within ~17 cm.
- **Speed and up/down head tracking (2026-11-21):** the main camera now streams 2304x1296 (2x2-binned full field,
  same lens calibration scaled) at up to 30 fps instead of 4608x2592 at 10: vision runs ~13 fps (was 3-5) and a frame
  reaches the dashboard in ~0.16 s. The master Pi reads its own `~/Capstone_Vision/config.yaml` (backup
  `config.yaml.bak-2026-11-21-fullres`). Pose tolerances halved with the resolution (Robot 1 5 px, Robot 2 8 px).
  Control runs at 20 Hz; follow speed 0.30 m/s, position gain 1.2, Robot 1 turn rate 0.5 rad/s, formation replans
  after 0.10 m, less position smoothing. Robot 2's tilt range is 560-800 (was 690-785) so it can look up at a standing
  face; its rear tag 6 is used only inside its measured tilt range 690-785 (`markers.6.valid_units`). Tag-centre
  positions now take their distance from the tag's apparent size (PnP) instead of intersecting a height plane, which
  at this camera height moved ~15 cm per 1 cm of tag height (~30 cm when the head tilted up).
- **Robot positions without a full tag fit (2026-11-21):** with two or more of a robot's head tags visible, each
  tag's centre ray (at its known height) gives a position and the direction between the tags gives the heading;
  with one tag, the full image-space fit is used if it passes; otherwise the tag-centre ray with the tracker's
  last heading. Extra tags: Robot 1 side tag 3 (nominal geometry) and Robot 2 side tag 5 (2026-11-20 fit), both
  `center_only`. The vision message reports `position_source` (fit / two tags / tag centre). When no tag is seen,
  follow mode dead-reckons each robot on its own sent commands at half speed for up to `control.dead_reckon_s`
  (1.5 s), then stops.
- **Turned robots lost their pose (2026-11-21):** facing the user turns each chassis ~30°, which made the rear-tag
  fits worse (Robot 1 8.2 px, Robot 2 14.7 px with its head panned) and Robot 2's pose went stale; a backwards
  mirror solution (-39° vs 114°) also scored almost as well. Now `formation.max_turn_deg: 20` limits how far a
  chassis turns toward the user (Robot 2's tracking head covers the rest), `head_pose.heading_window_deg:
  [90, 60]` rejects fits not facing roughly down the hallway, and tolerances are Robot 1 10 px / Robot 2 15 px
  (these supersede the 8 / 10 px below). After the change both robots were located in 58-60 of 60 frames.
- **Head wobble tolerance (2026-11-21):** pose fits accept up to `head_pose.max_rms_px` (Robot 1: 8 px,
  Robot 2: 10 px; default 3). Robot 2 now uses only its rear tag 6 (side tag 5 gave >100° heading errors) and
  its head range is pan 311-471 / tilt 690-785. Head tracking from the dashboard is limited to that range by
  `system.robots.2.head_tracking_limits`, so Robot 2 stays located while its head follows the user. Measured
  stationary: both robots located in 76 of 77 frames, under 1 mm / 0.2° jitter.

- **Main Pi restarts (2026-11-21):** `control.main`'s wheel commands travel over one SSH connection through
  the main Pi. It used to stay dead after the main Pi rebooted, so both robots showed "drive server silent"
  and keyboard driving stayed disabled until `control.main` was restarted. `control/ssh_gateway.py` now
  reopens it automatically (at most every 2 s). A new connection has no robot acknowledgements, so
  motion stays replaced by stops until each robot answers again. Verified by killing the live gateway SSH
  process: both links returned to "link ok" within about 5 s. The camera stream to vision also recovers
  by itself once the main Pi's camera sender is back (allow about a minute after a reboot).

- **Branch `feature/face-res-and-feedforward` (2026-11-21; merged into main 2026-11-22). Feed-forward now also runs in
  the dashboard's Follow mode, together with dead reckoning; not yet driven on hardware:**
  - *Follow-mode feed-forward* (`control.feedforward` in `config.yaml`, `user_feedforward` in `control/main.py`):
    while the user walks faster than 5 cm/s, each robot's command gets the user's measured velocity added
    (capped at 0.15 m/s; the robot's `max_speed_m_s` still caps the total), targets re-plan every tick from where
    the user will be 0.4 s ahead, and standing still keeps the `replan_m` hysteresis. In no-strafe mode only the
    part along the chassis is added, once aligned. Waypoint mode is unchanged. Simulated with 0.5 s camera delay
    at 4 fps (`tests/test_feedforward.py`): mean error behind a user walking 0.05–0.10 m/s fell from 24–31 cm to
    2.5–6.4 cm. Turn off with `enabled: false`. Untested with real user-velocity noise; if robots twitch while
    the user stands, raise `min_user_speed_m_s`.
  - *Smaller head-tracking camera frames*: see [head tracker](HEAD_TRACKER.md) "Smaller robot camera frames".
  - On Windows, `tests/test_calibration.py`, `test_heads.py`, `test_monitor.py`, `test_motor_diagnostic.py`,
    `test_waypoints.py` (import `fcntl`), `test_manual.py`, `test_motor_speed.py` and `test_ssh_gateway.py` fail on
    `main` as well; run the full suite on the Mac.
- WASD manual mode selects one robot; simultaneous keys give normalized diagonals. Release,
  Space, tab blur, lost connection, or Stop end movement. The 0.4 s server lease and robot
  0.5 s watchdog stop stale input. `control/manual.py` owns token/sequence/expiry rules.
- `control.main` is the sole laptop wheel sender; do not start a second controller on UDP 5005.
  `control/ssh_gateway.py` relays through the main Pi, with fresh-ACK gating.
- `manual` UDP commands explicitly bypass camera pose requirements. Autonomous `drive` still
  requires compensated pose. Both retain the same robot source-IP restriction/watchdog.
- Motor tests in `monitor/motors.py` stop the robot's drive service before claiming GPIO/I2C,
  serialize via `/tmp/capstone-motor-diagnostic.lock`, then restore it. Do not run standalone
  GPIO tools against an active mixed driver. A file lock alone does not pause that service.
- Main camera and robot feeds remain on the dashboard. Head tracking is independent of chassis
  driving. Robot 1's head servos remain unavailable; its head is mechanically secured.

## Vision/head calibration

Saved camera intrinsics, floor pose, and head geometry remain in `calib/`; do not overwrite
or recalibrate on reboot. The floor-pose filename includes historical height terminology:
`calib/floor_pose_36cm.yaml` is the saved active floor calibration. User lens height was 39.5 cm;
floor tags were 15 cm with about 1.03 m spacing; robot tags have 10 cm black squares.

Robot 1 uses its secured fixed-head rear marker. Robot 2 uses the fitted articulated head
model and timestamped servo feedback; do not treat its moving head marker as a fixed chassis
marker. `calib/robot1_head_pose.yaml` and `calib/robot2_head_pose.yaml` plus config loading
are authoritative. Use [head tracker documentation](HEAD_TRACKER.md) and current files for
actual ranges/transforms. This drive integration changes none of that geometry.

## Follow-mode tracking faults (2026-11-22) and their fixes

Symptoms in a Follow test: Robot 1 "turned randomly" (spun in place) and Robot 2 tracked badly.
Causes, found in the controller log, with fixes:

- **Held heading → endless spin (both robots).** When a robot's only visible tag passes no full fit
  (centre-only side tags, or the head panned far), vision located it from the tag centre and kept
  the *last* heading. That heading never changes while the chassis turns, so the controller kept
  commanding full yaw (e.g. Robot 1 stuck at "95°" with wz −0.45 for many seconds). Fixes:
  - The tracker records when a heading was last *measured*; the message carries `heading_age`.
  - Once the held heading is older than 0.3 s, a single tag's own orientation is measured
    instead (`stale_headings` in `estimate_robots`; still refused past ±35° of pan).
  - `compute_commands` never turns on a heading older than `max_heading_age_s` (0.5 s): it
    translates only (reason "heading held, not turning"), so the held heading stays correct.
- **Head feedback dropped on some frames.** Servo readings reach the laptop 0.1–0.18 s old, and
  vision accepted only samples within 0.12 s of the frame. The newest sample is now carried
  forward along its velocity for up to 0.25 s (`DashboardJointFeedback.interpolate`).
- **Both robots sent to one spot.** With the user near or past a wall, both targets clamped to
  the same point. The planner now plans from a user x kept far enough from the walls for the
  smallest triangle (`FormationPlanner.plan_x`).
- **One-frame user glitches** (y 2.4 → 7.5) moved every target. A jump over 1.5 m must persist
  for 5 steps before the targets follow.
- **Targets outside the camera view.** These made the view guard hold a robot at the edge (Robot 2
  at x 1.5). Targets are now pulled 0.35 m inside the view polygon.
- **Robots on the wrong sides** drove across each other. With both seen, they now trade targets
  when that saves more than 0.5 m of driving (sticky, `FormationPlanner.assign`).

Still true: Robot 2's only fit-capable tag (6) is on the back of its head. With the head
panned more than about 35–55°, only centre-only tag 5 is visible, so Robot 2 has no heading
and will not drive until its head faces nearer forward. The dashboard status says so.

## Tether limit (2026-12-01)

The robots are on physical tethers to the camera and must stay within 1.5 m of it. This is set in
`control.tether` in `config.yaml`:

| Setting | Value | Meaning |
|---|---|---|
| `max_radius_m` | 1.5 | the tether's reach, from the robot centre to its anchor |
| `soft_radius_m` | 1.35 | where the per-tick guard starts |
| `target_radius_m` | 1.3 | the margin that targets are kept inside |
| `anchors` | `{1: [0, 0], 2: [0, 0]}` | vision floor frame; the calibrated camera position is floor (0, 0), lens 0.365 m up |

The code is in `control/tether.py`, and all of it runs on the laptop. `robot/drive_server.py` is unchanged.

1. **Targets:**
   - `FormationPlanner` treats each robot's tether as a limit, like the walls and the camera view. It resizes the
     triangle for both robots, trying larger and smaller sizes, nearest to normal first. Larger brings the robots
     toward the camera.
   - If needed it also turns the triangle.
   - If no full triangle fits (`_toward_anchor`), it places both robots the same distance from the user, mirrored
     about the user-to-anchor line (turned up to 45° off it if the view requires), as wide apart as fits (up to
     the usual 60°), and at least 0.6 m apart.
   - A spot the wall or near-camera limit would move counts as not fitting, so the search never trades balance
     for it.
   - Feasibility (view margin and tether) is cached on a 2 cm grid, tested at each cell centre with half a cell
     diagonal of extra margin.
   - Every target, formation or waypoint, is then clamped onto the 1.3 m circle (`Tether.clamp_target`) as a
     safety net.
   - The tether plus the camera view leave little room: within 1.3 m of the camera and 0.35 m inside the view,
     the robots can only be at about x −0.6 to +0.5, between y 0.6 and 1.25. Past about 2.3 m from the camera, no
     60° triangle fits.

   Replay of the Follow run `20261122_141957` (5,142 steps) with the view and tether:

   | Measure | Result |
   |---|---|
   | Distance imbalance | 0 on every step |
   | Targets within the tether | 100% |
   | Targets inside the view margin | 99% |
   | Robot separation (min / median) | 0.60 / 0.95 m |
   | Planning time (median / max) | 2.1 / 8.5 ms, plus a slower start while the cache fills |
2. **Dashboard clicks:** `WaypointStore.set` rejects a destination beyond 1.5 m, the same way as one outside the
   working area. A click between 1.3 and 1.5 m is accepted and driven to the 1.3 m circle.
3. **Every control tick** (`apply_tether`, after the view guard, in every mode including keyboard): past 1.35 m,
   the outward part of the body-frame command is removed, using the robot's heading:
   - Strafing robots keep the sideways part.
   - No-strafe robots have outward forward or backward motion blocked.
   - Rotation and inward motion always stay allowed. The reason shows "…; tether limit".
   - The guard judges a robot by its fresh camera pose, else its dead-reckoned estimate, else (keyboard) the
     latest camera pose with a heading. Stop commands are left alone, so the existing "no fresh compensated
     pose → zero velocity" rule is unchanged.

**Changing the reach from the dashboard:** the navigation bar has a **Tether ___ m** box and a **Set tether**
button (0.5–5 m), and the map draws the reach (solid) and the target circle (dashed) around the anchor.
- `POST /api/navigation/tether {"max_radius_m": …}` (`SystemMonitor.set_tether_reach`) backs up `config.yaml` to
  `calib/history/`, then rewrites only the three radii in `control.tether` (`set_reach_in_config`). The soft
  limit and the target circle keep their distance inside the reach, 0.15 m and 0.20 m (`Tether.with_reach`).
- Click checks use the new reach at once.
- `control.main` reads the tether from `GET /api/navigation` every step (`tether_update`) and switches without a
  restart. It logs "Tether limit now …, from the dashboard", and the black box records a `tether` event.
- Checked live 2026-12-01: 1.5 → 1.6 → 1.5 m; the controller switched both times and `config.yaml` was restored.
  This needs `--waypoints` (the dashboard's controller); a controller started without it keeps the config value
  until restarted.

**Known gap:** keyboard driving with no camera pose at all this tick is not limited. There is nothing to judge
the distance by.

Tests: `tests/test_tether.py`.

**Validation:** software only, with no floor test yet. The laptop controller must be restarted to load it; the
dashboard must be restarted for the click rejection.

## Unequal robot distances to the user (2026-11-22)

**What the black box showed.** In the Follow run `20261122_141957`, you marked "R2 too far" at 118 s, "now R1 too
far" at 167 s and "take too long to decide" at 264 s.
- The robots were mostly where they were told to go. The targets themselves were unequal: their distances to the
  user differed by a median 0.38 m (90th percentile 0.61 m), and by more than 0.3 m 57% of the time.
- At 118 s the user stood at (−0.63, 2.61). Robot 2's spot on the line, (0.33, 1.00), was 1.87 m from the user.
  Robot 1's spot (−1.56, 1.00) was outside the camera view, so `inside_view` pulled Robot 1 alone in to
  (−1.23, 1.39), only 1.36 m away. At 167 s the same thing happened mirrored (2.26 m vs 1.65 m).
- This low camera's view is narrow near it: usable x is only −0.73 to +0.59 m at the robots' line (y 1.0) with
  the 0.35 m margin. So the per-robot view clamp moved a target on 89% of steps.

**Fix** (`FormationPlanner.side_for` / `layout`; the planner gets the view each step through `set_view`):
- The camera view now limits the triangle the way the walls already did. If either robot's spot is outside
  the view, the triangle shrinks for **both** robots (one can't go further back, so the other comes forward too),
  keeping both distances to the user equal and the shape equilateral.
- If even `min_side_m` doesn't fit (the user within about 1 m of the view edge), the triangle also turns about
  the user by the least amount that fits, in 5° steps up to 60°.
- `inside_view` in `compute_commands` remains only as a safety net.

Replayed on the same run's user positions:

| | Before | After |
|---|---|---|
| Target distance imbalance (median / 90th percentile / max) | 0.37 / 0.62 / 0.76 m | 0 / 0 / 0.12 m |
| Steps with imbalance over 0.1 m | 77% | 1% |
| Steps where the view clamp moved a target | 89% | 0% |
| Planning time per step (median / max) | — | 0.7 / 2.6 ms |

**Slow settling** (the 264 s mark): follow targets sat 0.35 m inside the view, but `view_guard.slow_m` was 0.50,
so the guard slowed every approach to a target near the edge, and robots crawled the last 0.1–0.3 m for seconds.
`slow_m` is now 0.35, matching the target margin; `stop_m` stays 0.20.

Tests: `tests/test_follow_fixes.py`.

**Not covered:** a robot that falls behind its target at runtime (a slow or held robot) doesn't move its partner;
the balancing happens in planning. If that shows up in the black box, a follow-up could re-plan from where the
held robot actually is.

## User position jumping and jitter (2026-11-22)

**What the black box showed.** The session `20261122_133643` ran for 10 min with the robots idle. Standing still,
the user position was steady (about 1 cm), so the jumps were not plain noise.
- **Background people:** for 60–120 s, 96% of user positions were at y 8–9 m; for 120–300 s, about 45% were.
  The events show `user_seen` at (1.2, 9.0) again and again, and once at (−4.5, 4.3).
- **Switching between nearby people:** frame-to-frame steps reached 0.3–0.7 m (95th percentile).
- **Hidden feet:** positions also collapsed to y ≈ 1.0–1.3, where the robots stand.

**Causes:**
- `area` (x ±5, y −1…10) let anyone in the lab be a candidate.
- With no current track, the most confident detection won, which was often a fully visible person far behind.
- A nearest-person switch needed only 3 rejected frames.
- A near user's head is usually cut off by this low (0.33 m) camera. The "head in view" test (box top > 3 px)
  then treated the image edge as the head, which read about 0.3 m off. It also taught a wrong user height.

**Fixes:**
- **Hallway area:** `people.user_area` (x ±2, y 0.3–7 m) is the only place a user can be.
- **Identity gate** (`UserTracker.select`):
  - While the user is tracked, only a detection within `max_jump_m` of the prediction counts as the user.
  - After the user is lost, someone near the last position is preferred. The radius grows at
    `walk_speed_m_s` (0.5 m/s), until `forget_after_s`.
  - With no user at all, the person nearest the camera, seen in `confirm_frames` (2) detections in a row,
    becomes the user.
- **Hidden feet** (`robot_image_boxes`, `locate_person`): if a person's foot point falls inside a robot's image
  outline (chassis plus mast/head, convex hulls), they are placed by the head at the user's learned height. If
  their head is cut off too, the feet are kept.
- **Head in view** now means the box top is at least 3% of the frame height below the edge. Height is learned
  only from such frames (`UserTracker.head_height`).
- Every located person now goes into the vision message (`people`: x, y, confidence, feet, user), and the
  black box records it. Next time, `window` can show who else was there.

**Checked:**
- A 2-minute live capture (1,882 frames, 1–4 people per frame, 12% of detections beyond 7 m) replayed through
  the old and new logic:
  - Identity jumps over 0.5 m: 2 (up to 3.95 m) before, 1 after. That one is a person walking right in front
    of the lens (about 0.4 m) and cutting the user's box; the position recovered within about 0.5 s.
  - Step 95th percentile: 0.058 m before, 0.037 m after.
  - The user was reported in 100% of frames.
- Live for 20 s with 2–3 people in view: x sd 3.5 cm, y sd 4.9 cm, largest step 7.6 cm, no switches.
- Tests are in `tests/test_people.py`.

**Not covered:** two people both near the hallway centre. The nearest one to the camera becomes the user, and
it stays the user while it is tracked. (See "Crowds" below for passers-by and the **Re-pick user** button.)

## Crowds: demo-day hotfix (2026-12-04, branch `hotfix/crowd-robustness`)

Many people in the main camera at once. Software and simulation only: not run on the robots or with a real crowd.

**Deployed 2026-12-04 08:47:** merged into `main` together with that morning's dashboard calibration. Vision,
the dashboard and `control.main` were restarted on the laptop. The changes are laptop-only, and both robots'
head-tracker files already matched the repo.
- Checked live: all three Pis seen and the main camera live (about 11 fps, calibrated).
- `bystander_keep_out_m` 0.5, `gate_m` 0.4 / `gate_speed_m_s` 1.5 and `hide_feet` are loaded.
- Re-pick user went through to vision (dashboard → `/api/user/repick` → vision log "Re-picking the user").
- Not yet seen with the robots driving or with a real crowd.

**What would have gone wrong:**
- Nothing crashes or slows down. With 300 people per frame the vision message is 20 KB (the UDP limit is 64 KB)
  and a frame takes ~56 ms of pipeline time; with 30 people, ~17 ms, the same as with none.
- **Identity:** while the user was briefly hidden (someone walking in front), any person within 1 m became the
  user, and the track then stayed on them.
- **Keep-out:** robots kept away from the user and each other only, so they would drive straight at bystanders.
- **Heads:** a head camera with several faces stayed on whichever face it had last, which could be a bystander.

**Changes** (each one can be turned off in `config.yaml`):

| Change | Where | Off switch |
|---|---|---|
| Short-gap gate: right after a sighting, only someone within `gate_m` 0.4 m + `gate_speed_m_s` 1.5 m/s × time since (at most `max_jump_m`) can be the user | `UserTracker._gate` | `user_tracking.gate_speed_m_s: 0` |
| Other people are tracked too; a detection nearer someone else's predicted position than the user's is that person, not the user | `UserTracker.others`, `_update_others` | `user_tracking.separate_people: false` |
| Feet behind a nearer person (foot point inside a lower person's box) are placed by the head, like feet behind a robot | `vision/people.py` `hiding_people` | `people.hide_feet: false` |
| Every other person within 1 s (`people`, `people_age` in the vision message) is a keep-out: no motion toward them within `bystander_keep_out_m` (0.5 m), in Follow, click waypoints and the view guard's return | `control/controller.py` `bystander_obstacles` | `control.limits.bystander_keep_out_m: 0` |
| Head camera with several faces: keep the face near the main camera's aim at the user | `monitor/page.html` `pickFace` | — (see [head tracker](HEAD_TRACKER.md)) |
| **Re-pick user** button (floor-map panel): forget the tracked user; the person nearest the camera becomes the user (2 detections), not the one just dropped (for 10 s, while tracked) | `POST /api/user/repick` → vision `POST /user/repick` → `UserTracker.repick` | — |

A "person" within 0.3 m of a robot centre is taken to be the robot itself and is not a keep-out. A person within 0.4 m
of the user is the user's own detection. Keyboard driving is not limited by bystanders.

**At the demo:** if the robots follow the wrong person, have the presenter step to the front, nearest the camera,
then press **Re-pick user**. It needs `vision.main --gui` (the normal start). Otherwise the dashboard says that vision
is not running with `--gui`.

**Simulated** (`simulate_crowd` in `tests/test_crowd.py`): a low, wide camera like the real one, the user standing
then walking, and bystanders crossing the hallway, many between the camera and the user, walking around the user
(0.6 m). A nearer person hides 60% of someone, which removes the detection, or less, which narrows the box. 5% of
detections are missed at random, at 8 detections/s. 10 one-minute runs at each crowd size:

| Bystanders | Old: frames on a bystander | New | Switches old → new |
|---|---|---|---|
| 3 | 40% | 3% | 71 → 3 |
| 6 | 59% | 16% | 86 → 12 |
| 15 (dense) | 83% | 55% | 59 → 46 |

The user was reported in ≥ 97% of frames with the new tracking. Remaining switches come from a person who was
also hidden stepping out within ~0.5–0.7 m of a hidden user. Position alone can't tell them apart. The next step
would be appearance (clothing colour), checked against a real recording with several people.

**Checked live (locally, not on the robot network):** `vision.main --gui` on `sim/sim.mp4` (real YOLO, ~15 fps)
with the dashboard; clicking **Re-pick user** reached vision, dropped the user, and re-picked. Tests:
`tests/test_crowd.py` (11). The full suite on Windows has the same failures as `main` (`fcntl`, `scipy`, socket
timeouts); dashboard tests pass with a stub `fcntl`.

**Deploy:** pull this branch on the demo laptop and restart `python -m vision.main --gui`, `python -m monitor` and the
sole `control.main` (`--robots 1,2 --waypoints --arm`), and reload the dashboard page. Nothing changes on the Pis.
**Rollback:** the off switches above, or check out `main` and restart the same three programs.

**First checks at the venue:**
- With people walking past, watch the floor map and `python tools/blackbox.py events` for user switches.
- Stand someone 0.4 m from a robot's path in Follow: it should not drive toward them. It slides past or holds.

## Multi-agent work checklist

1. Read `AGENTS.md`, this handoff, and the subsystem document; inspect `git status`, recent
   commits, live unit definitions, and existing process arguments before changing them.
2. Agree on file ownership/task boundaries. Do not overwrite another worker's files or commit
   their unrelated modifications. Avoid concurrent motor/servo tests and deployments.
3. Preserve canonical calibration and raw evidence. Back up live robot files before deployment.
4. Disable dashboard keyboard/waypoint modes and stop the sole controller before drive deployment.
   Keep camera/head processes intact unless the task actually needs to change them.
5. Verify without motion first: full pytest suite, service status, backend telemetry, zero
   effective commands, physical Hiwonder M1 zero, TB duty zero, no fault. Record physical test
   conditions explicitly; passing software tests does not establish wheel direction or floor motion.
6. Update these documents and relevant calibration/config when behavior changes. Record unresolved
   checks, deployment/rollback steps, and tests in the commit/PR description.
7. Fetch/rebase before pushing shared `main`, preserving other agents' commits. All changes requested
   in this project should be committed and pushed. Leave the working tree understandable for the next agent.

## Useful verification commands

```sh
.venv/bin/python -m pytest -q
ssh robot-pi1@192.168.50.105 'systemctl status capstone-drive-1.service --no-pager'
ssh capstone-pi2@192.168.50.12 'systemctl status capstone-drive-2.service --no-pager'
```

For a UDP status query, run from the main Pi and send `{"type":"status"}` to robot UDP 5700;
this is read-only. `mixed_drive` in Robot 1 replies exposes backend, real Hiwonder commands,
TB target/actual rates, PWM, low-speed guard and latched fault. The dashboard APIs
`/api/navigation`, `/api/motors`, and `/state` are also read-only GETs. Do not confuse a target,
a stale ACK, or an HTTP success with a confirmed physical movement.
