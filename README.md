# robot-command-relay

The remote command path for a Unitree robot. **It runs on the robot's own high-level
computer**, and it is the only component in this ecosystem that can make the robot move.

Split out of `robot-telemetry-agent` (formerly `robot-splunk-bridge`), which is read-only.
They shared a repo because they share a build recipe and a deploy target, but nothing else:
a name that said "splunk" made the robot's control path invisible to anyone auditing it.

## Why on the robot

DDS cannot be read or published across a subnet boundary on these robots. Measured on a Go2:

| From | DDS topics visible |
|---|---|
| The robot's own subnet (`192.168.123.0/24`) | **122** |
| Another subnet, routed (ping works, 1.3 ms) | **2** |
| Another subnet with explicit unicast DDS peers | **3** |

So the process that publishes commands has to live next to the robot's DDS, and what
crosses the network is HTTP. Full reasoning: `robot-splunk-docs/RED-Y-DDS.md`.


## Go2 vs G1

**`host/g1/uplink-failover.sh`** (+ `.service`, runs as root on the G1's PC2) is not part of
the relay: it is host config for the G1, kept here because the relay is what depends most on
the uplink. On the G1, eth0 is the internal bus and never loses carrier, so unplugging the
external cable never triggers a failover; the script probes the wired gateway and demotes
the wired default route when it stops answering. Test: `tests/test_uplink_failover.sh`.

**The senders.** `src/sender_core.hpp` is the safety envelope — allowlist by construction,
velocity clamp, dead-man switch, EOF stops the robot — and it is ONE file for both robots.
`src/go2_command_sender.cpp` (was `command_sender.cpp` until 2026-10-01) and
`src/g1_command_sender.cpp` add only their SDK client and verb table. `./build.sh` builds
both; `relay_server.py` runs the one `ROBOT_MODEL` names, with that robot's allowlist
(`VERBS_BY_MODEL`), and **refuses to start** if `SENDER_BIN` names another binary — the stale
`command_sender` included. Test the envelope with a fake robot: `bash tests/test_sender_core.sh`
(needs the SDK; CI skips it).

The G1's table is narrower and uses the FSM ids measured on this robot, not the SDK's
convenience calls — its header says why each verb is in or out. In short: no `damp`, no
`zero_torque`, no SDK `Squat()` (observed half-falling), walk is FSM 501.

| | Go2 | G1 |
|---|---|---|
| env | `relay.env.example` | `relay.g1.env.example` (`ROBOT_MODEL=g1`, clamps 1.2 / 0.5 / 1.2) |
| unit | `systemd/robot-command-relay.service` | `systemd/robot-command-relay.g1.service`, installed under the same name |

This repo serves both robots. Files prefixed `go2_` run only on the Go2, `g1_` (or under
`host/g1/`) only on the G1, unprefixed ones on both; `ROBOT_MODEL` picks the variant. The
full map — what runs where, per repo — is `robot-splunk-docs/QUE-CORRE-EN-CADA-ROBOT.md`.

## Shape

```
AI-VL executor (anywhere) ──HTTPS/VPN──▶ relay_server.py ──stdin──▶ command_sender ──DDS──▶ 🤖
                                         allowlist, rate limit      clamp, dead-man
                                         token, audit log           allowlist by construction
```

- **`relay_server.py`** — stdlib only (the robot has Python 3.8). Bearer token on every
  request, per-second rate limit, verb translation (no passthrough), audit log.
- **`src/command_sender.cpp`** — native Unitree SDK, no ROS2. Owns the safety envelope:
  velocity clamp, dead-man switch, and a dispatch table with no generic `api_id` path, so
  acrobatics simply do not exist here. Closing its stdin sends `StopMove` before exiting.

## Defences, from outside in

1. **Bearer token** on every request, separate from the Splunk token.
2. **Rate limit** per second, so a stuck caller cannot flood the control bus.
3. **No passthrough.** Verbs are translated to a fixed line protocol; an unknown verb is
   rejected here and would be rejected again by `command_sender`.
4. **Velocity clamp** to `MAX_VX` / `MAX_VY` / `MAX_VYAW`, whatever the caller asks for.
5. **Dead-man switch** in `command_sender`, not here, so it still protects the robot if
   this process hangs or is killed.
6. **EOF stops the robot.** If the HTTP layer dies, stdin closes and `StopMove` is sent.
7. **Audit log**: one line per command with time, source address, verb and result.

## Deploy to the robot

```bash
ssh unitree@<robot-jetson>
git clone https://github.com/unitreerobotics/unitree_sdk2.git ~/unitree_sdk2
git clone <this-repo> ~/robot-command-relay
cd ~/robot-command-relay && ./build.sh

printf '%s' 'A-LONG-RANDOM-STRING' > ~/.relay_token && chmod 600 ~/.relay_token
sudo cp systemd/robot-command-relay.service /etc/systemd/system/
sudo systemctl enable --now robot-command-relay
```

Updating later: `git pull && ./build.sh && sudo systemctl restart robot-command-relay`.
The rebuild is **not** optional — the binary is gitignored, so a pull brings new source
without rebuilding it.

The token lives in `~/.relay_token`, outside the repo: a pull never overwrites it and a
push never leaks it.

## Build

```bash
UNITREE_SDK2_DIR=~/unitree_sdk2 ./build.sh     # x86_64 or aarch64, same command
```

## Run

```bash
RELAY_TOKEN=... ./relay_server.py              # spawns ./command_sender itself
```

## Configuration

| Variable | Default | Meaning |
|---|---|---|
| `RELAY_BIND` | `0.0.0.0` | Address to listen on. Should be the VPN-facing address only |
| `RELAY_PORT` | `8092` | HTTP port the AI-VL executor forwards to |
| `RELAY_TOKEN_FILE` | `~/.relay_token` | Read when `RELAY_TOKEN` is unset; refuses to start without a token |
| `DDS_IFACE` | `eth0` | Interface CycloneDDS binds to. **Required** — `Init(0, iface)` alone receives nothing |
| `MAX_VX` / `MAX_VY` / `MAX_VYAW` | `0.6` / `0.4` / `1.0` | Velocity clamps, enforced in `command_sender` |
| `DEADMAN_MS` | `1000` | A movement not refreshed within this window is stopped automatically |
| `RELAY_UDP_PORT` | `0` (off) | UDP port for continuous teleop: `move` and `stop_move` only, HMAC-authenticated with the relay token. See the UDP block in `relay_server.py` |
| `MAX_PER_SEC` | `20` | Rate limit |
| `AUDIT_LOG` | `/var/tmp/robot-relay-audit.log` | One line per command |
| `JOINT_BRIDGE_BIN` | `./g1_joint_bridge` | G1 only: the joint-state reader `GET /joints/stream` runs |
| `ODOM_BRIDGE_BIN` | `./g1_odom_bridge` | G1 only: the odometry reader behind `GET /odom/stream` and `POST /walk/control`; without it both answer 404 |
| `WALK_MAX_M` `WALK_VX` `WALK_VY` `WALK_VYAW` | `10.0` `0.3` `0.15` `0.4` | G1 only: the most one walk to a point may cover, and its top speeds (m, m/s, rad/s) |
| `WALK_NAV2_URL` | unset | G1 only: g1_nav's `relay_bridge` HTTP API on this machine (e.g. `http://127.0.0.1:8095`; 8094 is the video pipeline). Set, and the bridge up, a `goto` that goes somewhere is walked by **Nav2** (unitree_ros2 `g1_nav/nav.sh`); turns in place and a relay without it keep the walk below |
| `NAV2_GOAL_CLEARANCE` | `0.35` | G1, with Nav2: how far (m) a goal must be from everything the lidar sees. One closer is moved up to 30 cm to where there is room, or refused (plan and goto) — Nav2 never reaches a point on a wall |
| `WALK_CLEARANCE` `WALK_GOAL_CLEARANCE` | `0.30` `0.22` | G1 only: metres a walk keeps between the robot's centre and what the lidar sees, on the way and where it ends (a table) |
| `LIDAR_SELF_M` `LIDAR_TILT_TOL_DEG` | `0.45` `3` | G1 only, read by `g1_lidar_bridge`: points nearer the lidar than this are the robot itself (its hands); the floor band grows this many degrees with distance |
| `LIDAR_BRIDGE_BIN` | `./g1_lidar_bridge` | G1 only: the Mid-360 obstacle map behind `GET /lidar/stream`; with it built a walk needs fresh lidar (`WALK_REQUIRE_LIDAR=0` walks blind) plans its way round obstacles (A* on a 10 cm grid keeping 0.35 m clear, replanned on every lidar frame, obstacles remembered 2 s; `walk.path` in the answer) and still stops `WALK_STOP_M` (0.5 m) before anything that steps in front. Mount: `LIDAR_MOUNT_ROLL_DEG` (180, upside down), `LIDAR_MOUNT_YAW_DEG` (0) |
| `JOINT_MAX_CLIENTS` | `4` | G1 only: joint viewers at once; one more gets 503 |
| `JOINT_IDLE_S` | `10` | G1 only: the bridge keeps running this long after the last viewer leaves |
| `JOINT_RATE_HZ` | `30` | Read by `g1_joint_bridge`: lines per second (clamped 1-60) |
| `JOINT_STATE_TOPIC` | `rt/lowstate` | Read by `g1_joint_bridge`: `rt/lf/lowstate` (20 Hz) is the cheap alternative |
| `HANDS` | `1` | Read by `g1_joint_bridge` and `g1_joint_sender`: `0` = leave the BrainCo hands on `/dev/ttyUSB*` alone |
| `HAND_SPEED` | `300` | Read by `g1_joint_sender`: finger speed, of the hand's 1..1000 (capped at 600) |
| `JOINT_SENDER_BIN` | `./g1_joint_sender` | G1 only: what `POST /joints/control` spawns on "take" |
| `JOINT_CTL_MAX_PER_SEC` | `30` | G1 only: rate limit of `/joints/control`, apart from `/cmd`'s (a release is never limited) |
| `JOINT_CTL_ALLOW` | every arm joint + `waist_yaw` | Joints the page may move. Read by the relay (to report it) and by `g1_joint_sender` (to enforce it) |
| `JOINT_CTL_FSM_OK` | `500,501` | Read by `g1_joint_sender`: FSM ids control may start and stay in (Walk) |
| `JOINT_CTL_MAX_VEL` / `JOINT_CTL_EXCURSION` | `0.5` / `0` | Read by `g1_joint_sender` (and the excursion also by the relay, to report it): rad/s, capped at 1.0; and rad from where the joint was taken, `0` = off, the full URDF range |
| `JOINT_CTL_DEADMAN_MS` / `JOINT_CTL_RELEASE_MS` | `1000` / `5000` | Read by `g1_joint_sender`: silence before the arm is frozen / handed back |
| `JOINT_CTL_MAX_ACC` | `2.0` | Read by `g1_joint_sender`: rad/s² — how fast a joint's speed may change (smooth starts and stops), capped at 10 |
| `JOINT_CTL_STALL_FRAC` / `JOINT_CTL_STALL_MS` | `0.3` / `150` | Read by `g1_joint_sender`: a joint pushing over this share of its rated torque (beyond what holding the arm up costs) for this long, short of its command, stops where it is |
| `JOINT_CTL_FEEDFORWARD` | `1` | Read by `g1_joint_sender`: share (0-1) of the arm's modelled weight sent as torque so the arm does not sag under the kp spring (rule 11 of `joint_ctl_core.hpp`); `0` turns it off |
| `GESTURE_SPEED` | `1.0` | G1 only: the recorded gestures time-scaled (`t = frame / rate_hz / speed`), clamped 0.1-1.0. Read once at start-up; a gesture too long at this speed (over 60 s) is not offered |
| `GESTURE_RETURN_SPEED` | `0.5` | G1 only: the way back from a held pose (hug, present...) at this share of `GESTURE_SPEED`, clamped 0.2-1.0. At Unitree's own pace the robot stepped to catch itself (2026-12-03) |
| `GESTURE_MAX_VEL` | `6.0` | G1 only: rad/s, capped at 6. The most a gesture may ask of a joint between two frames (one that needs more at `GESTURE_SPEED` is skipped at load), and passed to the sender's gesture profile |
| `GESTURE_MAX_ACC` | `45` | Read by `g1_joint_sender` in the gesture profile only: rad/s², capped at 60 |
| `GESTURE_STALL_FRAC` | `0.3` | Read by `g1_joint_sender` in the gesture profile only: rule 8's share of the rated torque, 0.1-0.8. **The knob to tune on the robot** if fast arms trip the stall guard on their own inertia |
| `GESTURE_DIR` | `gestures/` next to `relay_server.py` | G1 only: where the recordings are |

## Endpoints

| Endpoint | Purpose |
|---|---|
| `GET /health` | Sender liveness, allowed verbs, and what the robot reports about its own video, telemetry and safety limits |
| `POST /cmd` | `{verb, vx?, vy?, vyaw?, ts?}` — moves the robot. `ts` (the caller's clock) orders it against the UDP path: a `move` older than the last accepted command or stop is refused with 409 |
| UDP `RELAY_UDP_PORT` | `move` / `stop_move` datagrams, 40 bytes, HMAC; an authenticated one is answered with a 28-byte ack, anything else with silence |
| `GET /joints/stream` | **G1 only, read-only.** The joint state for the app's Joints page: one JSON line per tick (`src/g1_joint_bridge.cpp` documents the fields) until the caller hangs up, `{"stale": true}` when nothing new arrives within 1 s. Same token |
| `GET /audio/listen?seconds=N` | **G1 only.** N seconds (at most `MIC_MAX_S`, 15) of the robot's own microphone as a 16 kHz mono WAV. The relay switches the voice service's mic mode on (voice API 1008, through `g1_audio_sender`), reads PC1's multicast `239.168.123.161:5555` — which never leaves the robot's internal network — and switches the mode off after `MIC_IDLE_OFF_S` (60) without a listen. 504 when no audio arrives within 3 s, 409 while another listen records. Same token |
| `POST /joints/control` | **G1 only, MOVES the arms.** `{op: take}` → `{session, allowed, state, w}`; then `{op: target \| hand \| keepalive \| status \| release, session, joint?, q?, side?, finger?, pos?}` (`hand`: one finger, 0 open .. 1000 closed); `{op: trajectory, session, points}` and `{op: cancel, session}` (below). One session at a time. Same token |
| `GET /odom/stream` | **G1 only, read-only.** Where the robot thinks it is: `rt/state_estimator/odom_torso` as one JSON line per tick (`{t, age_ms, x, y, z, yaw, vx, vy, wz}`, odom frame, origin where it booted; `src/g1_odom_bridge.cpp`), `{"stale": true}` when nothing new arrives within 1 s. Same token |
| `GET /odom/trail` · `POST /odom/trail` | **G1 only.** Where the robot walked since it booted, recorded on the robot all the time whoever moves it (a point every 3 cm, the last 6000): `{ok, points: [[x, y, yaw, t]], cleared_at}`. POST `{op: clear}` starts it again. Same token |
| `POST /walk/control` | **G1 only, MOVES the robot.** `{op: goto, dx, dy, dyaw}` walks to a pose relative to where it stands (m forward, m left, rad left; at most `WALK_MAX_M` and half a turn), closing the loop on its odometry here on PC2: first straight to the point holding its heading, then a turn in place. `speed: {vx, vy, vyaw}` (top speeds, ≤ 1.2 / 0.5 / 1.2; the stop distance grows with vx) or `"auto"` (it picks: up to 0.9 m/s in the open, 0.3 near things) and `mode: walk | run` (switched first, only from Walk or Run — never stands a squatting robot up) are optional. `{op: plan, dx, dy, dyaw}` answers the way it WOULD take (`plan: {start, goal, path}`) and moves nothing: the page shows it and the operator accepts it with a goto. `{op: cancel}`, `{op: status}`. The answer's `walk` follows the planner's contract: `state` success / uncertain / failure / cancelled, `reason`, `error {pos_m, yaw_deg}`, `start`, `goal`, `pose`. The moves go through `command_sender` (its clamp and dead-man hold); any `/cmd` or UDP command but `keepalive` cancels it (the operator wins), and it is refused while the Joints page holds an arm. **It has no eyes**: nothing sees an obstacle. Same token |
| `POST /walk/move` | **G1 only, MOVES the robot — for g1_nav's bridge only.** `{verb: move, vx, vy, vyaw}` or `{verb: stop_move}`: Nav2's velocity for a walk handed to it (`WALK_NAV2_URL`), clamped like a walk's. **Refused (409) unless such a walk runs**, so Nav2 never moves the robot on its own; unlike `/cmd` it does not cancel that walk. The operator still wins: any `/cmd`, UDP command or stop cancels the walk and Nav2's goal with it |
| `GET /lidar/stream` | **G1 only, read-only.** The obstacle map around the robot from its Mid-360 (`src/g1_lidar_bridge.cpp`: `{t, age_ms, pts_s, floor, tilt_deg, odom, pose, res, cells}`, cells = occupied squares in the odom frame), at 2 Hz and 10 cm for the page; the walk reads the full 5 Hz / 5 cm one. Needs the lidar pointed at PC2: `tools/livox_set_host.py set 192.168.123.255`. Same token |
| `GET /lidar/cloud` | **G1 only, read-only.** The 3D point cloud around the robot for the page's 3D view: the lidar bridge's `{"kind":"cloud", pose, res, n, xyz}` lines, `xyz` = base64 of N×3 little-endian int16 centimetres (x, y odom frame, z over the floor), 8 cm cubes seen in the last 0.7 s, twice a second (`LIDAR_CLOUD_MS`, `LIDAR_CLOUD_KEEP_MS`). Same token |

### The joint stream (G1)

`g1_joint_bridge` reads `rt/lowstate` and the two hands, and prints them; it cannot move
anything (no DDS publisher, and its Modbus code only builds read requests). The hands are
BrainCo Revo 2 on the FTDI board PC2 sees as `/dev/ttyUSB*` — left id 126, right id 127, 460800
baud; `src/brainco_modbus.hpp` has the registers and why (tested in CI:
`pytest tests/test_brainco_modbus.py`). The relay's user must be in `dialout` to open them. The relay starts it with the first viewer and stops it
`JOINT_IDLE_S` after the last one, keeps only its newest line (a slow viewer skips lines, never
delays another), and caps viewers at `JOINT_MAX_CLIENTS`. It runs inside the relay's unit, so
under the same limits (`CPUWeight`, not a quota: see the unit file). Test: `pytest tests/test_joint_stream.py`. Plan and next steps:
`.claude/roadmap/G1-CONTROL-ARTICULAR.md` on the workstation.

### Moving arm joints (G1)

`POST /joints/control` is how the Joints page moves the arms, the waist yaw and the fingers. `take` spawns `g1_joint_sender`,
which publishes `rt/arm_sdk` while the robot's own controller (PC1) keeps balancing; after the
release ramp the sender exits, and the session is over. **Every limit lives in
`src/joint_ctl_core.hpp`** — read its header: FSM gate (Walk only), no jump at the start (targets
begin where the joints are, weight ramps 0 → 1 in 2 s), allowlist, the URDF range (and an
optional maximum excursion), a speed cap with smooth acceleration (200 Hz), a dead-man (frozen after 1 s of silence, released
after 5 s), a release that ramps too, a stall guard (a joint that keeps pushing over 30% of its
rated torque for 150 ms while short of its command gives up where it is — the full range lets an arm reach
the body; the torque spent holding the arm's own weight is taken out first, `src/arm_gravity.hpp`,
or merely lifting the arm forward tripped it) and a temperature release (75 °C). The arm model is
generated from the URDF by `tools/gen_g1_arm_model.py` into `src/g1_arm_model.hpp`. It is plain C++ with no SDK, so CI tests it:
`pytest tests/test_joint_ctl_core.py` (builds `tests/joint_ctl_test.cpp` with g++).

**Trajectories** (2026-10-30): a planner (GR00T, an IK, a replayed demo) hands the arm a whole
motion — `{op: "trajectory", session, points: [{t: s, q: {joint: rad}, hands?: {left|right: [6 x
0-1000]}}]}`. The relay checks it before anything moves (t > 0 and increasing, at most 60 s and
600 points, allowed joints only, the first point names every joint it moves, and **no joint
faster than `JOINT_CTL_MAX_VEL`**, from where the arm is measured to be and between points),
then feeds the sender one `targets` line (every joint of the point at once, all or nothing) 20
times a second, interpolating; each point's fingers go when its time comes. Every rule of the
core still applies. Every answer in the session carries `trajectory: {state, reason, t,
duration, points, error_rad}`, the planner's contract (`G1.md` §6.9): `running`, then `success`
(every joint within 0.05 rad of the last point, measured on the joint stream), `uncertain` (not
there 3 s after the end, or no measured pose), `failure` (a stall, a hot motor, the release, a
refusal) or `cancelled` — `{op: "cancel"}` freezes the arm where it is. While one runs, `target`
and `hand` are refused.

**Grasp by touch** (rule 12, 2026-10-30): `{op: "grasp", session, side, force?}` closes that hand's
flexing fingers (not the thumb's rotation) and stops when the thumb and one more fingertip read at
least `force` N (1 by default, `GRASP_FORCE_N`) on a valid reading, or their motor stalls — then
holds a little past that point. Every answer carries `grasp: {left|right: {state, forces}}`:
`closing`, then `held` (with the five fingertip forces), `empty` (closed with nothing in it) or
`uncertain` (not decided in `GRASP_MS`, 4 s). On `held` the touching fingers **squeeze**: the hand's current mode at `GRASP_CURRENT_MA` (250, never over 450, under the hand's 500 mA protection) — position mode stops a finger on contact with ~0 mA and does not hold anything. `thumb` (0-1000) turns the thumb opposite the fingers before closing (a power grip). `{op: "open", session, side}` opens it, and any position write (a slider, the release) ends the squeeze. The joint
stream carries the fingertips too: `left|right.touch`, five newtons, `null` for a void reading.

While a session is open the relay keeps the robot standing: `take` sends `stop_move` first;
`move` and the arm actions are refused with 409 on HTTP and dropped on UDP; and a `stop_move`
from anywhere releases the arm. Only one page holds the arms (the session id), and the AI-VL
backend releases them when that page's socket closes. Test: `pytest tests/test_joint_control.py`.

The fingers ride the same session (rule 10 of `joint_ctl_core.hpp`): a hand is taken only if it
answered at `take`, its targets start where its fingers are, writes are clamped and at most one
per hand every 50 ms, and on release each hand is sent back to where it was at `take`. The
one write is `src/brainco_command.hpp` (finger positions and speeds, registers 1022-1033 only);
the read-only bridge does not include it, and `tests/test_brainco_modbus.py` fails if it ever
does. The hand's own protection current stays as BrainCo set it.

### Gestures (G1)

`POST /cmd {"verb": "gesture_<name>"}` plays one of the recorded Unitree arm actions in
`gestures/` (hug, clap, high_wave, left_kiss, ballerina, present, present_right, x_ray, reject,
shake_hand) with the robot **standing in Walk**. Why (2026-12-02): the app's own `action_*` only
play in Run, and in Run the G1 lowers its knees for the gesture and, half the time, tips backward
straightening up afterwards (left kiss: 3 of 6 needed a rescue step); in Walk it never tipped. So
`tools/extract_gesture.py` recorded each action's arm path (50 Hz, frame 0 = the rest pose before
it) and the relay replays it through `rt/arm_sdk`, PC1 keeping the legs.

Each gesture is a joint-control session of its own (`GesturePlayer` in `relay_server.py`): the
relay spawns `g1_joint_sender` with `JOINT_CTL_PROFILE=gesture` — the recording's speed (6 rad/s,
45 rad/s² by default, capped at 6 and 60; the fastest recording, high_wave, needs 5.45 rad/s and
~44 rad/s² over 100 ms at full speed), its own stall share, a 0.3 s weight ramp in and 1 s out, and **no hands** —
waits for the weight to be in, moves from the measured pose to the first frame at 1 rad/s (at
least 0.3 s), feeds the frames at the recording's 50 Hz time-scaled by `GESTURE_SPEED`, and
releases. It does not play the recording whole: each one opens with Unitree's arms going from
Run's rest pose (elbows 47°) to where the action starts (near Walk's rest, 56°) and closes with
the way back, and played from Walk that was a visible wiggle (2026-12-03). `gesture_span` starts
at the frame of that opening stretch nearest the arm's measured pose and ends at the closing
stretch's frame nearest it.

**Held poses.** Six of Unitree's actions go to a pose and keep it (hug, present, present_right,
x_ray, reject, shake_hand; measured 2026-12-02/03: Unitree holds ~19 s, then goes back to rest by
itself). Their files carry `hold_at`, the frame where the pose is reached (the extractor cuts the
held stretch out, `split_hold`). The relay stops there and **holds until the same gesture is
pressed again** — `/cmd gesture_<name>` while it holds answers `ok gesture <name>: back to rest`
— or a stop arrives; either plays the way back to rest and only then releases the arms. Any other
gesture meanwhile is a 409 ("press it again to end it"). A forgotten hold ends by itself after
`GESTURE_HOLD_MAX_S` (600 s). The state reads `holding` in `/health`.

**Walking during a gesture** (2026-12-03). The robot may walk while a gesture plays or holds:
`move` (HTTP and UDP) goes through while the arms are a gesture's (`JointControl.gesture_held`),
and a gesture's take does not stop the robot. A plain stop — the drive pad's on letting go of the
stick, any UDP stop — only stops the walking; **`stop_move` with `{"arms": true}`** (the app's
e-stop) also ends the gesture (a held one plays its way back first). The Joints page and planners
keep the old rule: the robot stands while they hold an arm, and any stop hands it back.

**Taking over a held pose from the Joints page** (2026-12-03). While a gesture HOLDS its pose,
the page's `take` adopts the gesture's own session instead of a 409 (`{"adopted": name}` in the
answer): no new sender, the arms stay where they are, and the sender switches to the page's
limits and takes the hands where their fingers are (stdin `profile default`; the gesture's sender
opens the hand ports for this, but its own profile takes no hand). The page then moves anything,
the robot may walk. To finish: **`{"op": "return"}`** hands the arms back — the sender goes back
to the gesture's limits (`profile gesture`, the hands stay taken, holding what they hold), the
arms go to the held pose at 1 rad/s and the gesture holds again until its button; the page's
control ends (`state: off`). **`release`** instead lets go of everything (the gesture ends,
result `released`). The e-stop ends it either way.
Every other rule of `joint_ctl_core.hpp` holds (Walk only, dead-man, temperature, stall). The
Joints page's own profile is untouched.

`/cmd` answers once the sender has answered `take` (at most 2.5 s), never after the motion:
`{ok, reply, gesture, duration, speed, state}`; refused in Run it is a 409 with the sender's
reason. **409 also** while the arms are held (the Joints page, a planner, a gesture handing them
back), while a walk to a point runs, or while another gesture plays; and while a gesture plays,
`move`, the arm actions and `take` are refused as for the Joints page. **`stop_move` (HTTP or
UDP) cancels it and releases the arms**; so does the relay shutting down. `GET /health` lists the
`gesture_*` verbs with the others and reports `gestures: {available, speed, max_vel, current:
{name, state: starting | moving | holding | releasing | done, t, duration, lead_s, result: success |
uncertain | failure | cancelled | refused, reason}}`. The files are checked at start-up (joints
in `ARM_SDK_JOINTS` order, finite, within ±π, at most 600 frames, and within 60 s and
`GESTURE_MAX_VEL` at `GESTURE_SPEED`); a bad one is skipped with a log line. The verbs are the
relay's own, not `g1_command_sender`'s. Test: `pytest tests/test_gestures.py`.

Allowed verbs: `move`, `stop_move`, `stand_up`, `stand_down`, `damp`, `balance_stand`,
`recovery_stand`, `sit`, `rise_sit`, `hello`, `stretch`, `scrape`, `heart`, `pose_on`,
`pose_off`, `keepalive` (Go2; the G1's narrower set is in `g1_command_sender.cpp`).

## Who calls this

The AI-VL robot executor (`unitree_ros2/robot_executor/`), when a robot's transport is set
to `relay` instead of `dds`. That mode is what works once the robot is itinerant and no
longer shares a subnet with the server.
