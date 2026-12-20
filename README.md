# viam-realman

A [Viam](https://viam.com) module for RealMan arms, driven over the controller's JSON protocol on
TCP port 8080. Written for and tested against our RealMan **RM65-6FI** on controller **V1.4.6**.

| Model | API | Arm |
|---|---|---|
| `b2a:realman:rm65` | `rdk:component:arm` | RM65-6F / RM65-6FI (six axes, force/torque wrist) |

Structured like Viam's [UFACTORY xArm module](https://github.com/viam-modules/viam-ufactory-xarm).
The protocol handling is ported from the b2a stack's RealMan adapter
(`b2atoms/robots`, `src/b2a_robots/adapters/realman.py`), which has run this arm.

## Configure your RM65

```json
{
  "name": "rm65",
  "api": "rdk:component:arm",
  "model": "b2a:realman:rm65",
  "attributes": {
    "host": "192.168.1.18",
    "speed_degs_per_sec": 20,
    "max_speed_degs_per_sec": 30
  }
}
```

Add a motion service (`rdk:service:motion`, model `rdk:builtin:builtin`) to use `MoveToPosition`.

| Name | Type | Inclusion | Default | Description |
|---|---|---|---|---|
| `host` | string | **Required** | | The controller's wired IP address (factory default `192.168.1.18`). |
| `port` | int | Optional | `8080` | The controller's JSON port. |
| `speed_degs_per_sec` | float | Optional | `20` | Working joint speed. Change it at runtime with `set_speed`. |
| `max_speed_degs_per_sec` | float | Optional | `30`, or `speed_degs_per_sec` if higher | Ceiling for every speed: the config, `set_speed` and a move's `MoveOptions`. At most 225. |
| `move_timeout_secs` | float | Optional | `30` | Longest one joint move may take. Past it the arm is stopped and the move fails. |
| `reply_timeout_secs` | float | Optional | `1` | How long to wait for the controller to answer a query. |
| `motion` | string | Optional | `builtin` | The motion service `MoveToPosition` plans with. |

## How it moves

- **Joint moves.** Each waypoint becomes one controller `movej`. The module waits for the
  controller to report the trajectory finished before it sends the next. The controller plans each
  segment itself, so the arm comes to rest briefly at every waypoint. Streamed trajectories
  (`MoveThroughJointPositionsStreamed`) are not supported. Any reply carrying `receive_state` counts
  as the `movej` ack. If none arrives within `reply_timeout_secs` (firmware V1.4.6 has been seen not
  to ack in a recognised shape), the module logs a warning and keeps waiting for the trajectory end
  up to `move_timeout_secs`, rather than failing or stopping the arm. A `receive_state: false` still
  fails the move.
- **Speed.** `movej` takes `v`, a percentage of each joint's top speed. The controller reports
  those top speeds (`get_joint_max_speed`: on our arm 180 deg/s for J1–J2 and 225 deg/s for J3–J6).
  The module takes the percentage against the fastest joint and rounds down, so no joint goes faster
  than the configured speed. At 20 deg/s that is `v` = 8. The smallest `v` is 1, which is 2.25 deg/s.
  `get_speed` shows the value in use.
- **Joint limits.** These come from the kinematics file (`realman/rm65.urdf`): RealMan's own RM65-6F
  URDF, ±178, ±130, ±135, ±178, ±128 and ±360 deg, which match what the controller reports. A
  waypoint outside the limits is rejected before anything moves.
- **Fault gate.** Before every waypoint the module reads `arm_err` and `sys_err`
  (`get_current_arm_state`) and each joint's error flag and brake (`get_joint_err_flag`). If any of
  them is set, it refuses the move and sends nothing. Clear the fault on the pendant or with
  `clear_error`, and check the e-stop.
- **Stop.** `Stop` cancels the running move and sends `set_arm_slow_stop`, which decelerates along
  the trajectory and holds. If the controller does not acknowledge it, the module sends `set_arm_stop`,
  a quick stop. A failed, timed-out or cancelled move also ends in a stop. Neither stop commands a
  position. This is a soft stop: **the e-stop is the real one**.
- **Connection.** One TCP connection. Queries, such as joint positions, are answered while a move
  runs. If the connection drops, queries and stops are retried once on a new connection. A `movej`
  is never resent.
- **`EndPosition`** is forward kinematics on the URDF. The controller's own pose is available with
  `get_state`. **`MoveToPosition`** plans with the motion service, which then sends joint waypoints.
- **On close** the module stops a running move and closes the socket. Nothing is parked: the RM65
  holds its position on its brakes.

## DoCommand

Several keys may be combined in one call.

```json
{"set_speed": 15}        // deg/s, clamped to max_speed_degs_per_sec; returns the value set
{"get_speed": true}      // working speed, ceiling, the movej v in use, fastest joint's top speed
{"get_state": true}      // controller arm_state: joint (0.001 deg), pose, arm_err, sys_err
{"get_errors": true}     // per-joint err_flag and brake_state
{"clear_error": true}    // clear_system_err
{"get_versions": true}   // get_arm_software_info
```

## Networking

The arm's Ethernet port has a fixed address (`192.168.1.18`). Connect it to a wired port of the
machine that runs viam-server, and give that port an address on the same subnet. On our host:

```bash
sudo ip link set enp1s0 up && sudo ip addr add 192.168.1.10/24 dev enp1s0
ping -c2 192.168.1.18
```

Keep the arm off shared networks. The JSON port and the web pendant have no real authentication,
so anyone who can reach them can drive the arm.

Only one program may drive the arm at a time. On the b2a bench, stop `b2a serve nyc-rm65` before
starting this module.

## Build and test

```bash
make test      # go test -race; a fake RM65 controller runs on localhost
make module    # bin/module.tar.gz
```

To release, push a tag (`git tag v0.1.0 && git push --tags`). `.github/workflows/deploy.yml` builds
every platform in `meta.json` in Viam's cloud and uploads it. It needs the repo secrets
`VIAM_API_KEY_ID` and `VIAM_API_KEY`.

## Not yet verified on the arm

The tests run against a fake controller. On the bench, with someone at the e-stop, check:

1. The speed mapping: at 20 deg/s (v = 8, so J1 runs at about 14 deg/s), a 10 deg move on J1 should take about 0.7 s or more.
2. Joint positions answer while a `movej` runs.
3. `set_arm_slow_stop` is acknowledged, and a stop during a move halts it.
4. `EndPosition` agrees with `get_state`'s pose. The URDF matched the controller within 2 mm on
   2026-11-25.

Collision geometry is approximate: capsules and boxes sized from RealMan's meshes. There are no 3D
models yet.
