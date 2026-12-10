# Module viam-fairino

Viam `arm` component module for Fairino collaborative robots. Three robot
models are supported: the standard **FR5**, the long-reach **FR5-WML**, and
the **FR20** (see "Supported robot models" below).

The module connects to the controller's status port (TCP 8083, fixed) for
feedback and the command port (TCP 8080, fixed) for motion, and has a real
kinematic model (`Kinematics`/`Geometries`/`Get3DModels`, including 3D-scene
rendering in the Viam app). **The kinematic model's link lengths are
CAD-corrected but its meshes and mass/inertia are still known-inaccurate
placeholders**, pending the correct source files for this exact arm variant
(FR5-WML).

## Cartesian motion (`MoveToPosition`) requires a `"frame"` config block

`MoveToPosition` delegates to a `motion.Service` (the robot's default
`"builtin"` one, unless the `motion` config attribute names another) rather
than planning IK inside this module — see that method's doc comment in
`module.go` for why (short version: keeps the `libnlopt`/cgo dependency that
motion planning needs out of this module's own binary; it lives in
viam-server's own `builtin` motion service instead, which Viam ships
pre-built with that already resolved).

**This means the arm's component entry in the robot's JSON config must
include a `"frame"` block**, at minimum a `parent`:

```json
{
  "name": "fairino",
  "api": "rdk:component:arm",
  "model": "viam-soleng:viam-fairino:fairino",
  "attributes": { "host": "192.168.58.2" },
  "frame": { "parent": "world" }
}
```

Without it, this component is never added to the robot's frame system, and
`MoveToPosition` fails with `component named <name> not found in robot frame
system`. This is a robot-config change, not something the module supplies on
its own — `MoveToJointPositions`/`MoveThroughJointPositions`/`GoToInputs`
don't need it, only `MoveToPosition`.

## Tool frame (`tool_num`)

`GetForwardKin` — which the module uses to compute `MoveJ`'s required
`desc_pos` field from a joint target (see `moveJParams.Pose`'s doc comment)
— takes no tool-number argument of its own: it always returns the pose in
whatever tool coordinate frame is **currently active on the controller**,
regardless of what any individual command says. If `tool_num` were a fixed
config value and someone switched the controller's active tool from the
pendant or WebApp (teaching a new tool, jogging in a different frame, etc.),
every subsequent `MoveJ` would send a `toolNum` field that no longer matches
the frame `GetForwardKin` actually used — the controller rejects this
(confirmed on hardware: errcode 14, "the instruction execution failed").

So, when `tool_num` is left unset, the module reads the controller's live
active tool from the status feed for every move instead of assuming a fixed
value, and self-corrects if it changes. Set `tool_num` explicitly only if
you need to pin a specific tool and are sure nothing else (pendant, WebApp,
another client) will change the controller's active tool out from under it.

## Waypoint blending (`blend_time_ms`)

By default, a multi-waypoint move (`MoveThroughJointPositions`, and
therefore `GoToInputs`/`MoveToPosition` too, since both delegate to it)
decelerates to a full stop at every waypoint before starting the next —
this can look jerky. Setting `blend_time_ms` (1-500) makes every waypoint
but the last blend into the next instead of stopping, using the
controller's own motion queue. The last waypoint always stops, so the overall call
still only returns once the arm is physically at rest at its final target.

**This applies uniformly, including to IK-planned trajectories.** There is
no separate code path for `GoToInputs`/`MoveToPosition` — if `blend_time_ms`
is set, it blends through those waypoints too. For a motion-service plan
that was computed to be collision-aware, blending can "cut the corner" at
an intermediate waypoint instead of passing through it exactly, which may
not preserve the clearances the plan was computed for. If that matters for
your workcell, leave `blend_time_ms` at 0 for motion-service-driven moves,
or otherwise account for the corner-cutting in how the plan's waypoints are
spaced.

## E-stop behavior

Fairino controllers ship with the e-stop on Category 0, which cuts arm power.
After the button is released, every command fails with errcode 31 ("disconnect
power and restart the control box") until the control box is power-cycled;
`ResetAllError` and `RobotEnable` don't clear it.

So by default the driver sets the e-stop to Category 1b (200 ms, 10 mm limits)
with Auto Enable each time the arm is configured. It sends
`SetEmergencyStopParam` (CMD_ID 840) and `SetEStopAutoEnable` (CMD_ID 1279),
undocumented commands taken from the WebApp's safety page. Releasing the button
then re-enables the arm, and it takes commands again with no power cycle or
module restart.

- Skipped with a warning if the arm is e-stopped while being configured: sent
  then, the controller stopped answering. Reconfigure the arm after release to
  apply it.
- A failure is a warning, not a failed configure, since older firmware may not
  have these commands.
- `estop_auto_recovery: false` sends only `SetEStopAutoEnable(0)` (Manual
  Enable) and leaves the category as is.
- To change it by hand: WebApp → Initial → Safety → Emergency stop.

## Models

This module provides the following model(s):

- `viam-soleng:viam-fairino:fairino` - Fairino arm (FR5, FR5-WML, or FR20, auto-selected or selected by the `model` attribute)
- `viam-soleng:viam-fairino:gripper` - Fairino-configured gripper (generic, percentage-based)

## Configuration

```json
{
  "host": "192.168.58.2",
  "model": "fr5-wml"
}
```

| Attribute | Type | Required | Description |
|---|---|---|---|
| `host` | string | no | Controller IP address. Defaults to `192.168.58.2` (the Fairino factory default). |
| `model` | string | no | Which robot's kinematics/meshes to load: `"fr5"` (standard FR5), `"fr5-wml"` (long-reach FR5-WML), or `"fr20"` (FR20). Defaults to auto-detection via the controller's `GetSoftwareVersion`, which requires the robot to be reachable at startup — see "Supported robot models" below. |
| `tool_num` | int | no | Tool coordinate frame, 0-14, used for `MoveJ`'s toolNum field. Defaults to whatever tool is **currently active on the controller** (read live from the status feed) rather than a fixed value — see "Tool frame" below for why. |
| `workpiece_num` | int | no | Workpiece coordinate frame, 0-14, used for `MoveJ`'s workPieceNum field. Default 0 (base workpiece). |
| `joint_speed_percent` | int | no | `MoveJ`'s speed field, 1-100. Default 20 (matches `fairino-python-sdk`'s own `MoveJ` default). |
| `use_urdf` | bool | no | Use the selected model's on-disk URDF (`arm/fr5.urdf`, `arm/fr5wml.urdf`, or `arm/fr20.urdf`) as the kinematics source instead of the default embedded JSON. Requires `VIAM_MODULE_ROOT` to be set (true for a normal deployment). JSON is the default because it's the only one the Viam app's joint-limit sliders currently parse correctly. |
| `mesh_decimation_ratios` | []float | no | Only used when `use_urdf` is true; per-collision-mesh decimation ratios (document order). |
| `motion` | string | no | Name of the `motion.Service` `MoveToPosition` delegates to. Defaults to this robot's `"builtin"` motion service if available (optional dependency); naming one explicitly makes it a hard dependency instead. See the Cartesian motion section above. |
| `blend_time_ms` | int | no | `MoveJ`'s non-blocking `blendT` field, 0-500. Default 0 (disabled): every waypoint decelerates to a full stop before the next, the original behavior. A nonzero value blends through every waypoint but the last in a multi-waypoint move (`MoveThroughJointPositions`, and therefore `GoToInputs`/`MoveToPosition` too, since both delegate to it) instead of stopping at each — see the blending caveat below. |
| `collision_level` | int | no | Collision detection level for all six joints, 1-10, where 1 is the most sensitive. Set with `SetAnticollision()` (manual §5.4.4) when the arm is configured, and saved on the controller, so removing the attribute keeps the last level. Unset leaves the controller's level alone. The arm fails to configure if the controller rejects the level. |
| `estop_auto_recovery` | bool | no | Unset or `true` sets the e-stop to Category 1b with Auto Enable when the arm is configured, so releasing it doesn't need a power cycle. `false` turns Auto Enable off and leaves the category alone. See [E-stop behavior](#e-stop-behavior). |

The controller's ports are fixed by firmware (status 8083, commands 8080) and
are not configurable. Both the arm and the gripper speak only these two
documented ports.

### Supported robot models

| `model` | Arm | Auto-detected when the controller's robotModel… | Kinematics/meshes |
|---|---|---|---|
| `fr5` | FR5 | contains `FR5` (e.g. `FR5-V1-002(V6.0)`) | vendor `fairino5_v6` URDF — `arm/fr5_SOURCES.md` |
| `fr5-wml` | FR5-WML | contains `FR5` and `WML` (e.g. `FRCustom(8)-V1-002(FR5-WML)`) | vendor FR5-WML URDF — `arm/fr5wml_SOURCES.md` |
| `fr20` | FR20 | has main model `FR20` (e.g. `FR20-V1-001(V6.0)`) | vendor `fairino20_v6` URDF plus its flange frame — `arm/fr20_SOURCES.md` |

Any other robotModel fails auto-detection with an error naming the reported
string; set `model` explicitly only if the arm really is one of the above.

### Gripper configuration

```json
{
  "host": "192.168.58.2"
}
```

| Attribute | Type | Required | Description |
|---|---|---|---|
| `host` | string | no | Controller IP. Defaults to `192.168.58.2`. |
| `configure` | bool | no | Push `SetGripperConfig` at startup from the `company`/`device`/`software_version`/`bus` fields. Default false — the gripper is normally configured once on the controller. |
| `company` / `device` / `software_version` / `bus` | int | no | Gripper identity codes, used only when `configure` is true. Read the current values with `DoCommand {"command": "gripper_config"}`. |
| `activate` | bool | no | Call `ActGripper` at startup. Default true. |
| `activate_wait_ms` | int | no | Wait after activation for its homing motion to finish before a move is accepted. Default 3000. |
| `speed_percent` / `force_percent` | int | no | `MoveGripper` speed/torque, 0-100. Default 50 each. |
| `max_time_ms` | int | no | `MoveGripper` timeout. Default 30000. |
| `open_position` / `grab_position` | int | no | Positions used by `Open()`/`Grab()`, 0-100, and the 1.0/0.0 ends of `SetPercentOpen`. Defaults 100 and 0. Must differ. |
| `stroke_mm` | float | no | Total finger travel, used to size the kinematic model. Default 145 (AG-105-145). |

### Gripper bring-up on the controller

The module cannot enable a gripper by itself — `SetGripperConfig` only records
the vendor selection, it does not bring up the end-tool bus. Before any gripper
command works, once per controller:

1. WebApp → Peripherals → Gripper: select the vendor (for a DH Robotics gripper
   choose **`dahuan`**; the dropdown order is robotiq, hitbot, tianji, dahuan,
   zhixing, jodell, mt, rm).
2. Enable the end-tool RS-485 peripheral protocol and **Activate**. A healthy DH
   gripper performs a visible full open/close self-calibration when it
   activates.
3. If it reports "please reset the activated gripper" and software resets
   (`ActGripper 0/1`, i.e. `DoCommand {"command": "activate"}`) don't clear it,
   **power-cycle the gripper** — that latched fault needs a physical cycle.

Until this is done, moves fail with controller errcode 73 ("gripper movement
error"). The module retries once with a reset+activate before surfacing it.

Diagnose with the bring-up CLI, which needs no running viam-server:

```
go run ./cmd/fairino-test -host <ip> gripper diag
go run ./cmd/fairino-test -host <ip> gripper activate
go run ./cmd/fairino-test -host <ip> gripper open|close|move <0-100>
```

## Supported methods

| Method | Status |
|---|---|
| `JointPositions` / `CurrentInputs` | ✅ live from the 8083 status stream |
| `IsMoving` | true while a move or `Stop` is in progress, otherwise from `robot_motion_done` (may not register pendant/drag motion yet) |
| `Status` | ✅ connection health + decoded controller state |
| `DoCommand` | ✅ `{"command": "status"}`, `"enter_drag_mode"`, `"exit_drag_mode"`, `"rotate_around_edge"` (see below) |
| `MoveToJointPositions` | ✅ single blocking `MoveJ` |
| `MoveThroughJointPositions` | ✅ loops `MoveToJointPositions`' underlying mechanics per waypoint; blends through intermediate waypoints when `blend_time_ms` is set (see below) |
| `MoveToPosition` | ✅ via a `motion.Service` (see the "frame" config requirement above) — IK-solved, self-collision-checked joint trajectory, never a direct Cartesian command to the controller |
| `GoToInputs` | ✅ delegates to `MoveThroughJointPositions` (this is what the motion service's plan executor actually calls) |
| `Kinematics` / `Geometries` / `Get3DModels` | ✅ real kinematic model (see the mesh/mass-inertia accuracy caveat above) |
| `EndPosition` | ✅ via forward kinematics — see its doc comment for a still-open design question (device-reported pose vs. FK) |
| `Stop` | sends `STOP` and returns once the joints stop moving |
| `MoveThroughJointPositionsStreamed` | not implemented (returns gRPC `Unimplemented`) |
| `Properties` | Cartesian commands (via `MoveToPosition`'s motion service) and manual mode supported |
| `SetManualMode` / `ManualMode` | the controller's drag-teach (free-drive) mode (see below) |

If the status connection drops, the implemented methods return the connection
error rather than stale data, and `Status` reports the resource unhealthy. The
reader reconnects automatically with backoff.

## Manual mode

`SetManualMode` switches the controller's drag-teach (free-drive) mode with
`DragTeachSwitch` (CMD_ID 333), the undocumented command the WebApp's drag toggle
sends. The manual's `SetDragMode3Param` needs joint-torque-sensor calibration and
never enters drag mode.

- Entering is refused while a move is running or the arm is moving. Re-entering
  while already in drag mode is allowed, e.g. to restart the time limit.
- With `enabledFor` > 0 the arm leaves drag mode after that long, or when the
  resource closes, whichever comes first.
- `ManualMode` reads the controller's robot mode, so it also sees drag mode
  entered from the WebApp.

Drag mode holds the arm against gravity using the payload configured on the
controller; if that doesn't match what's on the flange, the arm drifts.

## DoCommand

`{"command": "status"}` returns the full decoded status frame — program
state/name/lines, robot mode, fault code (human-readable), joint
positions/torques, device-reported TCP pose, digital IO, force/torque sensor
data, e-stop, motion-done, and frame diagnostics (`payload_len`,
`frame_count`). Useful for bring-up and debugging.

`{"command": "enter_drag_mode"}` / `{"command": "exit_drag_mode"}` do the same as
`SetManualMode(true)` / `SetManualMode(false)`
with no time limit.

`{"command": "rotate_around_edge", "degrees": <float>, "axis": "x"|"y"|"z" (optional, default "x"), "speed": <float, optional, default 100>}`
rotates the TCP in place around the origin of the currently-active tool
coordinate frame (see "Tool frame" above) via a `MoveL` whose target pose
matches the arm's current pose, offset only by a tool-frame rotation
(manual §2.3, `offset_flag=2`) — so the tool's TCP origin stays fixed while
the arm reorients around it. `axis` selects which of the tool frame's own
rotational axes `degrees` is applied around.

**This requires the active tool frame to actually be calibrated to a real
pivot point** (e.g. a contact edge taught in the Fairino app) — rotating
around an uncalibrated (all-zero) tool frame is a no-op pivot point and just
spins the arm around its flange. The call warns (but doesn't fail) if the
resolved tool's calibration reads back as all zero.

Returns `{"axis": ..., "tcp_pose_before": [...], "tcp_pose_after": [...]}`
(both from the status feed's `tl_cur_pos`) so a near-zero position delta
between them can confirm the pivot point actually held still.

**This call blocks for the whole physical rotation**, not just an ack: this
controller's `MoveL` doesn't return its response frame until the motion
segment itself completes (unlike `MoveJ`, whose ack just means "queued").
Because the command port connection is shared with the gripper (see
"Gripper methods" below), a `rotate_around_edge` call holds that shared
connection for the whole rotation, so gripper moves queue behind it.

## Gripper methods

| Method | Status |
|---|---|
| `Open` / `Grab` | ✅ `MoveGripper` to the configured open/grab position; blocks until the status feed shows the fingers stopped |
| `SetPercentOpen` | ✅ maps 0.0-1.0 linearly onto `grab_position`-`open_position` (default 0-100); blocks like `Open`/`Grab` and ends without error when the fingers stall on an object |
| `PercentOpen` | ✅ live position from the status feed on the same scale, clamped to 0.0-1.0 |
| `Properties` | ✅ `percent_open_supported: true` |
| `IsHoldingSomething` | ✅ from the status feed's `gripper_motion_done` (DH encoding: 2 = clamped, 3 = clamped then dropped) |
| `CurrentInputs` / `Kinematics` / `Geometries` | ✅ fingers render at the live gripper position |
| `GoToInputs` | ✅ maps finger travel back to a percentage |
| `IsMoving` | ✅ true while a gripper move is in flight or the status feed reports the fingers moving |
| `Stop` | ⚠️ cancels the in-flight call; the controller has no gripper-stop command, so the fingers finish their move |
| `DoCommand` | ✅ `gripper_config`, `status`, `activate`, `deactivate`, `set_config`, `move` (deprecated), `diag` |

A new move (`Open`, `Grab`, `SetPercentOpen`, `GoToInputs` or `move`) cancels the
wait of the one in flight and sends its own target, so streaming `SetPercentOpen`
is latest-wins. `MoveGripper` is sent non-blocking, so the command connection
shared with the arm is held only for its ack, not for the motion.

A move is not sent until the controller has finished the previous one, because
the controller queues a move sent mid-motion and holds the shared connection
until the earlier move ends. Streamed `SetPercentOpen` calls therefore collapse
to the newest target, and roughly one retarget per move duration is the
practical ceiling.

`{"command": "move", "position": <0-100>}` is deprecated and will be removed in a
future release. It still works, runs through the same move as `SetPercentOpen`,
and logs a warning the first time it is used. Every response also carries a
`deprecated` field with the same message. Use `SetPercentOpen` and
`GetPercentOpen` instead.

Gripper *commands* go to port 8080 (manual chapter 7.1: `SetGripperConfig`,
`GetGripperConfig`, `ActGripper`, `MoveGripper`); gripper *state* comes from the
8083 status feed (Table 2-2 rows 41 and 56-63), which is where the controller
publishes position, activation, fault, and motion-done. There is deliberately no
gripper readback over the command port — it doesn't document any.

## Notes

- The controller broadcasts status every 100 ms by default; the period is
  configurable to 8–100 ms on the teach pendant under System → Maintenance
  ("Sampling period of robot state", port 8083).
- A bring-up harness lives at `cmd/cli`: `go run ./cmd/cli [host]` prints the
  decoded status once per second without needing viam-server.
