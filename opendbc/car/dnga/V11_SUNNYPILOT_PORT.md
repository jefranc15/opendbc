# DNGA V11 sunnypilot G8 port

This port uses the vehicle policy from `jefranc15/dragonpilot:v11.0`.
Use the matching G8 branch and pinned opendbc together. Rebuild cereal and
dependent binaries after updating the schemas. Old carControl recordings
lack the DNGA context. They must go through the updated planner and controls
before replay can exercise longitudinal output.

## CAN observations and output

The most recent CAN reception frame and each packet's logMonoTime determine
feedback age. The controller still schedules steering every second update
and ACC every fifth update. Torque history advances on steering slots only.
CarOutput holds the last packed steering value in openpilot's sign convention.
DNGA encodes the opposite sign in STEER_CMD. The output speed reflects the
packed target. Acceleration is an estimate from the encoded brake index or
the permitted drive request. These fields cannot establish transmission,
ECU acceptance or measured acceleration.

## Planning and Experimental Mode

The planner saves its MPC obstacle and associated radar observation before
blending. Smart Cruise supplies an independent speed restriction. Controls
attaches that context, the plan and PID terms to the matching carControl.
The controller rejects absent, stale, malformed and mismatched snapshots.

When Experimental Mode selects E2E, the MPC trajectory and existing DNGA
braking policy still govern hydraulic entry. A stop or throttle veto blocks
positive drive. A model-only stop request cannot initiate braking on its own.
Do not rely on this revision for autonomous stops at traffic lights.

## Following distance

CarState emits gap button edges. Sunnypilot handles short and long presses and
restores the saved personality. Each controller update reads `hudControl.leadDistanceBars`
once. One, two and three bars select Aggressive, Standard and Relaxed respectively.
Unset or unsupported values use Standard for that update. The same selection feeds
the 0x273 display and the existing low-speed profile. The moving acceleration cap
remains independent of the selection. The display updates only when a command is generated.

## Validation status

This is a development branch with actual CAN output paths. The Panda revision
and safety hooks are unchanged. Hardware validation and the existing lateral
jerk and safety coverage failures remain open.
