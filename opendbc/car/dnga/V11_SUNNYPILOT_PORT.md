# DNGA V11 sunnypilot G8 port

Source policy: `jefranc15/dragonpilot:v11.0`.

This branch ports the DNGA vehicle policy to the current sunnypilot/opendbc
layout. Panda and its safety firmware are intentionally not changed.

Compatibility work:
- current opendbc CarController/CarState structs and CAN tuple ordering;
- V11 motion evidence reconstructed inside the DNGA port from current
  longitudinalPlan, longitudinalPlanSP, radarState, modelV2 and controlsState;
- sunnypilot `sccVision` maps to V11 turn context, while map/SLA maps to limit;
- PID terms are admitted only when they reference the same plan and p+i+f
  reproduces the exact actuator request;
- V11 raw speed/brake/gas freshness checks and stock observer diagnostics remain;
- current DNGA safety model, steering API, platform definitions and panda remain.

## Following distance

CarState emits gap button edges. Sunnypilot handles short and long presses and
restores the saved personality. Each controller update reads `hudControl.leadDistanceBars`
once. One, two and three bars select Aggressive, Standard and Relaxed respectively.
Unset or unsupported values use Standard for that update. The same selection feeds
the 0x273 display and the existing low-speed profile. The moving acceleration cap
remains independent of the selection. The display updates only when a command is generated.

Development port: validate on-device, bench, and controlled course before normal road use.
