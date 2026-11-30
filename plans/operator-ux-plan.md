# Operator UX plan (step 3.2) — PLAN ONLY, nothing implemented

## Facts checked in the current tree
- Follow on/off already exists: `/motion_arbiter/enable` (std_srvs/SetBool). The runner calls it; there is no operator-facing control.
- Target selection is automatic: `TargetIdentityManager` takes the first candidate with a clean crop (`initial_selection`). The only operator hook is `/yolo/reset_target` (Trigger), which clears identity so the next observation is taken.
- **RC takeover is not active in Offboard.** PX4 `COM_RC_OVERRIDE` default is 1 (bit0 = auto modes only); bit1 (value 2) is needed for Offboard. The project flies in Offboard, so with defaults a stick move does not switch to Position mode. The runner asserts only `NAV_DLL_ACT=2` and `COM_RCL_EXCEPT=0`.

## Proposed slices (each needs your OK; order = risk, lowest first)
1. **Follow toggle CLI/UI** (low risk): small script `ros2 run`-style wrapper around `/motion_arbiter/enable` plus status echo from `/motion_arbiter/status`. No flight-logic change.
2. **Target choice** (medium): new service `/yolo/select_target` (track id or image click x,y -> nearest bbox) that enrolls that person instead of the first candidate; keep `reset_target` and the "never select a new identity after loss" rule. Needs tests for TargetIdentityManager and a runtime run with wrong-actor counts (S4-style).
3. **RC override** (high risk, flight safety): set `COM_RC_OVERRIDE=3` in the runner's asserted stock params; verify in SITL by injecting MAVLink `MANUAL_CONTROL` stick input during a follow run and checking nav_state leaves Offboard within a bounded time, and that `altitude_control`/the arbiter stop commanding afterwards. Real-hardware behaviour (RC receiver, failsafe) cannot be verified in simulation.

## Verification evidence required
Unit tests for 1-2; for 3 a runtime run with timestamps of stick injection, nav_state change and arbiter disable (AGENTS.md: runtime evidence, review before accept).
