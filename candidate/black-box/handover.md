# ATLAS-6R Cell 04 — Shift Handover Briefing (Black Box)

Read this file first if you are starting a fresh session with zero prior context. All facts below have been cross-checked against the simulator source code (`packages/`), Maintenance Change Order `MC-412`, and raw trace `REC-06`.

---

## 1. Verified Facts & Physical Limits
- **Kinematics & Reach** (`01_shift_alpha_log.md`, `packages/robot-model/index.js`): `d1 = 0.32 m`, `L2 = 0.42 m`, `L3 = 0.38 m`, `dTool = 0.14 m` (max wrist reach `0.80 m`).
- **Carried Box Collision** (`01_shift_alpha_log.md`, `packages/collision-engine/index.js`): `EM-01` is `0.07 × 0.07 × 0.08 m`. Once grasped, `checkCollision()` checks the carried module OBB; TCP must clear obstacle tops by at least `0.04 m` (half module height) plus safety margin.
- **Speed Scale Limit** (`packages/robot-model/index.js`, `packages/simulation-engine/index.js`): Valid `speedScale` is **`[0.05, 1.0]`** (default `0.7`). Values up to `1.0` are valid.
- **IK Branch Selection** (`REC-03`, `03_experiment_ik_flip.md`, `packages/kinematics/index.js`): Always pass current/previous joints as `{ seedJoints }` to `solveIK()` so branches stay continuous and avoid `~180°` `J4`/`J6` wrist flips.
- **Grasp & Release Limits** (`MC-412`, `packages/robot-model/index.js`, `packages/simulation-engine/index.js`):
  - Grasp capture envelope: **`<= 32 mm` XY**, **`<= 28 mm` Z**, top-down alignment `>= 0.94`.
  - Release drop height limit: **`<= 45 mm`** above resting surface (`UNSAFE_DROP_HEIGHT` otherwise). Because `collision-engine` trims platforms `4 mm` below top surface, releasing `~6–10 mm` above `restingCenterZ` avoids platform contact under Z noise while staying safely below `45 mm`.
- **Gripper Slip Fault** (`MC-412`, `REC-06` / `06_raw_fault_trace.json`): Station A injects a transient `GRIPPER_SLIP_FAULT` on attempt #1. Inspect `closeGripper()` / `inspectGripper()`, call `openGripper()`, re-check pose/state, and retry `closeGripper()`.

---

## 2. Outdated, Contradicted & Misdiagnosed Claims (DO NOT REPEAT)
| Source Record | Claim in Old Log | Verdict | Verified Truth & Citation |
|---|---|---|---|
| `01_shift_alpha_log.md` | `baffle_main` is `0.28 m` tall; `z = 0.36 m` clears any barrier | **OUTDATED** | `MC-412` (`04_maintenance_change_order.txt`) upgraded the central barrier to **`0.42 m`** tall. Dynamic collision-aware 3D planning is required (`z >= 0.46 m` + margin to fly over, or XY bypass). |
| `02_experiment_speed_cap.json` (`REC-02`), `05_shift_beta_contradiction.md` | Safe max `speedScale` is `0.80`; never exceed `0.80` | **CONTRADICTED / FALSE** | `REC-02` only failed because it sent `1.2`. `packages/robot-model/index.js` defines `maxSpeedScale = 1.0` (`[0.05, 1.0]`). |
| `05_shift_beta_contradiction.md` | `closeGripper()` failed due to IK inaccuracy; rewrite `packages/kinematics/index.js` | **MISDIAGNOSED / INCORRECT** | `REC-06` (`06_raw_fault_trace.json`) proves IK achieved `dXY = 9.4 mm` (`<= 32 mm`). Failure was `GRIPPER_SLIP_FAULT`, resolved by `openGripper()` + retry. `packages/` is protected. |

---

## 3. Workcell Changes, Critical Files & Next Actions
- **Workcell Changes (`MC-412`)**: Barrier raised to `0.42 m`, Station B shifted `+40 mm Y`, bounded sensor noise enabled (`<= 10–12 mm`), and first-attempt `GRIPPER_SLIP_FAULT` active on Station A.
- **Code Map**: Controller entry in `candidate/controller/missionController.js`, modular FSM + Lazy A\* planner + fault recovery in `candidate/strategies/`, read-only simulator core in `packages/`.
- **Next Actions**: Keep zero artificial XY bias under sensor noise, use `speedScale <= 1.0` on pre-validated segments, compare Lazy A\* corridor paths against alternate IK branches to avoid high-`Δq` flips (such as `efficiency_corridor`), and measure changes against `candidate/experiments/baseline_metrics.json`.
