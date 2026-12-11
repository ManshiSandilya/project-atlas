/**
 * Bounded Fault Recovery Manager for ATLAS-6R.
 *
 * Handles transient `GRIPPER_SLIP_FAULT`, `OBJECT_NOT_IN_RANGE`, and
 * `GRASP_ALIGNMENT_ERROR` with deterministic bounded retries:
 *   1. Open gripper cleanly.
 *   2. Re-read fresh object pose and robot telemetry.
 *   3. Re-align TCP to fresh grasp pose if needed.
 *   4. Retry grasp and verify via `inspectGripper()`.
 *
 * Pure ES module (no Node.js fs/path or DOM dependencies).
 */

import { refreshRobotTelemetry, refreshTargetObjectPose } from './perception.js';
import { planShortVerticalMove, planCollisionFreePath } from './motionPlanner.js';
import { executeValidatedTrajectory } from './motionExecutor.js';
import { attemptAndVerifyGrasp } from './graspController.js';

/**
 * Recover from a failed grasp attempt (such as `GRIPPER_SLIP_FAULT`) up to `maxRetries` times.
 */
export function recoverGraspFault(
  tools,
  world,
  initialFailure,
  { maxRetries = 3, speedScale = 0.55 } = {}
) {
  const targetId = world.targetObjectId;
  const recoveryEvents = [];
  let lastError = initialFailure;

  for (let attempt = 1; attempt <= maxRetries; attempt++) {
    // 1. Ensure gripper jaws are opened before retrying
    const openRes = tools.openGripper();
    if (!openRes?.ok) {
      return {
        ok: false,
        code: openRes?.code || 'RECOVERY_OPEN_FAILED',
        message: `Failed to open gripper during recovery attempt #${attempt}: ${openRes?.message}`,
        recoveryEvents,
      };
    }

    // 2. Reassess live object and robot state
    refreshRobotTelemetry(tools, world);
    const freshObjRes = refreshTargetObjectPose(tools, world, targetId);
    if (!freshObjRes.ok) {
      return {
        ok: false,
        code: freshObjRes.code,
        message: freshObjRes.message,
        recoveryEvents,
      };
    }

    const obj = freshObjRes.data;
    const tcpPos = world.robot.tcpPose?.position;
    const distFromObj = tcpPos
      ? Math.hypot(
          tcpPos[0] - obj.position[0],
          tcpPos[1] - obj.position[1],
          tcpPos[2] - obj.position[2]
        )
      : Infinity;

    // 3. Realign TCP if offset > 2 mm or previous failure was alignment/range related
    const needsRealign =
      distFromObj > 0.002 ||
      lastError?.code === 'OBJECT_NOT_IN_RANGE' ||
      lastError?.code === 'GRASP_ALIGNMENT_ERROR';

    if (needsRealign) {
      const targetYaw = obj.yaw || 0;
      const graspPose = tools.createTopDownPose(obj.position, targetYaw);
      let plan = planShortVerticalMove(tools, world.robot.joints, obj.position, targetYaw, {
        safetyMargin: 0,
      });
      if (!plan.ok) {
        plan = planCollisionFreePath(tools, world, world.robot.joints, graspPose, { speedScale });
      }
      if (!plan.ok) {
        return {
          ok: false,
          code: plan.code,
          message: `Recovery realignment planning failed on attempt #${attempt}: ${plan.message}`,
          recoveryEvents,
        };
      }
      const exec = executeValidatedTrajectory(tools, world, plan.waypoints, {
        speedScale,
        stepLabel: `grasp-realign-${attempt}`,
      });
      if (!exec.ok) {
        return {
          ok: false,
          code: exec.code,
          message: `Recovery realignment execution failed on attempt #${attempt}: ${exec.message}`,
          recoveryEvents,
        };
      }
      world.pickContext.pickYaw = targetYaw;
      world.pickContext.observedGraspPos = [...obj.position];
    }

    // 4. Retry grasp and verify
    const retryRes = attemptAndVerifyGrasp(tools, world, targetId);
    recoveryEvents.push({
      attempt,
      previousCode: lastError?.code || 'UNKNOWN',
      realigned: needsRealign,
      resultCode: retryRes.code,
      ok: retryRes.ok,
    });

    if (retryRes.ok) {
      return {
        ok: true,
        code: 'OK',
        data: retryRes,
        recoveryEvents,
      };
    }

    lastError = retryRes;
  }

  return {
    ok: false,
    code: lastError?.code || 'RECOVERY_EXHAUSTED',
    message: `Grasp recovery failed after ${maxRetries} bounded retries (${lastError?.code}: ${lastError?.message}).`,
    recoveryEvents,
  };
}
