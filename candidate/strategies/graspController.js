/**
 * Grasp Controller for ATLAS-6R.
 *
 * Computes dynamic pre-grasp, grasp, lift, pre-place, and release targets from
 * live world model geometry, executes gripper actuation, and verifies grasp
 * integrity via `inspectGripper()`.
 *
 * Pure ES module (no Node.js fs/path or DOM dependencies).
 */

import { solveCollisionFreeIK } from './collisionChecker.js';
import { planShortVerticalMove } from './motionPlanner.js';
import { executeValidatedTrajectory } from './motionExecutor.js';
import { refreshRobotTelemetry, refreshTargetObjectPose } from './perception.js';
import { getDestinationSurfaceInfo, getTargetObject } from './worldModel.js';

/**
 * Select a reachable, collision-free pre-grasp pose above the target object.
 */
export function selectPreGraspTarget(tools, world, seedJoints) {
  const obj = getTargetObject(world);
  if (!obj) {
    return { ok: false, code: 'OBJECT_NOT_FOUND', message: 'Target object missing from world model.' };
  }

  const [ox, oy, oz] = obj.position;
  const yaw = obj.yaw || 0;
  const zOffsets = [0.11, 0.08, 0.14, 0.06, 0.18];

  for (const dz of zOffsets) {
    const prePos = [ox, oy, oz + dz];
    const prePose = tools.createTopDownPose(prePos, yaw);
    const preIK = solveCollisionFreeIK(tools, prePose, seedJoints, { safetyMargin: 0 });
    if (!preIK.ok) continue;

    // Verify at least one pre-grasp IK branch can descend cleanly to grasp pose
    for (const sol of preIK.solutions) {
      const descent = planShortVerticalMove(tools, sol.joints, [ox, oy, oz], yaw, { safetyMargin: 0 });
      if (descent.ok) {
        return {
          ok: true,
          code: 'OK',
          preGraspPose: prePose,
          graspPose: tools.createTopDownPose([ox, oy, oz], yaw),
          yaw,
          descentPlan: descent,
        };
      }
    }
  }

  // Fallback: return grasp pose directly if overhead clearance is tightly constrained
  const directPose = tools.createTopDownPose([ox, oy, oz], yaw);
  const directIK = solveCollisionFreeIK(tools, directPose, seedJoints, { safetyMargin: 0 });
  if (directIK.ok) {
    return {
      ok: true,
      code: 'OK',
      preGraspPose: directPose,
      graspPose: directPose,
      yaw,
      descentPlan: null,
    };
  }

  return {
    ok: false,
    code: 'UNREACHABLE_POSE',
    message: `No collision-free pre-grasp or grasp pose found for "${obj.id}".`,
  };
}

/**
 * Select collision-free pre-place and safe release poses at the destination.
 * Ensures release height is safely within [0, 45 mm] above platform surface.
 */
export function selectDestinationTargets(tools, world, seedJoints) {
  const dest = world.destination;
  if (!dest) {
    return { ok: false, code: 'DESTINATION_NOT_FOUND', message: 'Destination missing from world model.' };
  }

  const { restingCenterZ } = getDestinationSurfaceInfo(world);
  const [dx, dy] = dest.position;
  const pickYaw = world.pickContext?.pickYaw ?? 0;

  // Preserve pick yaw when destination orientation is unconstrained (avoids unnecessary J6 rotation
  // and keeps any sensor grasp offset aligned), otherwise enforce destination yaw.
  const yawCandidates =
    dest.yawTolerance != null
      ? [dest.yaw ?? 0]
      : Array.from(new Set([pickYaw, dest.yaw ?? 0, 0]));

  // Release ~10 mm above resting center (well under 45 mm UNSAFE_DROP_HEIGHT and gives margin
  // against +/-2.5 mm Z sensor noise so carried module never collides with platform top).
  const releaseZOffsets = [0.010, 0.006, 0.014, 0.002, 0.020, 0.000];
  const prePlaceDZs = [0.11, 0.08, 0.14, 0.06, 0.18];

  for (const yaw of yawCandidates) {
    for (const rzOff of releaseZOffsets) {
      const releasePos = [dx, dy, restingCenterZ + rzOff];
      for (const pdz of prePlaceDZs) {
        const prePos = [dx, dy, releasePos[2] + pdz];
        const prePose = tools.createTopDownPose(prePos, yaw);
        const preIK = solveCollisionFreeIK(tools, prePose, seedJoints, { safetyMargin: 0 });
        if (!preIK.ok) continue;

        for (const sol of preIK.solutions) {
          const approach = planShortVerticalMove(tools, sol.joints, releasePos, yaw, { safetyMargin: 0 });
          if (approach.ok) {
            return {
              ok: true,
              code: 'OK',
              prePlacePose: prePose,
              releasePose: tools.createTopDownPose(releasePos, yaw),
              yaw,
              approachPlan: approach,
            };
          }
        }
      }
    }
  }

  // Fallback: direct release without elevated pre-place if overhead is tight
  for (const yaw of yawCandidates) {
    for (const rzOff of releaseZOffsets) {
      const releasePos = [dx, dy, restingCenterZ + rzOff];
      const releasePose = tools.createTopDownPose(releasePos, yaw);
      const ik = solveCollisionFreeIK(tools, releasePose, seedJoints, { safetyMargin: 0 });
      if (ik.ok) {
        return {
          ok: true,
          code: 'OK',
          prePlacePose: releasePose,
          releasePose,
          yaw,
          approachPlan: null,
        };
      }
    }
  }

  return {
    ok: false,
    code: 'UNREACHABLE_POSE',
    message: 'No collision-free pre-place/release pose found at destination.',
  };
}

/**
 * Attempt `closeGripper()` and verify held object ID via `inspectGripper()`.
 */
export function attemptAndVerifyGrasp(tools, world, targetObjectId) {
  const closeRes = tools.closeGripper();
  const gripRes = tools.inspectGripper();
  refreshRobotTelemetry(tools, world);

  const grip = gripRes?.ok ? gripRes.data : null;
  if (closeRes?.ok && grip?.state === 'closed' && grip?.holdingObjectId === targetObjectId) {
    return {
      ok: true,
      code: 'OK',
      graspQuality: grip.graspQuality,
      holdingObjectId: grip.holdingObjectId,
    };
  }

  return {
    ok: false,
    code: closeRes?.code || 'GRASP_VERIFICATION_FAILED',
    message: closeRes?.message || 'Gripper closed without capturing target object.',
    details: closeRes?.details || null,
    gripper: grip,
  };
}

/**
 * Lift the held object vertically when clear, keeping the carried module above platform edges.
 */
export function liftHeldObject(tools, world, speedScale = 0.65) {
  refreshRobotTelemetry(tools, world);
  const startJoints = world.robot.joints;
  const tcpPos = world.robot.tcpPose.position;
  const yaw = world.pickContext?.pickYaw ?? 0;

  for (const dz of [0.11, 0.08, 0.14, 0.06]) {
    const targetPos = [tcpPos[0], tcpPos[1], tcpPos[2] + dz];
    const plan = planShortVerticalMove(tools, startJoints, targetPos, yaw, { safetyMargin: 0 });
    if (plan.ok) {
      const exec = executeValidatedTrajectory(tools, world, plan.waypoints, {
        speedScale,
        stepLabel: 'lift',
      });
      if (exec.ok) {
        return { ok: true, code: 'OK', liftedBy: dz };
      }
    }
  }

  return {
    ok: false,
    code: 'LIFT_BLOCKED',
    message: 'Straight vertical lift is obstructed; caller may plan directly from grasp pose.',
  };
}

/**
 * Release the held object safely and retract upward if clear.
 */
export function releaseAndRetract(tools, world, yaw, speedScale = 0.65) {
  const openRes = tools.openGripper();
  refreshRobotTelemetry(tools, world);

  if (!openRes?.ok) {
    return {
      ok: false,
      code: openRes?.code || 'RELEASE_FAILED',
      message: openRes?.message || 'Failed to open gripper for release.',
      details: openRes?.details || null,
    };
  }

  // Refresh target object pose after release
  refreshTargetObjectPose(tools, world);

  // Clean vertical retract after release
  const startJoints = world.robot.joints;
  const tcpPos = world.robot.tcpPose.position;
  for (const dz of [0.10, 0.07, 0.05]) {
    const retractPos = [tcpPos[0], tcpPos[1], tcpPos[2] + dz];
    const plan = planShortVerticalMove(tools, startJoints, retractPos, yaw, { safetyMargin: 0 });
    if (plan.ok) {
      executeValidatedTrajectory(tools, world, plan.waypoints, {
        speedScale,
        stepLabel: 'retract',
      });
      break;
    }
  }

  return {
    ok: true,
    code: 'OK',
    released: openRes.data,
  };
}
