/**
 * Collision Checking & IK Branch Validation Utilities for ATLAS-6R.
 *
 * Wraps `tools.checkCollision`, `tools.solveIK`, and `tools.computeFK` so every
 * candidate configuration, IK branch, linear Cartesian segment, and swept
 * joint-space move is verified before execution.
 *
 * Pure ES module (no Node.js fs/path or DOM dependencies).
 */

/**
 * Check static collision for a single 6-DOF joint configuration.
 */
export function checkConfigSafe(tools, joints, { safetyMargin = 0 } = {}) {
  const res = tools.checkCollision(joints, safetyMargin > 0 ? { safetyMargin } : {});
  if (!res?.ok || !res.data) {
    return {
      safe: false,
      code: res?.code || 'COLLISION_CHECK_FAILED',
      minClearance: -1,
      contacts: [],
      message: res?.message || 'Collision check failed.',
    };
  }
  return {
    safe: !res.data.colliding,
    code: res.data.colliding ? 'COLLISION_DETECTED' : 'OK',
    minClearance: res.data.minClearance,
    contacts: res.data.contacts || [],
    tcpPosition: res.data.tcpPosition,
  };
}

/**
 * Check swept collision along a linear joint-space segment from `fromJoints` to `toJoints`.
 */
export function checkSegmentSafe(tools, fromJoints, toJoints, { safetyMargin = 0 } = {}) {
  const opts = safetyMargin > 0 ? { safetyMargin } : {};
  const res = tools.checkCollision({ fromJoints, toJoints }, opts);
  if (!res?.ok || !res.data) {
    return {
      safe: false,
      code: res?.code || 'COLLISION_CHECK_FAILED',
      minClearance: -1,
      contacts: [],
      message: res?.message || 'Swept collision check failed.',
    };
  }
  return {
    safe: !res.data.colliding,
    code: res.data.colliding ? 'COLLISION_DETECTED' : 'OK',
    minClearance: res.data.minClearance,
    contacts: res.data.firstCollision?.contacts || [],
    firstCollision: res.data.firstCollision || null,
  };
}

/**
 * Solve IK for `targetPose` and return all kinematically valid & collision-free branches
 * sorted deterministically by `distanceFromSeed` (then branch signature).
 */
export function solveCollisionFreeIK(tools, targetPose, seedJoints, { safetyMargin = 0 } = {}) {
  const ik = tools.solveIK(targetPose, seedJoints ? { seedJoints } : {});
  if (!ik?.ok || !ik.data) {
    return {
      ok: false,
      code: ik?.code || 'IK_FAILED',
      message: ik?.message || 'No valid IK solution found.',
      solutions: [],
    };
  }

  const valid = [];
  for (const sol of ik.data.allSolutions || []) {
    const col = checkConfigSafe(tools, sol.joints, { safetyMargin });
    if (col.safe) {
      valid.push({
        joints: sol.joints,
        branch: sol.branch,
        distanceFromSeed: sol.distanceFromSeed,
        positionError: sol.positionError,
        minClearance: col.minClearance,
      });
    }
  }

  // Deterministic tie-breaking: primary by distanceFromSeed, secondary by clearance descending
  valid.sort((a, b) => {
    const diff = a.distanceFromSeed - b.distanceFromSeed;
    if (Math.abs(diff) > 1e-6) return diff;
    return b.minClearance - a.minClearance;
  });

  if (valid.length === 0) {
    return {
      ok: false,
      code: 'COLLISION_DETECTED',
      message: 'IK solutions exist but all branches collide with the environment.',
      solutions: [],
    };
  }

  return {
    ok: true,
    code: 'OK',
    joints: valid[0].joints,
    solutions: valid,
  };
}

/**
 * Pre-validate a Cartesian straight-line trajectory between `startPos` and `endPos`
 * at fixed top-down `yaw`, returning verified joint waypoints if safe.
 */
export function validateLinearCartesianWaypoints(
  tools,
  startJoints,
  startPos,
  endPos,
  yaw,
  { stepSize = 0.015, safetyMargin = 0 } = {}
) {
  const dist = Math.hypot(
    endPos[0] - startPos[0],
    endPos[1] - startPos[1],
    endPos[2] - startPos[2]
  );
  const steps = Math.max(2, Math.ceil(dist / stepSize));
  const jointWaypoints = [];
  let prevQ = [...startJoints];
  let minClearance = Infinity;

  for (let k = 1; k <= steps; k++) {
    const u = k / steps;
    const pos = [
      startPos[0] + (endPos[0] - startPos[0]) * u,
      startPos[1] + (endPos[1] - startPos[1]) * u,
      startPos[2] + (endPos[2] - startPos[2]) * u,
    ];
    const pose = tools.createTopDownPose(pos, yaw);
    const ik = tools.solveIK(pose, { seedJoints: prevQ });
    if (!ik?.ok || !ik.data) {
      return {
        ok: false,
        code: ik?.code || 'IK_FAILED',
        message: ik?.message || `Linear IK failed at step ${k}/${steps}.`,
      };
    }

    const swept = checkSegmentSafe(tools, prevQ, ik.data.joints, { safetyMargin });
    if (!swept.safe) {
      return {
        ok: false,
        code: 'COLLISION_DETECTED',
        message: `Linear segment collision at step ${k}/${steps}.`,
        contacts: swept.contacts,
      };
    }
    if (swept.minClearance < minClearance) minClearance = swept.minClearance;
    jointWaypoints.push(ik.data.joints);
    prevQ = ik.data.joints;
  }

  return {
    ok: true,
    code: 'OK',
    jointWaypoints,
    finalJoints: prevQ,
    minClearance,
  };
}
