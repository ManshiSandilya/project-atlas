/**
 * Motion Execution Module for ATLAS-6R.
 *
 * Strictly separates planning from actuation:
 *   - Re-validates every joint segment via `checkSegmentSafe` right before actuation.
 *   - Enforces safe `speedScale` bounds within [minSpeedScale, maxSpeedScale].
 *   - Synchronizes world model state after every move.
 *
 * Pure ES module (no Node.js fs/path or DOM dependencies).
 */

import { checkSegmentSafe } from './collisionChecker.js';
import { refreshRobotTelemetry } from './perception.js';

/**
 * Clamp speedScale strictly inside robot specification limits.
 */
export function clampSpeedScale(speedScale, robotSpec) {
  const minS = robotSpec?.timing?.minSpeedScale ?? 0.05;
  const maxS = robotSpec?.timing?.maxSpeedScale ?? 1.0;
  const defS = robotSpec?.timing?.defaultSpeedScale ?? 0.7;
  if (typeof speedScale !== 'number' || !Number.isFinite(speedScale)) return defS;
  return Math.max(minS, Math.min(maxS, speedScale));
}

/**
 * Execute a sequence of planned joint configurations deterministically.
 * Re-validates every segment right before commanding `moveJoints`.
 */
export function executeValidatedTrajectory(
  tools,
  world,
  waypoints,
  { speedScale = 0.85, stepLabel = 'move' } = {}
) {
  if (!Array.isArray(waypoints) || waypoints.length === 0) {
    return { ok: true, code: 'OK', executedSteps: 0 };
  }

  const safeSpeed = clampSpeedScale(speedScale, world.robotSpec);

  for (let i = 0; i < waypoints.length; i++) {
    const targetJoints = waypoints[i];
    const curJointsRes = tools.getJointPositions();
    if (!curJointsRes?.ok) {
      return {
        ok: false,
        code: curJointsRes?.code || 'TELEMETRY_FAILED',
        message: curJointsRes?.message || 'Unable to read current joints before execution.',
        stepIndex: i,
      };
    }

    const currentJoints = curJointsRes.data;
    const preCheck = checkSegmentSafe(tools, currentJoints, targetJoints, { safetyMargin: 0 });
    if (!preCheck.safe) {
      return {
        ok: false,
        code: preCheck.code || 'COLLISION_DETECTED',
        message: `Pre-execution validation halted ${stepLabel} segment ${i + 1}/${waypoints.length}: ${preCheck.message || 'collision predicted'}.`,
        stepIndex: i,
        contacts: preCheck.contacts,
      };
    }

    const moveRes = tools.moveJoints(targetJoints, { speedScale: safeSpeed });
    refreshRobotTelemetry(tools, world);

    if (!moveRes?.ok) {
      return {
        ok: false,
        code: moveRes?.code || 'MOVE_FAILED',
        message: moveRes?.message || `moveJoints failed during ${stepLabel} segment ${i + 1}.`,
        stepIndex: i,
        details: moveRes?.details || null,
      };
    }
  }

  return {
    ok: true,
    code: 'OK',
    executedSteps: waypoints.length,
  };
}
