/**
 * PROJECT ATLAS — Autonomous Mission Controller for ATLAS-6R
 *
 * Pure ES module compatible with both headless CLI execution and browser 3D dashboard.
 * Delegates perception, world modeling, C-space A* motion planning, swept collision
 * verification, bounded fault recovery, and mission verification to modular strategies
 * under `candidate/strategies/`.
 *
 * @param {ReturnType<import('../../packages/robot-tools/index.js').createRobotTools>} tools
 * @param {{ scenarioId?: string, seed?: number }} [context]
 */

import { runMissionFSM } from '../strategies/taskPlanner.js';

export async function runMission(tools, context = {}) {
  return runMissionFSM(tools, context);
}

export default runMission;
