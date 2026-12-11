/**
 * Finite-State Machine (FSM) Task Planner for ATLAS-6R Pick-and-Place Missions.
 *
 * Explicit States:
 *   INITIALIZE -> SCAN_ENVIRONMENT -> PLAN_PICK -> MOVE_TO_PRE_GRASP ->
 *   MOVE_TO_GRASP -> CLOSE_GRIPPER -> VERIFY_GRASP -> LIFT_OBJECT ->
 *   PLAN_TRANSFER -> EXECUTE_TRANSFER -> APPROACH_DESTINATION ->
 *   RELEASE_OBJECT -> VERIFY_PLACEMENT -> MISSION_COMPLETE
 *   (+ RECOVERY and MISSION_FAILED states with guarded transitions)
 *
 * Pure ES module (no Node.js fs/path or DOM dependencies).
 */

import { createWorldModel, getTargetObject } from './worldModel.js';
import {
  perceiveEnvironment,
  refreshRobotTelemetry,
  refreshTargetObjectPose,
} from './perception.js';
import { planCollisionFreePath, planShortVerticalMove } from './motionPlanner.js';
import { executeValidatedTrajectory } from './motionExecutor.js';
import {
  selectPreGraspTarget,
  selectDestinationTargets,
  attemptAndVerifyGrasp,
  liftHeldObject,
  releaseAndRetract,
} from './graspController.js';
import { recoverGraspFault } from './recoveryManager.js';
import { verifyMissionCompletion } from './missionVerifier.js';

export const MISSION_STATES = Object.freeze({
  INITIALIZE: 'INITIALIZE',
  SCAN_ENVIRONMENT: 'SCAN_ENVIRONMENT',
  PLAN_PICK: 'PLAN_PICK',
  MOVE_TO_PRE_GRASP: 'MOVE_TO_PRE_GRASP',
  MOVE_TO_GRASP: 'MOVE_TO_GRASP',
  CLOSE_GRIPPER: 'CLOSE_GRIPPER',
  VERIFY_GRASP: 'VERIFY_GRASP',
  LIFT_OBJECT: 'LIFT_OBJECT',
  PLAN_TRANSFER: 'PLAN_TRANSFER',
  EXECUTE_TRANSFER: 'EXECUTE_TRANSFER',
  APPROACH_DESTINATION: 'APPROACH_DESTINATION',
  RELEASE_OBJECT: 'RELEASE_OBJECT',
  VERIFY_PLACEMENT: 'VERIFY_PLACEMENT',
  RECOVERY: 'RECOVERY',
  MISSION_COMPLETE: 'MISSION_COMPLETE',
  MISSION_FAILED: 'MISSION_FAILED',
});

/**
 * Execute the full autonomous pick-and-place FSM.
 */
export function runMissionFSM(tools, context = {}) {
  const stateHistory = [];
  let currentState = MISSION_STATES.INITIALIZE;
  let failureInfo = null;
  let world = null;

  const transition = (nextState, detail = null) => {
    stateHistory.push({
      from: currentState,
      to: nextState,
      ...(detail ? { detail } : {}),
    });
    currentState = nextState;
  };

  const failMission = (code, message, details = null) => {
    failureInfo = { code, message, failedState: currentState, details };
    transition(MISSION_STATES.MISSION_FAILED, { code, message });
  };

  // Mission working context passed between FSM states
  let pickTargets = null;
  let preGraspPlan = null;
  let graspAttemptResult = null;
  let destTargets = null;
  let transferPlan = null;
  let pendingRecovery = null;
  let transferReplanCount = 0;
  const maxTransferReplans = 2;

  const maxTransitions = 40;
  let stepCount = 0;

  while (
    currentState !== MISSION_STATES.MISSION_COMPLETE &&
    currentState !== MISSION_STATES.MISSION_FAILED &&
    stepCount < maxTransitions
  ) {
    stepCount++;

    switch (currentState) {
      case MISSION_STATES.INITIALIZE: {
        const spec = tools.getRobotSpec();
        world = createWorldModel(spec);
        // Ensure gripper starts open if empty
        const grip = tools.inspectGripper();
        if (grip?.ok && grip.data.state !== 'open' && !grip.data.holdingObjectId) {
          tools.openGripper();
        }
        refreshRobotTelemetry(tools, world);
        transition(MISSION_STATES.SCAN_ENVIRONMENT);
        break;
      }

      case MISSION_STATES.SCAN_ENVIRONMENT: {
        const scan = perceiveEnvironment(tools, world);
        if (!scan.ok) {
          failMission(scan.code, scan.message);
          break;
        }
        transition(MISSION_STATES.PLAN_PICK, {
          targetObjectId: world.targetObjectId,
          obstacles: world.obstacles.length,
        });
        break;
      }

      case MISSION_STATES.PLAN_PICK: {
        // Refresh target observation right before planning pick
        const fresh = refreshTargetObjectPose(tools, world);
        if (!fresh.ok) {
          failMission(fresh.code, fresh.message);
          break;
        }
        refreshRobotTelemetry(tools, world);

        pickTargets = selectPreGraspTarget(tools, world, world.robot.joints);
        if (!pickTargets.ok) {
          failMission(pickTargets.code, pickTargets.message);
          break;
        }

        preGraspPlan = planCollisionFreePath(
          tools,
          world,
          world.robot.joints,
          pickTargets.preGraspPose,
          { speedScale: 1.0, safetyMargin: 0.005 }
        );
        if (!preGraspPlan.ok) {
          failMission(preGraspPlan.code, preGraspPlan.message);
          break;
        }

        world.pickContext.pickYaw = pickTargets.yaw;
        world.pickContext.observedGraspPos = [...pickTargets.graspPose.position];
        transition(MISSION_STATES.MOVE_TO_PRE_GRASP, {
          strategy: preGraspPlan.strategy,
          waypoints: preGraspPlan.waypoints.length,
        });
        break;
      }

      case MISSION_STATES.MOVE_TO_PRE_GRASP: {
        const exec = executeValidatedTrajectory(tools, world, preGraspPlan.waypoints, {
          speedScale: 1.0,
          stepLabel: 'pre-grasp',
        });
        if (!exec.ok) {
          failMission(exec.code, exec.message, exec.details);
          break;
        }
        transition(MISSION_STATES.MOVE_TO_GRASP);
        break;
      }

      case MISSION_STATES.MOVE_TO_GRASP: {
        // Re-read fresh object pose at pre-grasp before final descent
        const fresh = refreshTargetObjectPose(tools, world);
        if (!fresh.ok) {
          failMission(fresh.code, fresh.message);
          break;
        }
        const obj = getTargetObject(world);
        const graspYaw = obj.yaw || 0;
        const graspPos = obj.position;

        // Check if already at grasp pose (when preGrasp === grasp fallback)
        const curPos = world.robot.tcpPose.position;
        const dist = Math.hypot(
          curPos[0] - graspPos[0],
          curPos[1] - graspPos[1],
          curPos[2] - graspPos[2]
        );
        if (dist > 0.002) {
          let descent = planShortVerticalMove(tools, world.robot.joints, graspPos, graspYaw, {
            safetyMargin: 0,
          });
          if (!descent.ok) {
            descent = planCollisionFreePath(
              tools,
              world,
              world.robot.joints,
              tools.createTopDownPose(graspPos, graspYaw),
              { speedScale: 0.6, safetyMargin: 0 }
            );
          }
          if (!descent.ok) {
            failMission(descent.code, descent.message);
            break;
          }
          const exec = executeValidatedTrajectory(tools, world, descent.waypoints, {
            speedScale: 0.95,
            stepLabel: 'grasp-descent',
          });
          if (!exec.ok) {
            failMission(exec.code, exec.message, exec.details);
            break;
          }
        }

        world.pickContext.pickYaw = graspYaw;
        world.pickContext.observedGraspPos = [...graspPos];
        transition(MISSION_STATES.CLOSE_GRIPPER);
        break;
      }

      case MISSION_STATES.CLOSE_GRIPPER: {
        graspAttemptResult = attemptAndVerifyGrasp(tools, world, world.targetObjectId);
        transition(MISSION_STATES.VERIFY_GRASP, {
          ok: graspAttemptResult.ok,
          code: graspAttemptResult.code,
        });
        break;
      }

      case MISSION_STATES.VERIFY_GRASP: {
        const grip = tools.inspectGripper();
        const holding = grip?.ok && grip.data.holdingObjectId === world.targetObjectId;
        if (graspAttemptResult?.ok && holding) {
          transition(MISSION_STATES.LIFT_OBJECT);
          break;
        }

        // Guard: NEVER proceed to lift/transfer if grasp verification fails
        const failCode = graspAttemptResult?.code || 'GRASP_FAILED';
        if (
          failCode === 'GRIPPER_SLIP_FAULT' ||
          failCode === 'OBJECT_NOT_IN_RANGE' ||
          failCode === 'GRASP_ALIGNMENT_ERROR'
        ) {
          pendingRecovery = {
            kind: 'GRASP_FAULT',
            failure: graspAttemptResult,
          };
          transition(MISSION_STATES.RECOVERY, { reason: failCode });
        } else {
          failMission(failCode, graspAttemptResult?.message || 'Grasp verification failed.');
        }
        break;
      }

      case MISSION_STATES.RECOVERY: {
        if (!pendingRecovery) {
          failMission('RECOVERY_INVALID', 'Entered RECOVERY state with no pending recovery context.');
          break;
        }
        if (pendingRecovery.kind === 'GRASP_FAULT') {
          const rec = recoverGraspFault(tools, world, pendingRecovery.failure, {
            maxRetries: 3,
            speedScale: 0.55,
          });
          pendingRecovery = null;
          if (!rec.ok) {
            failMission(rec.code, rec.message, { recoveryEvents: rec.recoveryEvents });
            break;
          }
          // Re-verify grasp strictly before continuing to lift
          const grip = tools.inspectGripper();
          if (!grip?.ok || grip.data.holdingObjectId !== world.targetObjectId) {
            failMission('GRASP_VERIFICATION_FAILED', 'Gripper not holding object after recovery.');
            break;
          }
          transition(MISSION_STATES.LIFT_OBJECT, { recovered: true, events: rec.recoveryEvents });
        } else if (pendingRecovery.kind === 'TRANSFER_REPLAN') {
          pendingRecovery = null;
          if (transferReplanCount >= maxTransferReplans) {
            failMission('TRANSFER_RECOVERY_EXHAUSTED', 'Exceeded bounded transfer replanning attempts.');
            break;
          }
          transferReplanCount++;
          refreshRobotTelemetry(tools, world);
          transition(MISSION_STATES.PLAN_TRANSFER, { replanAttempt: transferReplanCount });
        } else {
          failMission('UNKNOWN_RECOVERY', `Unsupported recovery kind "${pendingRecovery.kind}".`);
        }
        break;
      }

      case MISSION_STATES.LIFT_OBJECT: {
        // Invariant guard: confirm object is held
        const grip = tools.inspectGripper();
        if (!grip?.ok || grip.data.holdingObjectId !== world.targetObjectId) {
          failMission('LOST_OBJECT_BEFORE_LIFT', 'Target object is not held before lift.');
          break;
        }
        // Attempt vertical lift; if blocked overhead, PLAN_TRANSFER still handles routing from grasp pose
        const liftRes = liftHeldObject(tools, world, 0.95);
        transition(MISSION_STATES.PLAN_TRANSFER, { lifted: liftRes.ok });
        break;
      }

      case MISSION_STATES.PLAN_TRANSFER: {
        refreshRobotTelemetry(tools, world);
        // Invariant guard: confirm object is still held
        if (world.gripper.holdingObjectId !== world.targetObjectId) {
          failMission('LOST_OBJECT_BEFORE_TRANSFER', 'Target object is not held before transfer.');
          break;
        }

        destTargets = selectDestinationTargets(tools, world, world.robot.joints);
        if (!destTargets.ok) {
          failMission(destTargets.code, destTargets.message);
          break;
        }

        transferPlan = planCollisionFreePath(
          tools,
          world,
          world.robot.joints,
          destTargets.prePlacePose,
          { speedScale: 1.0, safetyMargin: 0.005 }
        );
        if (!transferPlan.ok) {
          failMission(transferPlan.code, transferPlan.message);
          break;
        }

        transition(MISSION_STATES.EXECUTE_TRANSFER, {
          strategy: transferPlan.strategy,
          waypoints: transferPlan.waypoints.length,
        });
        break;
      }

      case MISSION_STATES.EXECUTE_TRANSFER: {
        const exec = executeValidatedTrajectory(tools, world, transferPlan.waypoints, {
          speedScale: 1.0,
          stepLabel: 'transfer',
        });
        if (!exec.ok) {
          if (transferReplanCount < maxTransferReplans) {
            pendingRecovery = { kind: 'TRANSFER_REPLAN', failure: exec };
            transition(MISSION_STATES.RECOVERY, { reason: exec.code });
          } else {
            failMission(exec.code, exec.message, exec.details);
          }
          break;
        }
        transition(MISSION_STATES.APPROACH_DESTINATION);
        break;
      }

      case MISSION_STATES.APPROACH_DESTINATION: {
        refreshRobotTelemetry(tools, world);
        const curPos = world.robot.tcpPose.position;
        const relPos = destTargets.releasePose.position;
        const dist = Math.hypot(
          curPos[0] - relPos[0],
          curPos[1] - relPos[1],
          curPos[2] - relPos[2]
        );
        if (dist > 0.002) {
          let approach = planShortVerticalMove(
            tools,
            world.robot.joints,
            relPos,
            destTargets.yaw,
            { safetyMargin: 0 }
          );
          if (!approach.ok) {
            approach = planCollisionFreePath(
              tools,
              world,
              world.robot.joints,
              destTargets.releasePose,
              { speedScale: 0.65, safetyMargin: 0 }
            );
          }
          if (!approach.ok) {
            failMission(approach.code, approach.message);
            break;
          }
          const exec = executeValidatedTrajectory(tools, world, approach.waypoints, {
            speedScale: 0.95,
            stepLabel: 'approach-destination',
          });
          if (!exec.ok) {
            failMission(exec.code, exec.message, exec.details);
            break;
          }
        }
        transition(MISSION_STATES.RELEASE_OBJECT);
        break;
      }

      case MISSION_STATES.RELEASE_OBJECT: {
        const rel = releaseAndRetract(tools, world, destTargets.yaw, 0.95);
        if (!rel.ok) {
          failMission(rel.code, rel.message, rel.details);
          break;
        }
        transition(MISSION_STATES.VERIFY_PLACEMENT);
        break;
      }

      case MISSION_STATES.VERIFY_PLACEMENT: {
        const verification = verifyMissionCompletion(tools);
        if (!verification.ok) {
          failMission(verification.code, verification.message, verification.missionStatus);
          break;
        }
        transition(MISSION_STATES.MISSION_COMPLETE);
        break;
      }

      default: {
        failMission('INVALID_FSM_STATE', `Unexpected FSM state "${currentState}".`);
        break;
      }
    }
  }

  if (
    currentState !== MISSION_STATES.MISSION_COMPLETE &&
    currentState !== MISSION_STATES.MISSION_FAILED
  ) {
    failMission('FSM_STEP_LIMIT', `FSM exceeded ${maxTransitions} transitions.`);
  }

  const finalStatus = tools.getMissionStatus().data;
  const finalGripper = tools.inspectGripper().data;

  return {
    controller: 'atlas-fsm-astar-v1',
    scenarioId: world?.scenarioId ?? context.scenarioId ?? null,
    seed: context.seed ?? world?.seed ?? null,
    finalState: currentState,
    success: currentState === MISSION_STATES.MISSION_COMPLETE && Boolean(finalStatus?.success),
    error: failureInfo,
    stateHistory,
    gripper: finalGripper,
    missionStatus: finalStatus,
  };
}
