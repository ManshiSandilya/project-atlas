/**
 * Environment Perception Module for ATLAS-6R Mission Controller.
 *
 * Reads environment scans, fresh object poses, and robot/gripper telemetry
 * through the documented low-level tool interface without hardcoded coordinates.
 *
 * Pure ES module (no Node.js fs/path or DOM dependencies).
 */

import {
  updateWorldFromScan,
  updateWorldObject,
  updateWorldRobotState,
  getTargetObject,
} from './worldModel.js';

/**
 * Perform full initial environment scan and synchronize world model.
 * Validates presence of target object and destination.
 */
export function perceiveEnvironment(tools, world) {
  const scanRes = tools.scanEnvironment();
  if (!scanRes?.ok || !scanRes.data) {
    return {
      ok: false,
      code: scanRes?.code || 'SCAN_FAILED',
      message: scanRes?.message || 'Failed to scan environment.',
    };
  }
  updateWorldFromScan(world, scanRes.data);

  const stateRes = tools.getRobotState();
  const gripRes = tools.inspectGripper();
  if (!stateRes?.ok || !stateRes.data) {
    return {
      ok: false,
      code: stateRes?.code || 'ROBOT_STATE_FAILED',
      message: stateRes?.message || 'Failed to read robot state.',
    };
  }
  updateWorldRobotState(world, stateRes.data, gripRes?.ok ? gripRes.data : null);

  if (!world.destination || !Array.isArray(world.destination.position)) {
    return {
      ok: false,
      code: 'DESTINATION_NOT_FOUND',
      message: 'Environment scan did not report a valid destination.',
    };
  }

  const targetId = world.destination.targetObjectId || 'EM-01';
  world.targetObjectId = targetId;
  const objRes = refreshTargetObjectPose(tools, world, targetId);
  if (!objRes.ok) {
    return objRes;
  }

  return {
    ok: true,
    code: 'OK',
    data: {
      targetObject: objRes.data,
      destination: world.destination,
      obstacles: world.obstacles,
      platforms: world.platforms,
    },
  };
}

/**
 * Query fresh pose for target object ID to avoid stale sensor observations.
 */
export function refreshTargetObjectPose(tools, world, objectId = world.targetObjectId) {
  if (!objectId) {
    return {
      ok: false,
      code: 'OBJECT_NOT_FOUND',
      message: 'No target object ID configured in world model.',
    };
  }
  const res = tools.getObjectPose(objectId);
  if (!res?.ok || !res.data) {
    return {
      ok: false,
      code: res?.code || 'OBJECT_NOT_FOUND',
      message: res?.message || `Target object "${objectId}" not found.`,
    };
  }
  updateWorldObject(world, res.data);
  return { ok: true, code: 'OK', data: getTargetObject(world) };
}

/**
 * Synchronize current robot joint positions, TCP pose, and gripper state.
 */
export function refreshRobotTelemetry(tools, world) {
  const stateRes = tools.getRobotState();
  const gripRes = tools.inspectGripper();
  if (stateRes?.ok && stateRes.data) {
    updateWorldRobotState(world, stateRes.data, gripRes?.ok ? gripRes.data : null);
    return { ok: true, code: 'OK', data: world.robot };
  }
  const jointsRes = tools.getJointPositions();
  if (jointsRes?.ok && Array.isArray(jointsRes.data)) {
    updateWorldRobotState(
      world,
      { joints: jointsRes.data },
      gripRes?.ok ? gripRes.data : null
    );
    return { ok: true, code: 'OK', data: world.robot };
  }
  return {
    ok: false,
    code: stateRes?.code || 'TELEMETRY_FAILED',
    message: stateRes?.message || 'Unable to read robot telemetry.',
  };
}
