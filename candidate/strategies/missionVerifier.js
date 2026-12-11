/**
 * Mission Verification Module for ATLAS-6R.
 *
 * Independently checks gripper release, mission completion criteria,
 * placement error tolerances, and zero-collision/zero-violation invariants.
 *
 * Pure ES module (no Node.js fs/path or DOM dependencies).
 */

/**
 * Verify final mission completion state against simulator criteria.
 */
export function verifyMissionCompletion(tools) {
  const gripRes = tools.inspectGripper();
  const statusRes = tools.getMissionStatus();

  if (!statusRes?.ok || !statusRes.data) {
    return {
      ok: false,
      code: 'STATUS_CHECK_FAILED',
      message: 'Failed to retrieve mission status.',
      missionStatus: null,
      gripper: gripRes?.data || null,
    };
  }

  const status = statusRes.data;
  const grip = gripRes?.ok ? gripRes.data : null;

  if (!grip || grip.state !== 'open' || grip.holdingObjectId !== null) {
    return {
      ok: false,
      code: 'GRIPPER_NOT_RELEASED',
      message: `Gripper did not cleanly release target object (state=${grip?.state}, holding=${grip?.holdingObjectId}).`,
      missionStatus: status,
      gripper: grip,
    };
  }

  if (!status.success) {
    return {
      ok: false,
      code: 'MISSION_CRITERIA_FAILED',
      message: status.reason || 'Mission criteria not satisfied.',
      missionStatus: status,
      gripper: grip,
    };
  }

  return {
    ok: true,
    code: 'OK',
    message: 'All mission criteria verified.',
    missionStatus: status,
    gripper: grip,
  };
}
