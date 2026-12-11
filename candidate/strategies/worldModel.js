/**
 * World Model for ATLAS-6R Mission Controller.
 *
 * Maintains a synchronized, normalized representation of workspace bounds,
 * platforms, obstacles, manipulable objects, destination requirements,
 * robot joint configuration, TCP pose, and carried-object state.
 *
 * Pure ES module (no Node.js fs/path or DOM dependencies).
 */

/**
 * Normalize an obstacle record into a consistent geometric representation.
 * @param {object} obs
 */
export function normalizeObstacleGeometry(obs) {
  if (!obs || typeof obs !== 'object') return null;

  if (obs.type === 'cylinder') {
    const pos = obs.position || [0, 0, 0];
    const radius = Number(obs.radius) || 0.05;
    const height = Number(obs.height) || 0.1;
    const halfH = height * 0.5;
    return {
      id: obs.id || 'cylinder_obstacle',
      type: 'cylinder',
      position: [...pos],
      radius,
      height,
      xyRadius: radius,
      minZ: pos[2] - halfH,
      topZ: pos[2] + halfH,
    };
  }

  const pos = obs.position || [0, 0, 0];
  const size = obs.size || [0.1, 0.1, 0.1];
  const halfH = size[2] * 0.5;
  return {
    id: obs.id || 'box_obstacle',
    type: 'box',
    position: [...pos],
    size: [...size],
    halfExtents: [size[0] * 0.5, size[1] * 0.5, halfH],
    yaw: Number(obs.yaw) || 0,
    xyRadius: Math.hypot(size[0] * 0.5, size[1] * 0.5),
    minZ: pos[2] - halfH,
    topZ: pos[2] + halfH,
  };
}

/**
 * Create an empty synchronized world model initialized with robot specifications.
 * @param {object} robotSpec - Result of `tools.getRobotSpec()`
 */
export function createWorldModel(robotSpec) {
  return {
    robotSpec,
    scenarioId: null,
    scenarioName: null,
    seed: null,
    workspace: robotSpec?.workspace ? { ...robotSpec.workspace } : null,
    platforms: [],
    obstacles: [],
    objects: new Map(),
    targetObjectId: null,
    destination: null,
    sensorModel: { noiseEnabled: false, maxPositionError: 0, maxYawError: 0 },
    robot: {
      joints: robotSpec?.homeJoints ? [...robotSpec.homeJoints] : [0, 0, 0, 0, Math.PI / 2, 0],
      tcpPose: null,
      simTime: 0,
      colliding: false,
      minClearance: Infinity,
      metrics: null,
    },
    gripper: {
      state: 'open',
      jawWidth: robotSpec?.gripper?.openWidth ?? 0.11,
      holdingObjectId: null,
      holdingObjectSize: null,
      graspQuality: 0,
      contactDetected: false,
      graspAttempts: 0,
    },
    pickContext: {
      pickYaw: 0,
      observedGraspPos: null,
    },
  };
}

/**
 * Update the world model from a full `scanEnvironment()` payload.
 */
export function updateWorldFromScan(world, envData) {
  if (!envData) return world;
  world.scenarioId = envData.scenarioId ?? world.scenarioId;
  world.scenarioName = envData.scenarioName ?? world.scenarioName;
  world.seed = envData.seed ?? world.seed;
  if (envData.workspace) {
    world.workspace = { ...envData.workspace };
  }
  world.platforms = Array.isArray(envData.platforms)
    ? envData.platforms.map((p) => ({
        ...p,
        position: [...p.position],
        size: [...p.size],
        topZ: p.position[2] + p.size[2] * 0.5,
      }))
    : [];
  world.obstacles = Array.isArray(envData.obstacles)
    ? envData.obstacles.map(normalizeObstacleGeometry).filter(Boolean)
    : [];

  world.objects.clear();
  for (const obj of envData.objects || []) {
    world.objects.set(obj.id, {
      ...obj,
      position: [...obj.position],
      size: [...obj.size],
    });
  }

  world.destination = envData.destination
    ? {
        ...envData.destination,
        position: [...envData.destination.position],
      }
    : null;
  world.targetObjectId = world.destination?.targetObjectId || envData.objects?.[0]?.id || null;

  if (envData.sensorModel) {
    world.sensorModel = { ...envData.sensorModel };
  }
  return world;
}

/**
 * Update a single object's pose in the world model.
 */
export function updateWorldObject(world, objData) {
  if (!objData || !objData.id) return world;
  world.objects.set(objData.id, {
    ...objData,
    position: [...objData.position],
    size: [...objData.size],
  });
  return world;
}

/**
 * Update robot configuration and gripper state from `getRobotState()` and/or `inspectGripper()`.
 */
export function updateWorldRobotState(world, stateData, gripperData = null) {
  if (stateData) {
    if (Array.isArray(stateData.joints)) {
      world.robot.joints = [...stateData.joints];
    }
    if (stateData.endEffectorPose) {
      world.robot.tcpPose = {
        position: [...stateData.endEffectorPose.position],
        orientation: stateData.endEffectorPose.orientation,
        approachVector: [...stateData.endEffectorPose.approachVector],
      };
    }
    if (typeof stateData.simTime === 'number') {
      world.robot.simTime = stateData.simTime;
    }
    if (typeof stateData.colliding === 'boolean') {
      world.robot.colliding = stateData.colliding;
    }
    if (typeof stateData.minClearance === 'number') {
      world.robot.minClearance = stateData.minClearance;
    }
    if (stateData.metrics) {
      world.robot.metrics = { ...stateData.metrics };
    }
    if (stateData.gripper && !gripperData) {
      world.gripper = { ...world.gripper, ...stateData.gripper };
    }
  }
  if (gripperData) {
    world.gripper = {
      ...world.gripper,
      ...gripperData,
      holdingObjectSize: gripperData.holdingObjectSize ? [...gripperData.holdingObjectSize] : null,
    };
  }
  return world;
}

/**
 * Retrieve the active target object record from the world model.
 */
export function getTargetObject(world) {
  if (!world.targetObjectId) return null;
  return world.objects.get(world.targetObjectId) || null;
}

/**
 * Compute destination surface Z and expected object resting center Z.
 */
export function getDestinationSurfaceInfo(world) {
  const dest = world.destination;
  const obj = getTargetObject(world);
  const objHeight = obj?.size?.[2] ?? 0.08;
  let surfaceZ = typeof dest?.surfaceZ === 'number' ? dest.surfaceZ : null;
  if (surfaceZ === null && dest) {
    const destPlat = world.platforms.find((p) => p.id === dest.id || p.role === 'destination');
    surfaceZ = destPlat ? destPlat.topZ : dest.position[2] - objHeight * 0.5;
  }
  return {
    surfaceZ: surfaceZ ?? 0,
    restingCenterZ: (surfaceZ ?? 0) + objHeight * 0.5,
    objHeight,
  };
}
