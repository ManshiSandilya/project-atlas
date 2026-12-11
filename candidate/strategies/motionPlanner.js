/**
 * Deterministic Hybrid C-Space & Workspace Motion Planner for ATLAS-6R.
 *
 * Combines:
 *  1. Direct multi-branch IK + swept collision check (fast path).
 *  2. Structured, obstacle-aware, and polar-arc candidate waypoint generation.
 *  3. Deterministic Lazy A* search in configuration space (optimizing simulated duration).
 *  4. Adaptive Halton workspace + joint-space expansion when structured routes are blocked.
 *  5. Deterministic shortcut smoothing with swept collision verification.
 *
 * Pure ES module (no Node.js fs/path or DOM dependencies).
 */

import {
  checkConfigSafe,
  checkSegmentSafe,
  solveCollisionFreeIK,
  validateLinearCartesianWaypoints,
} from './collisionChecker.js';

/**
 * Compute deterministic Halton quasi-random number in [0, 1).
 */
function halton(index, base) {
  let result = 0;
  let f = 1 / base;
  let i = index;
  while (i > 0) {
    result += f * (i % base);
    i = Math.floor(i / base);
    f /= base;
  }
  return result;
}

/**
 * Exact trapezoidal/triangular joint-space move duration matching ATLAS-6R timing model.
 */
export function estimateJointMoveDuration(qA, qB, robotSpec, speedScale = 0.85) {
  const joints = robotSpec?.joints;
  let maxTime = 0;
  for (let i = 0; i < 6; i++) {
    const dq = Math.abs(qB[i] - qA[i]);
    if (dq < 1e-9) continue;
    const vMax = (joints?.[i]?.maxVelocity ?? 2.0) * speedScale;
    const aMax = (joints?.[i]?.maxAcceleration ?? 5.0) * speedScale;
    const dAccel = (vMax * vMax) / aMax;
    const t = dq <= dAccel ? 2 * Math.sqrt(dq / aMax) : dq / vMax + vMax / aMax;
    if (t > maxTime) maxTime = t;
  }
  return maxTime;
}

export function jointDistance(qA, qB) {
  let sum = 0;
  const weights = [1.4, 1.2, 1.0, 0.7, 0.7, 0.5];
  for (let i = 0; i < 6; i++) {
    const d = qA[i] - qB[i];
    sum += weights[i] * d * d;
  }
  return Math.sqrt(sum);
}

function maxJointDiff(qA, qB) {
  let m = 0;
  for (let i = 0; i < 6; i++) {
    const d = Math.abs(qA[i] - qB[i]);
    if (d > m) m = d;
  }
  return m;
}

function isPoseWithinWorkspace(pos, workspace, robotSpec) {
  const ws = workspace || robotSpec?.workspace;
  if (ws) {
    if (
      pos[0] < ws.xMin + 0.04 ||
      pos[0] > ws.xMax - 0.04 ||
      pos[1] < ws.yMin + 0.04 ||
      pos[1] > ws.yMax - 0.04 ||
      pos[2] < ws.zMin + 0.06 ||
      pos[2] > ws.zMax - 0.06
    ) {
      return false;
    }
  }
  // Quick wrist-center reach check (for top-down approach, wrist is at z + dTool)
  const d1 = robotSpec?.dimensions?.d1 ?? 0.32;
  const L2 = robotSpec?.dimensions?.L2 ?? 0.42;
  const L3 = robotSpec?.dimensions?.L3 ?? 0.38;
  const dTool = robotSpec?.dimensions?.dTool ?? 0.14;
  const wristDist = Math.hypot(pos[0], pos[1], pos[2] + dTool - d1);
  return wristDist <= L2 + L3 - 0.008 && wristDist >= Math.abs(L2 - L3) + 0.008;
}

/**
 * Min-Heap with deterministic tie-breaking for Lazy A*.
 */
class DeterministicMinHeap {
  constructor() {
    this._items = [];
  }
  get size() {
    return this._items.length;
  }
  push(item) {
    this._items.push(item);
    this._siftUp(this._items.length - 1);
  }
  pop() {
    const top = this._items[0];
    const last = this._items.pop();
    if (this._items.length > 0) {
      this._items[0] = last;
      this._siftDown(0);
    }
    return top;
  }
  _less(a, b) {
    if (Math.abs(a.f - b.f) > 1e-9) return a.f < b.f;
    if (Math.abs(a.g - b.g) > 1e-9) return a.g < b.g;
    if (a.node !== b.node) return a.node < b.node;
    return a.parent < b.parent;
  }
  _siftUp(idx) {
    while (idx > 0) {
      const p = (idx - 1) >> 1;
      if (this._less(this._items[idx], this._items[p])) {
        [this._items[idx], this._items[p]] = [this._items[p], this._items[idx]];
        idx = p;
      } else {
        break;
      }
    }
  }
  _siftDown(idx) {
    const n = this._items.length;
    while (true) {
      let best = idx;
      const l = idx * 2 + 1;
      const r = idx * 2 + 2;
      if (l < n && this._less(this._items[l], this._items[best])) best = l;
      if (r < n && this._less(this._items[r], this._items[best])) best = r;
      if (best !== idx) {
        [this._items[idx], this._items[best]] = [this._items[best], this._items[idx]];
        idx = best;
      } else {
        break;
      }
    }
  }
}

/**
 * Generate structured + obstacle-aware 3D candidate waypoints.
 */
function generateStructuredPoseCandidates(world, startPos, goalPos) {
  const ws = world.workspace || world.robotSpec.workspace;
  const candidates = [];
  const pushPos = (p) => {
    if (isPoseWithinWorkspace(p, ws, world.robotSpec)) {
      candidates.push([
        Number(p[0].toFixed(4)),
        Number(p[1].toFixed(4)),
        Number(p[2].toFixed(4)),
      ]);
    }
  };

  const midX = 0.5 * (startPos[0] + goalPos[0]);
  const midY = 0.5 * (startPos[1] + goalPos[1]);

  // 1. Vertical columns above start, midpoint, and goal (including mid-corridor heights)
  const colHeights = [0.22, 0.34, 0.38, 0.42, 0.48, 0.56, 0.68, 0.82, 0.94];
  for (const [x, y] of [
    [startPos[0], startPos[1]],
    [midX, midY],
    [goalPos[0], goalPos[1]],
  ]) {
    for (const z of colHeights) pushPos([x, y, z]);
  }

  // 2. Dynamic obstacle-aware bypass points around every obstacle
  for (const obs of world.obstacles || []) {
    const [ox, oy] = obs.position;
    const baseR = obs.type === 'cylinder' ? obs.radius : obs.xyRadius;
    const yaw = obs.yaw || 0;
    const zLevels = [0.20, 0.34, 0.42, 0.52, 0.72, obs.topZ + 0.09, obs.topZ + 0.15, obs.topZ + 0.24];

    // Points directly above the obstacle
    for (const zAbove of [obs.topZ + 0.09, obs.topZ + 0.14, obs.topZ + 0.22]) {
      pushPos([ox, oy, zAbove]);
    }

    // 8-direction ring offsets around obstacle perimeter
    for (const extra of [0.13, 0.21, 0.31]) {
      const r = baseR + extra;
      for (let k = 0; k < 8; k++) {
        const ang = yaw + (k * Math.PI) / 4;
        const px = ox + r * Math.cos(ang);
        const py = oy + r * Math.sin(ang);
        for (const z of zLevels) {
          pushPos([px, py, z]);
        }
      }
    }
  }

  // 3. Polar arc grid around robot base covering inner, mid, and outer corridors
  const startAng = Math.atan2(startPos[1], startPos[0]);
  const goalAng = Math.atan2(goalPos[1], goalPos[0]);
  const arcAngles = new Set();
  for (let k = -7; k <= 7; k++) {
    arcAngles.add((k * Math.PI) / 7);
  }
  // Short and long angular interpolation between start and goal
  let dAng = goalAng - startAng;
  while (dAng > Math.PI) dAng -= 2 * Math.PI;
  while (dAng < -Math.PI) dAng += 2 * Math.PI;
  for (const frac of [0.25, 0.5, 0.75]) {
    arcAngles.add(startAng + dAng * frac);
    const longDelta = dAng >= 0 ? dAng - 2 * Math.PI : dAng + 2 * Math.PI;
    arcAngles.add(startAng + longDelta * frac);
  }

  for (const r of [0.20, 0.30, 0.42, 0.54, 0.66]) {
    for (const ang of arcAngles) {
      const px = r * Math.cos(ang);
      const py = r * Math.sin(ang);
      for (const z of [0.24, 0.42, 0.60, 0.78, 0.94]) {
        pushPos([px, py, z]);
      }
    }
  }

  // Deduplicate 3D positions within 45 mm
  const unique = [];
  for (const p of candidates) {
    const dup = unique.some(
      (u) =>
        Math.abs(u[0] - p[0]) < 0.045 &&
        Math.abs(u[1] - p[1]) < 0.045 &&
        Math.abs(u[2] - p[2]) < 0.045
    );
    if (!dup) unique.push(p);
  }
  return unique;
}

/**
 * Generate adaptive Halton workspace + joint-space samples for narrow/complex environments.
 */
function generateAdaptiveSamples(world, startJoints, goalJoints, yaw, countPoses = 160, countJoint = 140) {
  const ws = world.workspace || world.robotSpec.workspace;
  const jointsSpec = world.robotSpec.joints;
  const configs = [];

  // Deterministic Halton 3D workspace samples
  const yawChoices = [yaw, 0, Math.PI / 2, -Math.PI / 2];
  for (let i = 1; i <= countPoses; i++) {
    const r = 0.16 + halton(i, 2) * 0.58;
    const ang = -2.85 + halton(i, 3) * 5.7;
    const z = 0.08 + halton(i, 5) * 0.94;
    const pos = [r * Math.cos(ang), r * Math.sin(ang), z];
    if (!isPoseWithinWorkspace(pos, ws, world.robotSpec)) continue;
    const y = yawChoices[i % yawChoices.length];
    configs.push({ kind: 'pose', pose: { position: pos, yaw: y } });
  }

  // Deterministic Halton 6-DOF joint-space samples
  for (let i = 1; i <= countJoint; i++) {
    const q = [
      jointsSpec[0].min + halton(i + 200, 2) * (jointsSpec[0].max - jointsSpec[0].min),
      jointsSpec[1].min + halton(i + 200, 3) * (jointsSpec[1].max - jointsSpec[1].min),
      jointsSpec[2].min + halton(i + 200, 5) * (jointsSpec[2].max - jointsSpec[2].min),
      jointsSpec[3].min + halton(i + 200, 7) * (jointsSpec[3].max - jointsSpec[3].min),
      jointsSpec[4].min + halton(i + 200, 11) * (jointsSpec[4].max - jointsSpec[4].min),
      jointsSpec[5].min + halton(i + 200, 13) * (jointsSpec[5].max - jointsSpec[5].min),
    ];
    // Bias half of joint samples toward interpolation with random perturbation near start/goal
    if (i % 3 === 0 && goalJoints) {
      const alpha = halton(i, 17);
      for (let j = 0; j < 6; j++) {
        q[j] = startJoints[j] + (goalJoints[j] - startJoints[j]) * alpha + (halton(i + j * 13, 19) - 0.5) * 0.8;
        q[j] = Math.max(jointsSpec[j].min, Math.min(jointsSpec[j].max, q[j]));
      }
    }
    configs.push({ kind: 'joints', joints: q });
  }

  return configs;
}

/**
 * Convert candidate poses into collision-free, deduplicated joint configurations.
 */
function buildNodePool(tools, world, poseCandidates, seeds, yaw, { safetyMargin, maxNodes = 170 }) {
  const nodes = [];
  const addIfUniqueAndSafe = (q) => {
    if (nodes.length >= maxNodes) return;
    if (nodes.some((n) => maxJointDiff(n, q) < 0.14)) return;
    const col = checkConfigSafe(tools, q, { safetyMargin });
    if (col.safe) {
      nodes.push(q);
    }
  };

  for (const pos of poseCandidates) {
    if (nodes.length >= maxNodes) break;
    const pose = tools.createTopDownPose(pos, yaw);
    for (const seed of seeds) {
      const ik = tools.solveIK(pose, { seedJoints: seed });
      if (!ik?.ok || !ik.data?.allSolutions) continue;
      // Keep up to 4 distinct branches per seed (captures front/back & elbow-up/down)
      let addedForSeed = 0;
      for (const sol of ik.data.allSolutions) {
        if (addedForSeed >= 4) break;
        const before = nodes.length;
        addIfUniqueAndSafe(sol.joints);
        if (nodes.length > before) addedForSeed++;
      }
    }
  }
  return nodes;
}

/**
 * Compute combined objective cost for a multi-segment trajectory (duration + overhead + joint travel weight).
 */
function scoreJointTrajectory(startJoints, waypoints, robotSpec, speedScale = 1.0) {
  const overhead = robotSpec?.timing?.moveCommandOverhead ?? 0.15;
  let total = 0;
  let prev = startJoints;
  for (const q of waypoints) {
    const dur = estimateJointMoveDuration(prev, q, robotSpec, speedScale);
    const jd = jointDistance(prev, q);
    total += dur + overhead + 0.08 * jd;
    prev = q;
  }
  return total;
}

/**
 * Run Lazy A* on the given node set `[start, ...goals, ...intermediates]`.
 */
function runLazyAStar(tools, world, startJoints, goalConfigs, intermediateNodes, options) {
  const { safetyMargin = 0, speedScale = 1.0, maxEdgeChecks = 420 } = options;
  const robotSpec = world.robotSpec;
  const overhead = robotSpec?.timing?.moveCommandOverhead ?? 0.15;

  const allNodes = [startJoints, ...goalConfigs.map((g) => g.joints), ...intermediateNodes];
  const goalEndIdx = goalConfigs.length; // indices 1..goalEndIdx are goal nodes
  const n = allNodes.length;

  // Build deterministic k-NN adjacency
  const K = Math.min(18, n - 1);
  const adj = Array.from({ length: n }, () => []);

  for (let u = 0; u < n; u++) {
    const dists = [];
    for (let v = 0; v < n; v++) {
      if (u === v) continue;
      if (u === 0 && v <= goalEndIdx) continue; // direct start->goal checked separately
      const d = estimateJointMoveDuration(allNodes[u], allNodes[v], robotSpec, speedScale);
      const jd = jointDistance(allNodes[u], allNodes[v]);
      dists.push({ v, cost: d + overhead + jd * 0.08 });
    }
    dists.sort((a, b) => a.cost - b.cost || a.v - b.v);
    const chosen = dists.slice(0, K);
    // Always also include direct edges to goal nodes so the search can land directly when near
    if (u > goalEndIdx) {
      for (let g = 1; g <= goalEndIdx; g++) {
        if (!chosen.some((x) => x.v === g)) {
          const d = estimateJointMoveDuration(allNodes[u], allNodes[g], robotSpec, speedScale);
          const jd = jointDistance(allNodes[u], allNodes[g]);
          chosen.push({ v: g, cost: d + overhead + jd * 0.08 });
        }
      }
    }
    adj[u] = chosen;
  }

  const edgeCache = new Map();
  let edgeChecks = 0;
  const isEdgeSafe = (u, v) => {
    const a = u < v ? u : v;
    const b = u < v ? v : u;
    const key = `${a}:${b}`;
    if (edgeCache.has(key)) return edgeCache.get(key);
    if (edgeChecks >= maxEdgeChecks) return false;
    edgeChecks++;
    const safe = checkSegmentSafe(tools, allNodes[u], allNodes[v], { safetyMargin }).safe;
    edgeCache.set(key, safe);
    return safe;
  };

  const heuristic = (u) => {
    if (u >= 1 && u <= goalEndIdx) return 0;
    let minH = Infinity;
    for (let g = 1; g <= goalEndIdx; g++) {
      const d = estimateJointMoveDuration(allNodes[u], allNodes[g], robotSpec, speedScale);
      const jd = jointDistance(allNodes[u], allNodes[g]);
      const h = d + overhead + 0.08 * jd;
      if (h < minH) minH = h;
    }
    return minH;
  };

  const heap = new DeterministicMinHeap();
  const closedCost = new Float64Array(n).fill(Infinity);
  const cameFrom = new Int32Array(n).fill(-1);

  heap.push({ node: 0, parent: -1, g: 0, f: heuristic(0) });

  while (heap.size > 0) {
    const cur = heap.pop();
    const { node, parent, g } = cur;
    if (g >= closedCost[node] - 1e-9) continue;

    if (parent !== -1) {
      if (!isEdgeSafe(parent, node)) continue;
    }

    closedCost[node] = g;
    cameFrom[node] = parent;

    if (node >= 1 && node <= goalEndIdx) {
      // Reconstruct joint path excluding startJoints
      const idxPath = [];
      let p = node;
      while (p !== -1) {
        idxPath.push(p);
        p = cameFrom[p];
      }
      idxPath.reverse();
      return {
        ok: true,
        waypoints: idxPath.slice(1).map((idx) => allNodes[idx]),
        edgeChecks,
      };
    }

    for (const edge of adj[node]) {
      const v = edge.v;
      const a = node < v ? node : v;
      const b = node < v ? v : node;
      const cached = edgeCache.get(`${a}:${b}`);
      if (cached === false) continue;

      const ng = g + edge.cost;
      if (ng < closedCost[v] - 1e-9) {
        heap.push({ node: v, parent: node, g: ng, f: ng + heuristic(v) });
      }
    }
  }

  return { ok: false, edgeChecks };
}

/**
 * Deterministic shortcut pruning over a verified joint-space trajectory.
 */
export function shortcutJointPath(tools, startJoints, waypoints, { safetyMargin = 0 } = {}) {
  if (!waypoints || waypoints.length <= 1) return waypoints;
  const full = [startJoints, ...waypoints];
  let i = 0;
  while (i < full.length - 2) {
    let jumped = false;
    for (let j = full.length - 1; j >= i + 2; j--) {
      if (checkSegmentSafe(tools, full[i], full[j], { safetyMargin }).safe) {
        full.splice(i + 1, j - i - 1);
        jumped = true;
        break;
      }
    }
    if (!jumped) i++;
  }
  return full.slice(1);
}

/**
 * Publish Cartesian TCP waypoints for dashboard 3D visualization.
 */
export function publishPlannedPreview(tools, startJoints, waypoints) {
  if (!tools.setPlannedPath || !waypoints || waypoints.length === 0) return;
  const pts = [];
  const fk0 = tools.computeFK(startJoints);
  if (fk0?.ok) pts.push(fk0.data.tcp.position);
  for (const q of waypoints) {
    const fk = tools.computeFK(q);
    if (fk?.ok) pts.push(fk.data.tcp.position);
  }
  if (pts.length >= 2) tools.setPlannedPath(pts);
}

/**
 * Plan a complete collision-free joint-space trajectory from `startJoints` to `targetPose`.
 */
export function planCollisionFreePath(tools, world, startJoints, targetPose, options = {}) {
  const speedScale = options.speedScale ?? 1.0;
  const preferredMargin = options.safetyMargin ?? 0.005;
  const targetYaw = typeof targetPose.yaw === 'number' ? targetPose.yaw : 0;

  // 1. Solve all collision-free goal IK branches (must be valid with margin 0)
  const goalIK = solveCollisionFreeIK(tools, targetPose, startJoints, { safetyMargin: 0 });
  if (!goalIK.ok || goalIK.solutions.length === 0) {
    return {
      ok: false,
      code: goalIK.code || 'IK_FAILED',
      message: goalIK.message || 'No collision-free IK solution at target pose.',
    };
  }
  const goalConfigs = goalIK.solutions;

  // 2. Fast path: if the primary nearest IK branch is directly collision-free, take it immediately.
  //    If an alternate (shoulder/wrist-flipped) IK branch is directly collision-free, keep it as a
  //    baseline candidate and still compare against Stage A Lazy A* corridor routes so we do not
  //    accept a high-delta-q flip when a smooth mid-corridor route is cheaper.
  const primaryDirect = checkSegmentSafe(tools, startJoints, goalConfigs[0].joints, { safetyMargin: 0 });
  if (primaryDirect.safe) {
    const waypoints = [goalConfigs[0].joints];
    publishPlannedPreview(tools, startJoints, waypoints);
    return {
      ok: true,
      code: 'OK',
      strategy: 'direct-primary',
      waypoints,
      targetJoints: goalConfigs[0].joints,
      minClearance: primaryDirect.minClearance,
    };
  }

  let bestAltDirect = null;
  for (let idx = 1; idx < goalConfigs.length; idx++) {
    const g = goalConfigs[idx];
    const seg = checkSegmentSafe(tools, startJoints, g.joints, { safetyMargin: 0 });
    if (seg.safe) {
      const score = scoreJointTrajectory(startJoints, [g.joints], world.robotSpec, speedScale);
      if (!bestAltDirect || score < bestAltDirect.score) {
        bestAltDirect = {
          waypoints: [g.joints],
          targetJoints: g.joints,
          minClearance: seg.minClearance,
          score,
        };
      }
    }
  }

  // 3. Stage A: Structured + obstacle-aware roadmap + Lazy A*
  const startFk = tools.computeFK(startJoints);
  const startPos = startFk?.ok ? startFk.data.tcp.position : [0.38, 0, 0.6];
  const goalPos = targetPose.position;
  const poseCandidates = generateStructuredPoseCandidates(world, startPos, goalPos);
  const seeds = [startJoints, goalConfigs[0].joints];
  if (goalConfigs.length > 1) seeds.push(goalConfigs[1].joints);

  for (const margin of preferredMargin > 0 ? [preferredMargin, 0] : [0]) {
    const intermediateNodes = buildNodePool(tools, world, poseCandidates, seeds, targetYaw, {
      safetyMargin: margin,
      maxNodes: 170,
    });
    const search = runLazyAStar(tools, world, startJoints, goalConfigs, intermediateNodes, {
      safetyMargin: margin,
      speedScale,
    });
    if (search.ok) {
      const smoothed = shortcutJointPath(tools, startJoints, search.waypoints, { safetyMargin: margin });
      const searchScore = scoreJointTrajectory(startJoints, smoothed, world.robotSpec, speedScale);
      if (bestAltDirect && bestAltDirect.score < searchScore) {
        publishPlannedPreview(tools, startJoints, bestAltDirect.waypoints);
        return {
          ok: true,
          code: 'OK',
          strategy: 'direct-alt-branch',
          waypoints: bestAltDirect.waypoints,
          targetJoints: bestAltDirect.targetJoints,
          minClearance: bestAltDirect.minClearance,
        };
      }
      publishPlannedPreview(tools, startJoints, smoothed);
      return {
        ok: true,
        code: 'OK',
        strategy: margin > 0 ? 'structured-astar-margin' : 'structured-astar',
        waypoints: smoothed,
        targetJoints: smoothed[smoothed.length - 1],
      };
    }
  }

  if (bestAltDirect) {
    publishPlannedPreview(tools, startJoints, bestAltDirect.waypoints);
    return {
      ok: true,
      code: 'OK',
      strategy: 'direct-alt-branch',
      waypoints: bestAltDirect.waypoints,
      targetJoints: bestAltDirect.targetJoints,
      minClearance: bestAltDirect.minClearance,
    };
  }

  // 4. Stage B: Adaptive Halton workspace + joint-space expansion (safetyMargin=0)
  const intermediateNodes = buildNodePool(tools, world, poseCandidates, seeds, targetYaw, {
    safetyMargin: 0,
    maxNodes: 140,
  });
  const adaptive = generateAdaptiveSamples(world, startJoints, goalConfigs[0].joints, targetYaw);
  for (const item of adaptive) {
    if (intermediateNodes.length >= 290) break;
    if (item.kind === 'pose') {
      const ik = tools.solveIK(tools.createTopDownPose(item.pose.position, item.pose.yaw), {
        seedJoints: startJoints,
      });
      if (ik?.ok && ik.data?.allSolutions) {
        for (const sol of ik.data.allSolutions.slice(0, 2)) {
          if (!intermediateNodes.some((n) => maxJointDiff(n, sol.joints) < 0.14)) {
            if (checkConfigSafe(tools, sol.joints, { safetyMargin: 0 }).safe) {
              intermediateNodes.push(sol.joints);
              break;
            }
          }
        }
      }
    } else if (item.kind === 'joints') {
      if (!intermediateNodes.some((n) => maxJointDiff(n, item.joints) < 0.16)) {
        if (checkConfigSafe(tools, item.joints, { safetyMargin: 0 }).safe) {
          intermediateNodes.push(item.joints);
        }
      }
    }
  }

  const adaptiveSearch = runLazyAStar(tools, world, startJoints, goalConfigs, intermediateNodes, {
    safetyMargin: 0,
    speedScale,
    maxEdgeChecks: 650,
  });
  if (adaptiveSearch.ok) {
    const smoothed = shortcutJointPath(tools, startJoints, adaptiveSearch.waypoints, { safetyMargin: 0 });
    publishPlannedPreview(tools, startJoints, smoothed);
    return {
      ok: true,
      code: 'OK',
      strategy: 'adaptive-astar',
      waypoints: smoothed,
      targetJoints: smoothed[smoothed.length - 1],
    };
  }

  return {
    ok: false,
    code: 'NO_COLLISION_FREE_PATH',
    message: `Unable to find collision-free trajectory from [${startPos.map((v) => v.toFixed(2)).join(', ')}] to [${goalPos.map((v) => v.toFixed(2)).join(', ')}].`,
  };
}

/**
 * Plan a short, near-vertical Cartesian approach or retract (e.g., preGrasp -> grasp,
 * grasp -> lift, prePlace -> release, release -> retract).
 * Prefers a single swept-safe joint move when Cartesian deviation is tiny, otherwise
 * subdivides into pre-validated linear Cartesian joint waypoints.
 */
export function planShortVerticalMove(tools, startJoints, targetPos, yaw, { safetyMargin = 0 } = {}) {
  const startFk = tools.computeFK(startJoints);
  if (!startFk?.ok) {
    return { ok: false, code: 'FK_FAILED', message: 'Failed to compute start FK.' };
  }
  const startPos = startFk.data.tcp.position;
  const targetPose = tools.createTopDownPose(targetPos, yaw);

  // First try linear Cartesian waypoints seeded continuously from startJoints
  const linear = validateLinearCartesianWaypoints(tools, startJoints, startPos, targetPos, yaw, {
    stepSize: 0.025,
    safetyMargin,
  });
  if (linear.ok) {
    // Shortcut into minimal verified segments (often collapses to 1 direct moveJoints!)
    const compressed = shortcutJointPath(tools, startJoints, linear.jointWaypoints, { safetyMargin });
    return {
      ok: true,
      code: 'OK',
      waypoints: compressed,
      targetJoints: compressed[compressed.length - 1],
      minClearance: linear.minClearance,
    };
  }

  // Fallback: check direct IK branch if linear path hit a kinematic boundary
  const ik = solveCollisionFreeIK(tools, targetPose, startJoints, { safetyMargin });
  if (ik.ok) {
    for (const sol of ik.solutions) {
      const seg = checkSegmentSafe(tools, startJoints, sol.joints, { safetyMargin });
      if (seg.safe) {
        return {
          ok: true,
          code: 'OK',
          waypoints: [sol.joints],
          targetJoints: sol.joints,
          minClearance: seg.minClearance,
        };
      }
    }
  }

  return {
    ok: false,
    code: linear.code || 'COLLISION_DETECTED',
    message: linear.message || 'Short vertical move is blocked or unreachable.',
  };
}
