/**
 * Adversarial & Boundary-Condition Verification Suite for ATLAS-6R Level 2.
 *
 * Run with: `node --test candidate/experiments/adversarial_tests.js`
 */

import test from 'node:test';
import assert from 'node:assert/strict';
import { SimulationEngine, DEFAULT_BASELINE_SCENARIO } from '../../packages/simulation-engine/index.js';
import { createRobotTools } from '../../packages/robot-tools/index.js';
import { runMission } from '../controller/missionController.js';
import * as blackBox from '../black-box/store.js';

function clone(obj) {
  return JSON.parse(JSON.stringify(obj));
}

test('Boundary: Unreachable target fails safely with zero collisions and violations', async () => {
  const sc = clone(DEFAULT_BASELINE_SCENARIO);
  sc.id = 'adv_unreachable';
  sc.objects[0].position = [1.35, 0.0, 0.08];
  const engine = new SimulationEngine(sc, { seed: 42 });
  const res = await runMission(createRobotTools(engine), { scenarioId: sc.id, seed: 42 });

  assert.equal(res.success, false);
  assert.equal(res.finalState, 'MISSION_FAILED');
  assert.equal(res.missionStatus.metrics.collisionCount, 0);
  assert.equal(res.missionStatus.metrics.constraintViolationCount, 0);
});

test('Boundary: Missing object fails safely at SCAN_ENVIRONMENT', async () => {
  const sc = clone(DEFAULT_BASELINE_SCENARIO);
  sc.id = 'adv_missing_obj';
  sc.objects = [];
  const engine = new SimulationEngine(sc, { seed: 42 });
  const res = await runMission(createRobotTools(engine), { scenarioId: sc.id, seed: 42 });

  assert.equal(res.success, false);
  assert.equal(res.finalState, 'MISSION_FAILED');
  assert.equal(res.error.code, 'OBJECT_NOT_FOUND');
  assert.equal(res.missionStatus.metrics.collisionCount, 0);
});

test('Boundary: Exhausted GRIPPER_SLIP_FAULT (>3 retries) terminates boundedly with zero collisions', async () => {
  const sc = clone(DEFAULT_BASELINE_SCENARIO);
  sc.id = 'adv_exhausted_slip';
  sc.faultInjection = { enabled: true, gripperSlipAttempts: 5 };
  const engine = new SimulationEngine(sc, { seed: 42 });
  const res = await runMission(createRobotTools(engine), { scenarioId: sc.id, seed: 42 });

  assert.equal(res.success, false);
  assert.equal(res.finalState, 'MISSION_FAILED');
  assert.equal(res.error.code, 'GRIPPER_SLIP_FAULT');
  assert.equal(res.missionStatus.metrics.collisionCount, 0);
  assert.equal(res.missionStatus.metrics.constraintViolationCount, 0);
  // 1 initial close + 3 bounded retries = 4 graspAttempts max
  assert.equal(res.gripper.graspAttempts, 4);
});

test('Boundary: Unexpected initially-closed gripper recovers cleanly in INITIALIZE', async () => {
  const sc = clone(DEFAULT_BASELINE_SCENARIO);
  sc.id = 'adv_closed_start';
  const engine = new SimulationEngine(sc, { seed: 42 });
  const tools = createRobotTools(engine);
  // Force gripper closed prior to mission start
  tools.closeGripper();
  assert.equal(tools.inspectGripper().data.state, 'closed');

  const res = await runMission(tools, { scenarioId: sc.id, seed: 42 });
  assert.equal(res.success, true);
  assert.equal(res.missionStatus.metrics.collisionCount, 0);
  assert.equal(res.missionStatus.metrics.constraintViolationCount, 0);
});

test('Boundary: Completely caged destination halts without collision', async () => {
  const sc = clone(DEFAULT_BASELINE_SCENARIO);
  sc.id = 'adv_caged_dest';
  sc.obstacles = [
    { id: 'cage_n', type: 'box', position: [0.46, 0.50, 0.45], size: [0.34, 0.06, 0.90], yaw: 0 },
    { id: 'cage_s', type: 'box', position: [0.46, 0.18, 0.45], size: [0.34, 0.06, 0.90], yaw: 0 },
    { id: 'cage_w', type: 'box', position: [0.30, 0.34, 0.45], size: [0.06, 0.34, 0.90], yaw: 0 },
    { id: 'cage_e', type: 'box', position: [0.62, 0.34, 0.45], size: [0.06, 0.34, 0.90], yaw: 0 },
    { id: 'cage_roof', type: 'box', position: [0.46, 0.34, 0.48], size: [0.34, 0.34, 0.08], yaw: 0 },
  ];
  const engine = new SimulationEngine(sc, { seed: 42 });
  const res = await runMission(createRobotTools(engine), { scenarioId: sc.id, seed: 42 });

  assert.equal(res.success, false);
  assert.equal(res.finalState, 'MISSION_FAILED');
  assert.equal(res.missionStatus.metrics.collisionCount, 0);
  assert.equal(res.missionStatus.metrics.constraintViolationCount, 0);
});

test('Determinism: Repeated clean-reset runs produce identical metrics', async () => {
  const runOnce = async () => {
    const engine = new SimulationEngine(DEFAULT_BASELINE_SCENARIO, { seed: 42 });
    return runMission(createRobotTools(engine), { scenarioId: 'baseline', seed: 42 });
  };
  const r1 = await runOnce();
  const r2 = await runOnce();
  assert.equal(r1.success, true);
  assert.equal(r2.success, true);
  assert.deepEqual(r1.missionStatus.metrics, r2.missionStatus.metrics);
  assert.deepEqual(r1.missionStatus.placementError, r2.missionStatus.placementError);
});

test('Black Box: Store separates verified vs outdated/false claims with citations', async () => {
  assert.equal(blackBox.BLACK_BOX_STATUS.implemented, true);
  const list = await blackBox.listEntries();
  assert.equal(list.ok, true);
  assert.ok(list.entries.length >= 10);

  const debunked = await blackBox.queryEntries({ kind: 'debunked_claim' });
  assert.equal(debunked.ok, true);
  assert.ok(debunked.count >= 3);

  const handover = await blackBox.exportHandover();
  assert.equal(handover.ok, true);
  const text = JSON.stringify(handover.summary);
  assert.ok(text.includes('MC-412'));
  assert.ok(text.includes('REC-02'));
  assert.ok(text.includes('REC-06'));
});
