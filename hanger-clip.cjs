#!/usr/bin/env node
/*
 * hanger-clip — plain Node acceptance runner for the 吊具扣箱 task.
 *
 * Uses the built core bundle (dist/planck.js, which includes the
 * LatchJoint / 扣住关系) and the repository's Ajv archive-format check
 * (src/serializer/schema.json).
 *
 *   node hanger-clip.cjs [handover-path]
 *
 * It performs exactly the workflow from the task statement:
 *   - dt = 1/60 run with the latched container locked 0.6 below the spreader
 *     and the unclipped container free-falling;
 *   - at beat 30 writes spreader + both containers + the latch relation into
 *     the handover sheet (handover.json), validates it against the archive
 *     schema, reopens it with Serializer.fromJson and continues to beat 60;
 *   - checks the dt = 1/30 beat-30 value (x = 1.500000000000001).
 * Exit code 0 only when every oracle check passes.
 */

"use strict";

const fs = require("node:fs");
const path = require("node:path");

const Ajv = require("ajv");
const planck = require("./dist/planck.js");
const schema = require("./src/serializer/schema.json");

const { World, Vec2, BoxShape, Serializer, LatchJoint } = planck;

const DT_60 = 1 / 60;
const DT_30 = 1 / 30;
const EPS = 1e-12;
const HANDOVER_PATH = process.argv[2]
  ? path.resolve(process.argv[2])
  : path.join(__dirname, "handover.json");

const failures = [];
let checks = 0;

function check(name, actual, expected, eps = EPS) {
  checks += 1;
  const pass =
    typeof expected === "number"
      ? Number.isFinite(actual) && Math.abs(actual - expected) <= eps
      : actual === expected;
  if (!pass) {
    failures.push(`${name}: expected ${String(expected)}, got ${String(actual)}`);
  }
  return pass;
}

function createScene() {
  const world = new World({ gravity: new Vec2(0, -10) });

  // 吊具: kinematic, center (0, 4), half extents (0.2, 0.1), vx 1.5, vy 0.
  const spreader = world.createBody({
    type: "kinematic",
    position: new Vec2(0, 4),
    linearVelocity: new Vec2(1.5, 0),
  });
  spreader.createFixture(new BoxShape(0.2, 0.1), { density: 1, friction: 0 });

  // 被扣住的箱子: dynamic, center (0, 3.4), 0.6 x 0.6, density 1 -> mass 0.36.
  const clipped = world.createBody({
    type: "dynamic",
    position: new Vec2(0, 3.4),
  });
  clipped.createFixture(new BoxShape(0.3, 0.3), { density: 1, friction: 0 });

  // 没扣上的箱子: same body at x = 5, free to fall.
  const loose = world.createBody({
    type: "dynamic",
    position: new Vec2(5, 3.4),
  });
  loose.createFixture(new BoxShape(0.3, 0.3), { density: 1, friction: 0 });

  // 扣住关系: clipped center always (spreader center) + (0, -0.6).
  const latch = new LatchJoint({
    bodyA: spreader,
    bodyB: clipped,
    offset: new Vec2(0, -0.6),
  });
  world.createJoint(latch);

  return { world, spreader, clipped, loose, latch };
}

function step(scene, beats, dt) {
  for (let i = 0; i < beats; i += 1) {
    scene.world.step(dt, 8, 3);
  }
}

function snap(scene) {
  const sp = scene.spreader.getPosition();
  const cp = scene.clipped.getPosition();
  const cv = scene.clipped.getLinearVelocity();
  const lp = scene.loose.getPosition();
  const lv = scene.loose.getLinearVelocity();
  return {
    spX: sp.x,
    spY: sp.y,
    clX: cp.x,
    clY: cp.y,
    clVx: cv.x,
    clVy: cv.y,
    clA: scene.clipped.getAngle(),
    clMass: scene.clipped.getMass(),
    loX: lp.x,
    loY: lp.y,
    loVy: lv.y,
    loVx: lv.x,
    loMass: scene.loose.getMass(),
  };
}

function assertDt60Oracle(label, s, beat) {
  if (beat === 1) {
    check(`${label} beat1 spreader.x`, s.spX, 0.025, 0);
    check(`${label} beat1 clipped.x`, s.clX, 0.025, 0);
    check(`${label} beat1 clipped.y`, s.clY, 3.4, 0);
    check(`${label} beat1 clipped.vx`, s.clVx, 1.5, 0);
    check(`${label} beat1 clipped.vy`, s.clVy, 0, 0);
    check(`${label} beat1 clipped.angle`, s.clA, 0, 0);
    check(`${label} beat1 loose.x`, s.loX, 5, 0);
    check(`${label} beat1 loose.y`, s.loY, 3.397222222222222);
    check(`${label} beat1 loose.vy`, s.loVy, -0.1666666666666667);
  } else if (beat === 30) {
    check(`${label} beat30 spreader.x`, s.spX, 0.7500000000000003, 0);
    check(`${label} beat30 clipped.x`, s.clX, 0.7500000000000003, 0);
    check(`${label} beat30 clipped.x == spreader.x`, s.clX, s.spX, 0);
    check(`${label} beat30 clipped.y`, s.clY, 3.4, 0);
    check(`${label} beat30 clipped.vx`, s.clVx, 1.5, 0);
    check(`${label} beat30 clipped.vy`, s.clVy, 0, 0);
    check(`${label} beat30 clipped.angle`, s.clA, 0, 0);
    check(`${label} beat30 loose.x`, s.loX, 5, 0);
    check(`${label} beat30 loose.y`, s.loY, 2.108333333333336);
    check(`${label} beat30 loose.vy`, s.loVy, -5);
  } else if (beat === 60) {
    check(`${label} beat60 spreader.x`, s.spX, 1.499999999999999);
    check(`${label} beat60 spreader.y`, s.spY, 4, 0);
    check(`${label} beat60 clipped.x`, s.clX, 1.499999999999999);
    check(`${label} beat60 clipped.x == spreader.x`, s.clX, s.spX, 0);
    check(`${label} beat60 clipped.y`, s.clY, 3.4, 0);
    check(`${label} beat60 clipped.vx`, s.clVx, 1.5, 0);
    check(`${label} beat60 clipped.vy`, s.clVy, 0, 0);
    check(`${label} beat60 clipped.angle`, s.clA, 0, 0);
    check(`${label} beat60 clipped mass`, s.clMass, 0.36);
    check(`${label} beat60 loose.x`, s.loX, 5, 0);
    check(`${label} beat60 loose.y`, s.loY, -1.683333333333332);
    check(`${label} beat60 loose.vy`, s.loVy, -9.999999999999998);
    check(`${label} beat60 loose.vx (not carried)`, s.loVx, 0, 0);
    check(`${label} beat60 loose mass`, s.loMass, 0.36);
  }
}

// ---- Run A: uninterrupted dt = 1/60 reference ---------------------------
const live = createScene();
step(live, 1, DT_60);
assertDt60Oracle("live", snap(live), 1);
step(live, 29, DT_60);
assertDt60Oracle("live", snap(live), 30);
step(live, 30, DT_60);
assertDt60Oracle("live", snap(live), 60);

// ---- Run B: beat-30 handover -> format check -> reopen -> beat 60 --------
const handed = createScene();
step(handed, 30, DT_60);
const beat30 = snap(handed);
assertDt60Oracle("handover-run", beat30, 30);

const json = Serializer.toJson(handed.world);
fs.writeFileSync(HANDOVER_PATH, JSON.stringify(json, null, 2), "utf8");

const ajv = new Ajv({ allErrors: true });
const validate = ajv.compile(schema);
const schemaValid = validate(json);
check("handover validates against src/serializer/schema.json", schemaValid, true, 0);
if (!schemaValid) {
  failures.push("schema errors: " + JSON.stringify(validate.errors, null, 2));
}

const latchRecord = Array.isArray(json)
  ? json.find((r) => r && typeof r === "object" && r.type === LatchJoint.TYPE)
  : null;
check("handover contains the latch-joint relation", !!latchRecord, true, 0);
check("latch offset is (0, -0.6)", !!(latchRecord && latchRecord.offset &&
  latchRecord.offset.x === 0 && latchRecord.offset.y === -0.6), true, 0);
check("latch references Body records", !!(latchRecord && latchRecord.bodyA &&
  latchRecord.bodyA.refType === "Body" && latchRecord.bodyB &&
  latchRecord.bodyB.refType === "Body"), true, 0);
const sheetText = fs.readFileSync(HANDOVER_PATH, "utf8");
check("handover has no remarks/userData", !/userData|备注|remark|note/i.test(sheetText), true, 0);

// Reopen the sheet from disk.
const reopenedJson = JSON.parse(fs.readFileSync(HANDOVER_PATH, "utf8"));
const reopenedWorld = Serializer.fromJson(reopenedJson);
let reopenedLatch = null;
for (let j = reopenedWorld.getJointList(); j; j = j.getNext()) {
  if (j instanceof LatchJoint || j.getType() === LatchJoint.TYPE) reopenedLatch = j;
}
check("reopened world restores the latch", !!reopenedLatch, true, 0);
const reopenedScene = {
  world: reopenedWorld,
  spreader: reopenedLatch.getBodyA(),
  clipped: reopenedLatch.getBodyB(),
  loose: null,
  latch: reopenedLatch,
};
for (let b = reopenedWorld.getBodyList(); b; b = b.getNext()) {
  if (b !== reopenedScene.spreader && b !== reopenedScene.clipped) reopenedScene.loose = b;
}
check("reopened world restores the unclipped container", !!reopenedScene.loose, true, 0);
check("reopened beat30 clipped.x", reopenedScene.clipped.getPosition().x, 0.7500000000000003, 0);
check("reopened beat30 clipped.y", reopenedScene.clipped.getPosition().y, 3.4, 0);
check("reopened beat30 clipped mass", reopenedScene.clipped.getMass(), 0.36);
check("reopened beat30 loose mass", reopenedScene.loose.getMass(), 0.36);

// Continue from beat 30 to beat 60 on the reopened world.
step(reopenedScene, 30, DT_60);
assertDt60Oracle("reopened", snap(reopenedScene), 60);

// ---- Run C: alternate beat length dt = 1/30, check at beat 30 ------------
const coarse = createScene();
step(coarse, 30, DT_30);
const c30 = snap(coarse);
check("dt=1/30 beat30 clipped.x", c30.clX, 1.500000000000001);
check("dt=1/30 beat30 clipped.x == spreader.x", c30.clX, c30.spX, 0);
check("dt=1/30 beat30 clipped.y", c30.clY, 3.4, 0);
check("dt=1/30 beat30 clipped.vx", c30.clVx, 1.5, 0);
check("dt=1/30 beat30 clipped.vy", c30.clVy, 0, 0);
check("dt=1/30 spreader speed unchanged", coarse.spreader.getLinearVelocity().x, 1.5, 0);

// ---- Report ---------------------------------------------------------------
const final60 = snap(reopenedScene);
console.log(`handover sheet: ${HANDOVER_PATH} (${json.length} records)`);
console.log(
  `beat60 after reopen: spreader=(${final60.spX}, ${final60.spY}) ` +
    `clipped=(${final60.clX}, ${final60.clY}, v=${final60.clVx}, ${final60.clVy}, a=${final60.clA}) ` +
    `loose=(${final60.loX}, ${final60.loY}, v=${final60.loVy}) mass=${final60.clMass}`,
);
console.log(`dt=1/30 beat30: clipped.x=${c30.clX} y=${c30.clY} v=(${c30.clVx}, ${c30.clVy})`);
console.log(`checks: ${checks - failures.length}/${checks} passed`);
if (failures.length) {
  console.error("FAILED:\n - " + failures.join("\n - "));
  process.exit(1);
}
console.log("ALL CHECKS PASSED");
