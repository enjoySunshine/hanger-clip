/*
 * hanger-clip task scenario.
 *
 * The spreader (吊具) is a kinematic rigid body marching horizontally at
 * 1.5 m/s. The clipped container (箱子) is a dynamic body with mass 0.36 that
 * is held by a LatchJoint (扣住关系) at a fixed offset of (0, -0.6) from the
 * spreader center, so it follows horizontally and never falls. A second,
 * unclipped container at x = 5 is a ordinary dynamic body and free-falls under
 * gravity 10.
 *
 * At beat 30 (dt = 1/60) the spreader and both containers are written into a
 * handover sheet (交接单) as a planck serializer archive that also carries the
 * latch relation. The sheet is checked against `src/serializer/schema.json`
 * (the original archive-format check, via Ajv), reopened with
 * `Serializer.fromJson`, and the simulation is continued to beat 60.
 */

import { readFileSync, writeFileSync } from "node:fs";
import Ajv from "ajv";

import { World } from "../dynamics/World";
import { Body } from "../dynamics/Body";
import { Vec2 } from "../common/Vec2";
import { BoxShape } from "../collision/shape/BoxShape";
import { Serializer } from "../serializer/index";
import { LatchJoint } from "../dynamics/joint/LatchJoint";
// The schema is the same archive format the serializer validator test uses.
import schema from "../serializer/schema.json";

/** One beat is 1/60 s in the main run. */
export const DT_60 = 1 / 60;
/** The alternate beat length used by the timestep check. */
export const DT_30 = 1 / 30;

export const GRAVITY_Y = -10;
export const SPREADER_SPEED_X = 1.5;
export const SPREADER_START = { x: 0, y: 4 };
export const CLIPPED_START = { x: 0, y: 3.4 };
export const LOOSE_START = { x: 5, y: 3.4 };

/** Spreader half extents: half-width 0.2, half-height 0.1. */
export const SPREADER_HALF_WIDTH = 0.2;
export const SPREADER_HALF_HEIGHT = 0.1;
/** Both containers are 0.6 x 0.6 (half extents 0.3). */
export const BOX_HALF_EXTENT = 0.3;
export const DENSITY = 1;
export const FRICTION = 0;
/** density 1 * area (0.6 * 0.6) = 0.36. */
export const EXPECTED_MASS = 0.36;

/** The clip keeps the container center 0.6 directly below the spreader. */
export const LATCH_OFFSET = { x: 0, y: -0.6 } as const;

export const HANDOVER_BEAT = 30;
export const FINAL_BEAT = 60;

/** Tolerance for comparing against the task's printed decimal oracle values. */
export const ORACLE_EPS = 1e-12;

export interface HangerScene {
  world: World;
  spreader: Body;
  clipped: Body;
  loose: Body;
  latch: LatchJoint;
}

export interface BodySnapshot {
  x: number;
  y: number;
  angle: number;
  vx: number;
  vy: number;
  mass: number;
}

export interface SceneSnapshot {
  beat: number;
  dt: number;
  spreader: { x: number; y: number };
  clipped: BodySnapshot;
  loose: BodySnapshot;
  latchOffset: { x: number; y: number };
}

export interface Check {
  name: string;
  expected: number | boolean | string;
  actual: number | boolean | string;
  pass: boolean;
  diff?: number;
}

export interface HandoverValidation {
  valid: boolean;
  errors: unknown[] | null;
  /** Number of records (array slots) in the handover archive. */
  recordCount: number;
  /** The serialized latch-joint record found in the archive, if any. */
  latchRecord: any | null;
  /** True when the document text carries no remark/note/userData fields. */
  hasNoRemarks: boolean;
}

export interface WorkflowReport {
  ok: boolean;
  checks: Check[];
  live: Record<number, SceneSnapshot>;
  handoverBeat30: SceneSnapshot | null;
  reopenedBeat30: SceneSnapshot | null;
  afterHandoverBeat60: SceneSnapshot | null;
  timestep30: SceneSnapshot | null;
  handover: HandoverValidation | null;
  handoverPath: string | null;
}

/** Build the exact hanger-clip scene described in the task. */
export function createHangerScene(): HangerScene {
  const world = new World({ gravity: new Vec2(0, GRAVITY_Y) });

  // 吊具: kinematic rigid body, center (0, 4), half extents (0.2, 0.1),
  // horizontal velocity 1.5, vertical velocity 0. It does not receive gravity.
  const spreader = world.createBody({
    type: "kinematic",
    position: new Vec2(SPREADER_START.x, SPREADER_START.y),
    linearVelocity: new Vec2(SPREADER_SPEED_X, 0),
  });
  spreader.createFixture(new BoxShape(SPREADER_HALF_WIDTH, SPREADER_HALF_HEIGHT), {
    density: DENSITY,
    friction: FRICTION,
  });

  // 被扣住的箱子: dynamic, center (0, 3.4), 0.6x0.6, density 1 -> mass 0.36,
  // friction 0.
  const clipped = world.createBody({
    type: "dynamic",
    position: new Vec2(CLIPPED_START.x, CLIPPED_START.y),
  });
  clipped.createFixture(new BoxShape(BOX_HALF_EXTENT, BOX_HALF_EXTENT), {
    density: DENSITY,
    friction: FRICTION,
  });

  // 没扣上的箱子: identical, at x = 5, free to fall and never carried.
  const loose = world.createBody({
    type: "dynamic",
    position: new Vec2(LOOSE_START.x, LOOSE_START.y),
  });
  loose.createFixture(new BoxShape(BOX_HALF_EXTENT, BOX_HALF_EXTENT), {
    density: DENSITY,
    friction: FRICTION,
  });

  // 扣住关系: the hard latch from the spreader to the clipped container at
  // offset (0, -0.6). No userData / remarks are attached to anything.
  const latch = new LatchJoint({
    bodyA: spreader,
    bodyB: clipped,
    offset: new Vec2(LATCH_OFFSET.x, LATCH_OFFSET.y),
  });
  world.createJoint(latch);

  return { world, spreader, clipped, loose, latch };
}

/** Advance the scene by `count` beats of `dt` with the engine's default iterations. */
export function stepBeats(scene: HangerScene, count: number, dt: number = DT_60): void {
  for (let i = 0; i < count; i += 1) {
    scene.world.step(dt, 8, 3);
  }
}

function bodySnapshot(body: Body): BodySnapshot {
  const p = body.getPosition();
  const v = body.getLinearVelocity();
  return {
    x: p.x,
    y: p.y,
    angle: body.getAngle(),
    vx: v.x,
    vy: v.y,
    mass: body.getMass(),
  };
}

/** Capture the observable state at a given beat (beat counts from 1). */
export function snapshotScene(beat: number, dt: number, scene: HangerScene): SceneSnapshot {
  return {
    beat,
    dt,
    spreader: { x: scene.spreader.getPosition().x, y: scene.spreader.getPosition().y },
    clipped: bodySnapshot(scene.clipped),
    loose: bodySnapshot(scene.loose),
    latchOffset: { x: scene.latch.getOffset().x, y: scene.latch.getOffset().y },
  };
}

function numberCheck(checks: Check[], name: string, actual: number, expected: number, eps: number = ORACLE_EPS): void {
  const diff = actual - expected;
  checks.push({
    name,
    expected,
    actual,
    diff,
    pass: Number.isFinite(actual) && Math.abs(diff) <= eps,
  });
}

function exactCheck(
  checks: Check[],
  name: string,
  actual: number | boolean | string,
  expected: number | boolean | string,
): void {
  checks.push({ name, expected, actual, pass: actual === expected });
}

/** The task's printed oracle values, keyed by beat. */
export const ORACLE = {
  dt60: {
    1: {
      spreaderX: 0.025,
      clippedX: 0.025,
      clippedY: 3.4,
      clippedVx: 1.5,
      clippedVy: 0,
      clippedAngle: 0,
      looseX: 5,
      looseY: 3.397222222222222,
      looseVy: -0.1666666666666667,
    },
    30: {
      spreaderX: 0.7500000000000003,
      clippedX: 0.7500000000000003,
      clippedY: 3.4,
      clippedVx: 1.5,
      clippedVy: 0,
      clippedAngle: 0,
      looseX: 5,
      looseY: 2.108333333333336,
      looseVy: -5,
    },
    60: {
      spreaderX: 1.499999999999999,
      spreaderY: 4,
      clippedX: 1.499999999999999,
      clippedY: 3.4,
      clippedVx: 1.5,
      clippedVy: 0,
      clippedAngle: 0,
      looseX: 5,
      looseY: -1.683333333333332,
      looseVy: -9.999999999999998,
      mass: EXPECTED_MASS,
    },
  },
  dt30Beat30: {
    clippedX: 1.500000000000001,
    clippedY: 3.4,
    clippedVx: 1.5,
    clippedVy: 0,
  },
} as const;

/** Check one dt=1/60 snapshot against the corresponding oracle beat. */
export function checkDt60Snapshot(checks: Check[], snap: SceneSnapshot, beat: 1 | 30 | 60): void {
  const o = ORACLE.dt60[beat];
  numberCheck(checks, `beat${beat} spreader.x`, snap.spreader.x, o.spreaderX);
  numberCheck(checks, `beat${beat} clipped.x`, snap.clipped.x, o.clippedX);
  numberCheck(checks, `beat${beat} clipped.y`, snap.clipped.y, o.clippedY);
  numberCheck(checks, `beat${beat} clipped.vx`, snap.clipped.vx, o.clippedVx);
  numberCheck(checks, `beat${beat} clipped.vy`, snap.clipped.vy, o.clippedVy);
  numberCheck(checks, `beat${beat} clipped.angle`, snap.clipped.angle, o.clippedAngle, 0);
  numberCheck(checks, `beat${beat} loose.x`, snap.loose.x, o.looseX, 0);
  numberCheck(checks, `beat${beat} loose.y`, snap.loose.y, o.looseY);
  numberCheck(checks, `beat${beat} loose.vy`, snap.loose.vy, o.looseVy);

  // Structural invariants of the latch definition: exact lock-step and the
  // fixed 0.6 vertical offset, not merely close to it.
  exactCheck(checks, `beat${beat} clipped.x == spreader.x (bit-exact lock)`, snap.clipped.x, snap.spreader.x);
  exactCheck(checks, `beat${beat} clipped.y == 3.4 (stays at clip height)`, snap.clipped.y, 3.4);
  exactCheck(checks, `beat${beat} clipped.vy == 0`, snap.clipped.vy, 0);
  exactCheck(checks, `beat${beat} clipped.angle == 0`, snap.clipped.angle, 0);
  numberCheck(checks, `beat${beat} latch offset.y == -0.6`, snap.latchOffset.y, LATCH_OFFSET.y, 0);

  if (beat === 60) {
    numberCheck(checks, `beat60 spreader.y stays 4`, snap.spreader.y, ORACLE.dt60[60].spreaderY, 0);
    numberCheck(checks, `beat60 clipped mass still 0.36`, snap.clipped.mass, EXPECTED_MASS);
    numberCheck(checks, `beat60 loose mass still 0.36`, snap.loose.mass, EXPECTED_MASS);
  }
}

/** Serialize the scene into the handover sheet (the planck archive array). */
export function buildHandoverJson(scene: HangerScene): any[] {
  return Serializer.toJson(scene.world) as any[];
}

/** Write the handover sheet to disk as pretty JSON. */
export function writeHandoverFile(path: string, scene: HangerScene): { json: any[]; text: string } {
  const json = buildHandoverJson(scene);
  const text = JSON.stringify(json, null, 2);
  writeFileSync(path, text, "utf8");
  return { json, text };
}

/** The original archive-format check: Ajv against src/serializer/schema.json. */
export function validateHandoverJson(json: unknown): HandoverValidation {
  const ajv = new Ajv({ allErrors: true });
  const validate = ajv.compile(schema as any);
  const valid = validate(json) as boolean;
  const records = Array.isArray(json) ? json : [];
  const latchRecord = records.find((r: any) => r && typeof r === "object" && r.type === LatchJoint.TYPE) ?? null;
  const text = JSON.stringify(json);
  // The engine never serializes userData/notes; assert the sheet carries none.
  const hasNoRemarks = !/"userData"|"note"|"notes"|"remark"|"remarks"|备注/.test(text);
  return {
    valid,
    errors: validate.errors ? (validate.errors as unknown[]) : null,
    recordCount: records.length,
    latchRecord,
    hasNoRemarks,
  };
}

/** Read a handover sheet from disk and reopen it as a live world. */
export function readHandoverFile(path: string): { json: any[]; world: World; scene: HangerScene } {
  const text = readFileSync(path, "utf8");
  const json = JSON.parse(text) as any[];
  const world = Serializer.fromJson(json) as World;

  let latch: LatchJoint | null = null;
  for (let j = world.getJointList(); j; j = j.getNext()) {
    if (j instanceof LatchJoint || j.getType() === LatchJoint.TYPE) {
      latch = j as LatchJoint;
      break;
    }
  }
  if (!latch) {
    throw new Error("Reopened handover does not contain the latch relation");
  }

  const spreader = latch.getBodyA();
  const clipped = latch.getBodyB();
  // The third body is the unclipped container at x = 5 at the moment of the
  // handover; identify it as the remaining dynamic body.
  let loose: Body | null = null;
  for (let b = world.getBodyList(); b; b = b.getNext()) {
    if (b !== spreader && b !== clipped) {
      loose = b;
      break;
    }
  }
  if (!loose) {
    throw new Error("Reopened handover is missing the unclipped container");
  }

  return { json, world, scene: { world, spreader, clipped, loose, latch } };
}

/**
 * Run the complete narrative workflow and return a machine-readable report:
 *
 * 1. live dt=1/60 run, snapshots at beats 1/30/60;
 * 2. a fresh run stopped at beat 30, handover written + schema-checked +
 *    reopened, then continued to beat 60 on the reopened world;
 * 3. the dt=1/30 variant checked at beat 30.
 *
 * `handoverPath` is where the beat-30 handover sheet is written.
 */
export function executeHangerClip(handoverPath: string): WorkflowReport {
  const checks: Check[] = [];
  const report: WorkflowReport = {
    ok: false,
    checks,
    live: {},
    handoverBeat30: null,
    reopenedBeat30: null,
    afterHandoverBeat60: null,
    timestep30: null,
    handover: null,
    handoverPath,
  };

  // ---- 1. Live reference run at dt = 1/60, beats 1..60 -------------------
  const live = createHangerScene();
  stepBeats(live, 1, DT_60);
  report.live[1] = snapshotScene(1, DT_60, live);
  checkDt60Snapshot(checks, report.live[1], 1);

  stepBeats(live, HANDOVER_BEAT - 1, DT_60); // now at beat 30
  report.live[30] = snapshotScene(30, DT_60, live);
  checkDt60Snapshot(checks, report.live[30], 30);

  stepBeats(live, FINAL_BEAT - HANDOVER_BEAT, DT_60); // now at beat 60
  report.live[60] = snapshotScene(60, DT_60, live);
  checkDt60Snapshot(checks, report.live[60], 60);

  // ---- 2. Beat-30 handover: write, format-check, reopen, continue -------
  const handed = createHangerScene();
  stepBeats(handed, HANDOVER_BEAT, DT_60);
  report.handoverBeat30 = snapshotScene(HANDOVER_BEAT, DT_60, handed);
  checkDt60Snapshot(checks, report.handoverBeat30, 30);

  const { json } = writeHandoverFile(handoverPath, handed);
  const validation = validateHandoverJson(json);
  report.handover = validation;
  exactCheck(checks, "handover passes the archive schema check", validation.valid, true);
  exactCheck(checks, "handover records the latch relation", validation.latchRecord !== null, true);
  exactCheck(checks, "handover carries no remarks/userData", validation.hasNoRemarks, true);
  if (!validation.valid) {
    checks.push({
      name: "schema errors",
      expected: "no errors",
      actual: JSON.stringify(validation.errors),
      pass: false,
    });
  }

  const reopened = readHandoverFile(handoverPath);
  report.reopenedBeat30 = snapshotScene(HANDOVER_BEAT, DT_60, reopened.scene);
  // The reopened state must be the same beat-30 state.
  numberCheck(checks, "reopened beat30 clipped.x", report.reopenedBeat30.clipped.x, report.handoverBeat30.clipped.x, 0);
  numberCheck(checks, "reopened beat30 loose.y", report.reopenedBeat30.loose.y, report.handoverBeat30.loose.y, 0);
  numberCheck(checks, "reopened beat30 clipped mass", report.reopenedBeat30.clipped.mass, EXPECTED_MASS);
  numberCheck(checks, "reopened beat30 loose mass", report.reopenedBeat30.loose.mass, EXPECTED_MASS);

  // Continue the reopened world from beat 30 to beat 60.
  stepBeats(reopened.scene, FINAL_BEAT - HANDOVER_BEAT, DT_60);
  report.afterHandoverBeat60 = snapshotScene(FINAL_BEAT, DT_60, reopened.scene);
  checkDt60Snapshot(checks, report.afterHandoverBeat60, 60);

  // ---- 3. Alternate beat length dt = 1/30, check at beat 30 --------------
  const coarse = createHangerScene();
  stepBeats(coarse, HANDOVER_BEAT, DT_30);
  report.timestep30 = snapshotScene(HANDOVER_BEAT, DT_30, coarse);
  const c30 = ORACLE.dt30Beat30;
  numberCheck(checks, "dt=1/30 beat30 clipped.x", report.timestep30.clipped.x, c30.clippedX);
  numberCheck(checks, "dt=1/30 beat30 clipped.y", report.timestep30.clipped.y, c30.clippedY);
  numberCheck(checks, "dt=1/30 beat30 clipped.vx", report.timestep30.clipped.vx, c30.clippedVx);
  numberCheck(checks, "dt=1/30 beat30 clipped.vy", report.timestep30.clipped.vy, c30.clippedVy);
  exactCheck(
    checks,
    "dt=1/30 beat30 clipped.x == spreader.x",
    report.timestep30.clipped.x,
    report.timestep30.spreader.x,
  );

  report.ok = checks.every((c) => c.pass);
  return report;
}

/** Format a report for the console CLI. */
export function formatReport(report: WorkflowReport): string {
  const lines: string[] = [];
  lines.push(`hanger-clip handover: ${report.handoverPath}`);
  lines.push(
    `schema check: ${report.handover?.valid ? "PASS" : "FAIL"} ` +
      `(records=${report.handover?.recordCount ?? 0}, latch=${report.handover?.latchRecord ? "yes" : "no"}, ` +
      `remarks=${report.handover?.hasNoRemarks ? "none" : "present"})`,
  );
  for (const c of report.checks) {
    if (c.pass) {
      continue;
    }
    lines.push(`  FAIL ${c.name}: expected ${String(c.expected)}, got ${String(c.actual)}`);
  }
  const s60 = report.afterHandoverBeat60;
  if (s60) {
    lines.push(
      `after reopen -> beat60: spreader=(${s60.spreader.x}, ${s60.spreader.y}) ` +
        `clipped=(${s60.clipped.x}, ${s60.clipped.y}, v=${s60.clipped.vx}, ${s60.clipped.vy}, a=${s60.clipped.angle}) ` +
        `loose=(${s60.loose.x}, ${s60.loose.y}, v=${s60.loose.vy}) mass=${s60.clipped.mass}`,
    );
  }
  const t30 = report.timestep30;
  if (t30) {
    lines.push(
      `dt=1/30 beat30: clipped.x=${t30.clipped.x} y=${t30.clipped.y} v=(${t30.clipped.vx}, ${t30.clipped.vy})`,
    );
  }
  lines.push(report.ok ? "ALL CHECKS PASSED" : `${report.checks.filter((c) => !c.pass).length} CHECK(S) FAILED`);
  return lines.join("\n");
}
