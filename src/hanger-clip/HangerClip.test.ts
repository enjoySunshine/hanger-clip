/*
 * Acceptance tests for the hanger-clip (吊具扣箱) task.
 *
 * Every number in this file is the oracle given in the task statement. The
 * main workflow also writes the beat-30 handover sheet to `<repo>/handover.json`,
 * checks it with the same Ajv schema step as
 * `src/serializer/__test__/Validator.test.ts`, reopens it, and continues to
 * beat 60.
 */
import { existsSync, readFileSync } from "node:fs";
import { fileURLToPath } from "node:url";
import path from "node:path";

import Ajv from "ajv";
import { describe, it, expect } from "vitest";

import { Vec2 } from "../common/Vec2";
import { BoxShape } from "../collision/shape/BoxShape";
import { Body } from "../dynamics/Body";
import { World } from "../dynamics/World";
import { Serializer } from "../serializer/index";
import schema from "../serializer/schema.json";
import { LatchJoint } from "../dynamics/joint/LatchJoint";

import {
  DT_30,
  DT_60,
  EXPECTED_MASS,
  HANDOVER_BEAT,
  createHangerScene,
  executeHangerClip,
  formatReport,
  snapshotScene,
  stepBeats,
  validateHandoverJson,
} from "./scenario";

const repoRoot = path.resolve(path.dirname(fileURLToPath(import.meta.url)), "../..");
const HANDOVER_PATH = path.join(repoRoot, "handover.json");

const closeTo = (actual: number, expected: number, eps = 1e-12) =>
  expect(Math.abs(actual - expected)).toBeLessThanOrEqual(eps);

describe("hanger-clip: latched container follows the spreader exactly", () => {
  it("matches every dt=1/60 oracle at beats 1, 30 and 60", () => {
    const scene = createHangerScene();

    stepBeats(scene, 1, DT_60);
    const b1 = snapshotScene(1, DT_60, scene);
    expect(b1.spreader.x).toBe(0.025);
    expect(b1.clipped.x).toBe(0.025);
    expect(b1.clipped.y).toBe(3.4);
    expect(b1.clipped.vx).toBe(1.5);
    expect(b1.clipped.vy).toBe(0);
    expect(b1.clipped.angle).toBe(0);
    expect(b1.loose.x).toBe(5);
    closeTo(b1.loose.y, 3.397222222222222);
    closeTo(b1.loose.vy, -0.1666666666666667);

    stepBeats(scene, 29, DT_60); // beat 30
    const b30 = snapshotScene(30, DT_60, scene);
    closeTo(b30.spreader.x, 0.7500000000000003, 0);
    closeTo(b30.clipped.x, 0.7500000000000003, 0);
    expect(b30.clipped.x).toBe(b30.spreader.x);
    expect(b30.clipped.y).toBe(3.4);
    expect(b30.clipped.vx).toBe(1.5);
    expect(b30.clipped.vy).toBe(0);
    expect(b30.clipped.angle).toBe(0);
    expect(b30.loose.x).toBe(5);
    closeTo(b30.loose.y, 2.108333333333336);
    expect(b30.loose.vy).toBe(-5);

    stepBeats(scene, 30, DT_60); // beat 60
    const b60 = snapshotScene(60, DT_60, scene);
    closeTo(b60.spreader.x, 1.499999999999999);
    closeTo(b60.clipped.x, 1.499999999999999);
    expect(b60.clipped.x).toBe(b60.spreader.x);
    expect(b60.spreader.y).toBe(4);
    expect(b60.clipped.y).toBe(3.4);
    expect(b60.clipped.vx).toBe(1.5);
    expect(b60.clipped.vy).toBe(0);
    expect(b60.clipped.angle).toBe(0);
    expect(b60.loose.x).toBe(5);
    closeTo(b60.loose.y, -1.683333333333332);
    expect(b60.loose.vy).toBe(-9.999999999999998);
    expect(b60.clipped.mass).toBeCloseTo(EXPECTED_MASS, 12);
    expect(b60.loose.mass).toBeCloseTo(EXPECTED_MASS, 12);
  });

  it("keeps the unclipped container falling on its own and never carried", () => {
    const scene = createHangerScene();
    stepBeats(scene, 60, DT_60);
    const s = snapshotScene(60, DT_60, scene);
    expect(s.loose.x).toBe(5);
    closeTo(s.loose.y, -1.683333333333332);
    expect(s.loose.vy).toBe(-9.999999999999998);
    // The latch must not exert any horizontal influence on the loose box.
    expect(s.loose.vx).toBe(0);
  });

  it("with dt = 1/30 the beat-30 latch position is 1.500000000000001", () => {
    const scene = createHangerScene();
    stepBeats(scene, HANDOVER_BEAT, DT_30);
    const s = snapshotScene(HANDOVER_BEAT, DT_30, scene);
    closeTo(s.clipped.x, 1.500000000000001);
    expect(s.clipped.x).toBe(s.spreader.x);
    expect(s.clipped.y).toBe(3.4);
    expect(s.clipped.vx).toBe(1.5);
    expect(s.clipped.vy).toBe(0);
    // The speed is unchanged; only the distance per beat changes.
    expect(scene.spreader.getLinearVelocity().x).toBe(1.5);
  });
});

describe("hanger-clip: handover sheet with the latch relation", () => {
  it("runs the full write -> schema check -> reopen -> continue workflow and writes handover.json", () => {
    const report = executeHangerClip(HANDOVER_PATH);
    if (!report.ok) {
      console.log("\n" + formatReport(report));
    }
    expect(report.ok, formatReport(report)).toBe(true);

    // The artifact really exists on disk and is the beat-30 sheet.
    expect(existsSync(HANDOVER_PATH)).toBe(true);
    const onDisk = JSON.parse(readFileSync(HANDOVER_PATH, "utf8"));
    expect(Array.isArray(onDisk)).toBe(true);
    expect(onDisk.length).toBe(report.handover?.recordCount);
  });

  it("is accepted by the original Ajv archive-format check with the latch record", () => {
    const json = JSON.parse(readFileSync(HANDOVER_PATH, "utf8"));
    const ajv = new Ajv({ allErrors: true });
    const validate = ajv.compile(schema as any);
    const valid = validate(json);
    expect(valid, JSON.stringify(validate.errors, null, 2)).toBe(true);

    const check = validateHandoverJson(json);
    expect(check.valid).toBe(true);
    expect(check.latchRecord).not.toBeNull();
    expect(check.latchRecord.type).toBe("latch-joint");
    expect(check.latchRecord.offset).toEqual({ x: 0, y: -0.6 });
    expect(check.latchRecord.bodyA.refType).toBe("Body");
    expect(check.latchRecord.bodyB.refType).toBe("Body");
    // No remarks anywhere on the spreader, boxes or sheet.
    expect(check.hasNoRemarks).toBe(true);
    expect(JSON.stringify(json)).not.toMatch(/userData|备注|remark|note/i);
  });

  it("reopens the sheet with Serializer.fromJson and continues to the beat-60 oracle", () => {
    const json = JSON.parse(readFileSync(HANDOVER_PATH, "utf8"));
    const world = Serializer.fromJson(json) as World;

    let latch: LatchJoint | null = null;
    for (let j = world.getJointList(); j; j = j.getNext()) {
      if (j instanceof LatchJoint) {
        latch = j;
      }
    }
    expect(latch).not.toBeNull();
    expect(latch!.getOffset().x).toBe(0);
    expect(latch!.getOffset().y).toBe(-0.6);

    const spreader = latch!.getBodyA();
    const clipped = latch!.getBodyB();
    let loose: Body | null = null;
    for (let b = world.getBodyList(); b; b = b.getNext()) {
      if (b !== spreader && b !== clipped) {
        loose = b;
      }
    }
    expect(loose).not.toBeNull();

    // Beat-30 state restored from the sheet.
    expect(spreader.getPosition().x).toBe(0.7500000000000003);
    expect(clipped.getPosition().y).toBe(3.4);
    expect(clipped.getMass()).toBeCloseTo(EXPECTED_MASS, 12);
    expect(loose!.getMass()).toBeCloseTo(EXPECTED_MASS, 12);

    // Walk beats 31..60 on the reopened world.
    for (let i = 0; i < 30; i += 1) {
      world.step(DT_60, 8, 3);
    }

    expect(spreader.getPosition().y).toBe(4);
    closeTo(spreader.getPosition().x, 1.499999999999999);
    closeTo(clipped.getPosition().x, 1.499999999999999);
    expect(clipped.getPosition().x).toBe(spreader.getPosition().x);
    expect(clipped.getPosition().y).toBe(3.4);
    expect(clipped.getLinearVelocity().x).toBe(1.5);
    expect(clipped.getLinearVelocity().y).toBe(0);
    expect(clipped.getAngle()).toBe(0);
    expect(clipped.getMass()).toBeCloseTo(EXPECTED_MASS, 12);

    expect(loose!.getPosition().x).toBe(5);
    closeTo(loose!.getPosition().y, -1.683333333333332);
    expect(loose!.getLinearVelocity().y).toBe(-9.999999999999998);
    expect(loose!.getMass()).toBeCloseTo(EXPECTED_MASS, 12);
  });

  it("round-trips a minimal latch world through Serializer.toJson/fromJson", () => {
    const world = new World({ gravity: new Vec2(0, -10) });
    const carrier = world.createBody({ type: "kinematic", position: new Vec2(0, 4) });
    carrier.createFixture(new BoxShape(0.2, 0.1), { density: 1, friction: 0 });
    carrier.setLinearVelocity(new Vec2(1.5, 0));
    const box = world.createBody({ type: "dynamic", position: new Vec2(0, 3.4) });
    box.createFixture(new BoxShape(0.3, 0.3), { density: 1, friction: 0 });
    world.createJoint(new LatchJoint({ bodyA: carrier, bodyB: box, offset: new Vec2(0, -0.6) }));

    const json = Serializer.toJson(world);
    expect(validateHandoverJson(json).valid).toBe(true);

    const restored = Serializer.fromJson(json);
    let restoredLatch: LatchJoint | null = null;
    for (let j = restored.getJointList(); j; j = j.getNext()) {
      if (j instanceof LatchJoint) restoredLatch = j;
    }
    expect(restoredLatch).not.toBeNull();
    restored.step(DT_60, 8, 3);
    const rb = restoredLatch!.getBodyB();
    expect(rb.getPosition().y).toBe(3.4);
    expect(rb.getPosition().x).toBe(0.025);
    expect(rb.getLinearVelocity().x).toBe(1.5);
  });
});
