/*
 * Planck.js — hanger-clip task
 *
 * Copyright (c) Erin Catto, Ali Shakiba
 *
 * This source code is licensed under the MIT license found in the
 * LICENSE file in the root directory of this source tree.
 */

import { Joint, JointOpt, JointDef } from "../Joint";
import { Body } from "../Body";
import { Vec2, Vec2Value } from "../../common/Vec2";
import { Rot } from "../../common/Rot";
import { TimeStep } from "../Solver";

/**
 * The serialized type tag of a {@link LatchJoint}. The same string is used by
 * the serializer registry and by `src/serializer/schema.json`, so a handover
 * sheet that records a latch relationship passes the archive format check.
 */
export const LATCH_JOINT_TYPE = "latch-joint" as const;

/**
 * Definition for a {@link LatchJoint}.
 *
 * A latch is a hard kinematic clip: once bodyB (the container / 箱子) is
 * clipped onto bodyA (the spreader / 吊具), the center of bodyB stays at a
 * fixed offset from the center of bodyA and travels with it. The latched body
 * remains a fully dynamic body (it still has its density and mass), but the
 * clip never lets it fall on its own.
 */
export interface LatchJointOpt extends JointOpt {
  /**
   * Fixed offset from bodyA's origin (the spreader center) to bodyB's origin
   * (the container center), expressed in bodyA's local frame.
   *
   * Defaults to `{ x: 0, y: -0.6 }`: the container center is always exactly
   * 0.6 units directly below the spreader center.
   */
  offset?: Vec2Value;
}

/**
 * Definition for a {@link LatchJoint}. `bodyA` is the kinematic spreader and
 * `bodyB` is the dynamic container that has been clipped to it.
 */
export interface LatchJointDef extends JointDef, LatchJointOpt {}

/** @internal */
const DEFAULT_OFFSET: Vec2Value = { x: 0, y: -0.6 };

/**
 * A latch (扣住关系) is a rigid, one-sided clip between a kinematic carrier
 * (the spreader) and a dynamic payload (the container).
 *
 * Unlike a soft weld/joint solved by impulses, the latch enforces the exact
 * prescribed transform after every time step:
 *
 * - the payload center is hard-placed at `carrier center + R(carrier angle) *
 *   offset` during position solving;
 * - the payload velocity is hard-set to the carrier's rigid-body velocity at
 *   the payload center during velocity solving, so gravity accumulated on the
 *   dynamic payload is cancelled by the clip rather than by approximate
 *   impulses;
 * - the payload angle and angular velocity are locked to the carrier's.
 *
 * With the task's geometry (offset `(0, -0.6)`, carrier velocity `(1.5, 0)`,
 * zero angles) the latched container therefore marches horizontally in exact
 * lock-step with the spreader while its vertical coordinate stays `3.4`.
 */
export class LatchJoint extends Joint {
  static TYPE = LATCH_JOINT_TYPE;

  /** @internal */ m_type: "latch-joint";

  /** @internal Fixed offset from bodyA origin to bodyB origin, in bodyA local frame. */
  m_offset: Vec2;

  constructor(def: LatchJointDef);
  constructor(def: LatchJointOpt, bodyA: Body, bodyB: Body, offset?: Vec2Value);
  constructor(def: LatchJointDef | LatchJointOpt, bodyA?: Body, bodyB?: Body, offset?: Vec2Value) {
    super(def as JointDef, bodyA, bodyB);
    bodyA = this.m_bodyA;
    bodyB = this.m_bodyB;

    this.m_type = LATCH_JOINT_TYPE;

    const offsetValue =
      offset !== undefined
        ? offset
        : (def as LatchJointDef).offset !== undefined
          ? (def as LatchJointDef).offset
          : DEFAULT_OFFSET;
    this.m_offset = Vec2.clone(offsetValue);
  }

  /** The fixed clip offset (spreader center -> container center). */
  getOffset(): Vec2 {
    return this.m_offset;
  }

  /**
   * World-space offset from the spreader center to the clipped container center
   * for the current spreader angle.
   */
  private worldOffset(): Vec2 {
    const carrierAngle = this.m_bodyA.c_position.a;
    const qA = Rot.neo(carrierAngle);
    return Rot.mulVec2(qA, this.m_offset);
  }

  /** @hidden */
  _serialize(): object {
    return {
      type: this.m_type,
      bodyA: this.m_bodyA,
      bodyB: this.m_bodyB,
      collideConnected: this.m_collideConnected,
      offset: this.m_offset,
    };
  }

  /** @hidden */
  static _deserialize(data: any, world: any, restore: any): LatchJoint {
    const restored = { ...data };
    restored.bodyA = restore(Body, data.bodyA, world);
    restored.bodyB = restore(Body, data.bodyB, world);
    return new LatchJoint(restored as LatchJointDef);
  }

  /** @hidden */
  _reset(def: Partial<LatchJointDef>): void {
    if (def.offset !== undefined) {
      this.m_offset.set(def.offset);
    }
  }

  getAnchorA(): Vec2 {
    // The clip anchor on the spreader is the spreader center itself.
    return this.m_bodyA.getPosition();
  }

  getAnchorB(): Vec2 {
    // The clip anchor on the container is its center, which the latch keeps at
    // the prescribed offset.
    return this.m_bodyB.getPosition();
  }

  getReactionForce(_inv_dt: number): Vec2 {
    // The hard clip is enforced directly on the solver caches rather than
    // through accumulated impulses; report zero reaction.
    return Vec2.zero();
  }

  getReactionTorque(_inv_dt: number): number {
    return 0;
  }

  initVelocityConstraints(_step: TimeStep): void {
    // Nothing to prepare: the latch is a hard kinematic lock and does not use
    // impulse warm-starting.
  }

  solveVelocityConstraints(_step: TimeStep): void {
    const bodyA = this.m_bodyA;
    const bodyB = this.m_bodyB;

    const vA = bodyA.c_velocity.v;
    const wA = bodyA.c_velocity.w;
    const vB = bodyB.c_velocity.v;

    // Rigid velocity relation for a fixed attachment at world offset r:
    //   vB = vA + wA x r = (vA.x - wA*r.y, vA.y + wA*r.x)
    // This overwrites the gravity-integrated velocity of the dynamic payload,
    // so the clip alone carries it and it never accumulates fall speed.
    const r = this.worldOffset();
    vB.set(vA.x - wA * r.y, vA.y + wA * r.x);
    bodyB.c_velocity.w = wA;
  }

  solvePositionConstraints(_step: TimeStep): boolean {
    const bodyA = this.m_bodyA;
    const bodyB = this.m_bodyB;

    const cA = bodyA.c_position.c;
    const aA = bodyA.c_position.a;
    const cB = bodyB.c_position.c;

    // Hard placement: the container center is always exactly the spreader
    // center plus the rotated fixed offset, and the two frames share angle.
    const r = this.worldOffset();
    cB.set(cA.x + r.x, cA.y + r.y);
    bodyB.c_position.a = aA;

    // The latch error is zero by construction.
    return true;
  }
}
