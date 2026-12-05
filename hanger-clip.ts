/*
 * hanger-clip task entry point.
 *
 * Run with the project toolchain, for example:
 *
 *   npx esbuild hanger-clip.ts --bundle --platform=node --format=cjs | node
 *
 * or, after building the core bundle, with the plain Node script:
 *
 *   node hanger-clip.cjs
 *
 * It builds the spreader + two containers scene, runs the dt = 1/60 beats,
 * writes the beat-30 handover sheet to ./handover.json, checks it against
 * src/serializer/schema.json with Ajv, reopens it and continues to beat 60,
 * and finally checks the dt = 1/30 beat-30 value. Exit code is non-zero if
 * any oracle check fails.
 */

import path from "node:path";

import { executeHangerClip, formatReport } from "./src/hanger-clip/scenario";

const outPath = process.argv[2]
  ? path.resolve(process.argv[2])
  : path.resolve(process.cwd(), "handover.json");

const report = executeHangerClip(outPath);
// eslint-disable-next-line no-console
console.log(formatReport(report));

if (!report.ok) {
  process.exitCode = 1;
}
