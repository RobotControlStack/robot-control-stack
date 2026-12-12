// Playwright global setup. Finds the Python the real-backend tests run the server with (tests/e2e/real, see
// helpers/backend.ts) and passes it to the workers as RCS_WEBXR_BACKEND_PYTHON (or the reason why there is none as
// RCS_WEBXR_BACKEND_UNAVAILABLE). Generates the large FR3 scene fixtures (not committed) with the Python exporter,
// once, into tests/fixtures/generated/: `fr3-duo` without mesh simplification (about 38 MB) and
// `fr3-duo-simplified` at the exporter's default triangle budget. Runs in one process before all workers. The
// exporter's mesh cache goes to generated/mesh_cache (RCS_WEBXR_MESH_CACHE), never to the home directory. If
// Python with rcs-core, mujoco and rcs_webxr is not available, it records why and the FR3 tests skip with that
// message.

import { createHash } from "node:crypto";
import { spawnSync } from "node:child_process";
import { existsSync, mkdirSync, readFileSync, rmSync, writeFileSync } from "node:fs";
import path from "node:path";
import { fileURLToPath } from "node:url";

const FIXTURES = path.resolve(path.dirname(fileURLToPath(import.meta.url)), "../fixtures");
export const GENERATOR = path.join(FIXTURES, "generate_scene_fixtures.py");
export const GENERATED = path.join(FIXTURES, "generated");
/** Written instead of the fixture when it cannot be generated; holds the reason. */
export const UNAVAILABLE = path.join(GENERATED, "fr3-duo.unavailable");
/** The exporter's cache of simplified meshes for the fixtures (ignored, like everything in generated/). */
export const MESH_CACHE = path.join(GENERATED, "mesh_cache");
/** The generated scenes. */
export const FR3_SCENES = ["fr3-duo", "fr3-duo-simplified"] as const;
const STAMP = path.join(GENERATED, ".generator-sha256");
/** Bump to regenerate the fixtures even if the generator did not change (e.g. after exporter changes). */
const FIXTURE_VERSION = "2";

/** Python candidates: $RCS_WEBXR_PYTHON, the repository's .venv (worktree root), python3 on PATH. */
function pythonCandidates(): string[] {
  const repoRoot = path.resolve(FIXTURES, "../../../../..");
  const out: string[] = [];
  if (process.env.RCS_WEBXR_PYTHON) out.push(process.env.RCS_WEBXR_PYTHON);
  out.push(path.join(repoRoot, ".venv", "bin", "python"), "python3");
  return out;
}

function findPython(): { python: string | null; tried: string[] } {
  const tried: string[] = [];
  for (const python of pythonCandidates()) {
    if (python.includes(path.sep) && !existsSync(python)) {
      tried.push(`${python} (missing)`);
      continue;
    }
    const probe = spawnSync(python, ["-c", "import mujoco, aiortc, rcs.envs.configs, rcs.operator.quest, rcs_webxr.scene, rcs_webxr.server"], {
      encoding: "utf-8",
      timeout: 120_000,
    });
    if (probe.status === 0) return { python, tried };
    tried.push(`${python} (${probe.error?.message ?? (probe.stderr.trim().split("\n").at(-1) ?? "failed")})`);
  }
  return { python: null, tried };
}

export default function globalSetup(): void {
  mkdirSync(GENERATED, { recursive: true });
  const found = findPython();
  if (found.python !== null) {
    process.env.RCS_WEBXR_BACKEND_PYTHON = found.python;
  } else {
    process.env.RCS_WEBXR_BACKEND_UNAVAILABLE = `no Python with rcs-core, mujoco, aiortc and rcs_webxr found; tried: ${found.tried.join("; ")}`;
  }
  const digest = createHash("sha256").update(FIXTURE_VERSION).update(readFileSync(GENERATOR)).digest("hex");
  const complete = FR3_SCENES.every((scene) => existsSync(path.join(GENERATED, scene, "expected.json")));
  if (existsSync(STAMP) && readFileSync(STAMP, "utf-8") === digest && complete) {
    rmSync(UNAVAILABLE, { force: true });
    return;
  }
  const { python, tried } = found;
  if (python === null) {
    writeFileSync(UNAVAILABLE, `no Python with rcs-core, mujoco and rcs_webxr found; tried: ${tried.join("; ")}`);
    return;
  }
  const started = Date.now();
  rmSync(STAMP, { force: true });
  const run = spawnSync(python, [GENERATOR, ...FR3_SCENES, "--out", GENERATED], {
    encoding: "utf-8",
    timeout: 600_000,
    env: { ...process.env, MUJOCO_GL: process.env.MUJOCO_GL ?? "egl", RCS_WEBXR_MESH_CACHE: MESH_CACHE },
  });
  if (run.status !== 0) {
    writeFileSync(UNAVAILABLE, `generating the FR3 fixtures with ${python} failed: ${run.error?.message ?? run.stderr.slice(-2000)}`);
    return;
  }
  writeFileSync(STAMP, digest);
  rmSync(UNAVAILABLE, { force: true });
  console.log(`[global-setup] ${run.stdout.trim()} (${String(Date.now() - started)} ms)`);
}
