// Playwright global setup: generates the large FR3 scene fixture (about 38 MB, not committed) with the Python
// exporter, once, into tests/fixtures/generated/. Runs in one process before all workers. If Python with
// rcs-core, mujoco and rcs_webxr is not available, it records why and the FR3 test skips with that message.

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
const STAMP = path.join(GENERATED, "fr3-duo", ".generator-sha256");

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
    const probe = spawnSync(python, ["-c", "import mujoco, rcs.envs.configs, rcs_webxr.scene"], { encoding: "utf-8", timeout: 120_000 });
    if (probe.status === 0) return { python, tried };
    tried.push(`${python} (${probe.error?.message ?? (probe.stderr.trim().split("\n").at(-1) ?? "failed")})`);
  }
  return { python: null, tried };
}

export default function globalSetup(): void {
  mkdirSync(GENERATED, { recursive: true });
  const digest = createHash("sha256").update(readFileSync(GENERATOR)).digest("hex");
  if (existsSync(STAMP) && readFileSync(STAMP, "utf-8") === digest && existsSync(path.join(GENERATED, "fr3-duo", "expected.json"))) {
    rmSync(UNAVAILABLE, { force: true });
    return;
  }
  const { python, tried } = findPython();
  if (python === null) {
    writeFileSync(UNAVAILABLE, `no Python with rcs-core, mujoco and rcs_webxr found; tried: ${tried.join("; ")}`);
    return;
  }
  const started = Date.now();
  const run = spawnSync(python, [GENERATOR, "fr3-duo", "--out", GENERATED], {
    encoding: "utf-8",
    timeout: 300_000,
    env: { ...process.env, MUJOCO_GL: process.env.MUJOCO_GL ?? "egl" },
  });
  if (run.status !== 0) {
    writeFileSync(UNAVAILABLE, `generating the FR3 fixture with ${python} failed: ${run.error?.message ?? run.stderr.slice(-2000)}`);
    return;
  }
  writeFileSync(STAMP, digest);
  rmSync(UNAVAILABLE, { force: true });
  console.log(`[global-setup] ${run.stdout.trim()} (${String(Date.now() - started)} ms)`);
}
