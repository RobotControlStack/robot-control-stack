// The real Python server as the backend of an end-to-end test: starts
// `extensions/rcs_webxr/tests/e2e_backend/backend.py` as a child process (real WebXRServer on an ephemeral port,
// serving the built bundle) and talks to it over its JSON-lines control channel on stdin/stdout. See
// tests/README.md, "Against the real Python server".

import { spawn } from "node:child_process";
import type { ChildProcessWithoutNullStreams } from "node:child_process";
import { createWriteStream, existsSync } from "node:fs";
import type { WriteStream } from "node:fs";
import path from "node:path";
import { createInterface } from "node:readline";
import { fileURLToPath } from "node:url";

import type { Input, Session } from "../../../src/protocol/codec";
import { waitUntil } from "./mock-server";

const HERE = path.dirname(fileURLToPath(import.meta.url));
/** extensions/rcs_webxr */
const EXTENSION = path.resolve(HERE, "../../../..");
export const BACKEND_SCRIPT = path.join(EXTENSION, "tests", "e2e_backend", "backend.py");
/** The bundle `npm run build` writes (Playwright's webServer builds it before the tests). */
export const WEB_DIST = path.join(EXTENSION, "src", "rcs_webxr", "web_dist");
/** Where the exporter caches simplified meshes in these tests (ignored), as the global setup uses it. */
export const MESH_CACHE = path.resolve(HERE, "../../fixtures/generated/mesh_cache");

/** Seconds the backend has to print its ready line (importing mujoco, aiortc and rcs takes a few). */
const START_TIMEOUT_MS = 60_000;
/** The FR3 teleop loop builds the env and exports the scene first. */
const TELEOP_START_TIMEOUT_MS = 120_000;
const STOP_TIMEOUT_MS = 15_000;

export interface BackendOptions {
  /** create `MetaQuest3(device)` (default "RCSNode"); null: no device, any page may become operator */
  readonly device?: string | null;
  /** serve HTTPS/WSS with the server's self-signed certificate */
  readonly tls?: boolean;
  /** "127.0.0.1" (default) or "lan": this machine's first non-loopback IPv4 address */
  readonly host?: "127.0.0.1" | "lan";
  readonly staleInputTimeout?: number;
  /**
   * Name of a machine-wide lock held while this backend runs (e.g. "fr3": one FR3 simulation at a time, also
   * with `--repeat-each` or several workers). Not passed to the backend.
   */
  readonly exclusive?: string;
}

/** An `input` as the server received it, with the backend's bookkeeping. */
export type ServerInput = Input & { readonly index: number; readonly arrival: number; readonly client_id: number };

export interface SessionRecord {
  readonly client_id: number;
  readonly event: Session["event"];
  readonly answer: string | null;
  readonly time: number;
}

export interface CallbackRecord {
  readonly kind: "button" | "press" | "release";
  readonly button?: string;
  readonly hand?: "left" | "right";
  readonly trigger?: "index_trigger" | "hand_trigger";
  /** index of the newest input when it fired */
  readonly input_index: number;
}

export interface AlignmentRecord {
  readonly client_id: number;
  readonly robot_pose: { pos: [number, number, number]; rot: [number, number, number, number] };
  readonly method: "manual" | "offset" | "restored";
  readonly persistent: boolean;
  readonly timestamp: number;
}

export interface ConnectionRecord {
  readonly client_id: number;
  readonly role: "operator" | "viewer";
  readonly device_name: string;
  readonly connected: boolean;
}

export interface Events {
  readonly sessions: SessionRecord[];
  readonly alignments: AlignmentRecord[];
  readonly connections: ConnectionRecord[];
  readonly callbacks: CallbackRecord[];
}

/** `MetaQuest3.get_controller_data()` as JSON (ControllerData's fields), null for None. */
export interface ControllerReading {
  readonly data: (Omit<Input, "type"> & { timestamp: number; seq: number }) | null;
  readonly hold: string | null;
  readonly connected: boolean;
  readonly input_count: number;
}

export interface HoldInfo {
  readonly hold: string | null;
  readonly connected: boolean;
  readonly input_count: number;
}

export interface GeomPose {
  readonly index: number;
  readonly name: string;
  readonly pos: [number, number, number];
  readonly rot: [number, number, number, number];
}

export interface SceneInfo {
  readonly scene_id: number;
  readonly name: string;
  readonly bodies: number;
  readonly geoms: number;
  readonly assets: string[];
  readonly rendered_triangles: number;
  readonly max_triangles: number | null;
  readonly expected: GeomPose[];
}

interface Pending {
  resolve(value: unknown): void;
  reject(error: Error): void;
  cmd: string;
}

/** Finds the Python the backend runs with: set by the global setup, or RCS_WEBXR_PYTHON. */
export function backendPython(): { python: string | null; reason: string } {
  const python = process.env.RCS_WEBXR_BACKEND_PYTHON ?? "";
  if (python !== "") return { python, reason: "" };
  return {
    python: null,
    reason: process.env.RCS_WEBXR_BACKEND_UNAVAILABLE ?? "no Python with rcs-core, mujoco and rcs_webxr (set RCS_WEBXR_PYTHON)",
  };
}

export class Backend {
  readonly #child: ChildProcessWithoutNullStreams;
  readonly #pending = new Map<number, Pending>();
  readonly #log: WriteStream;
  #nextId = 1;
  #exited: Promise<number | null>;
  #exitCode: number | null | undefined = undefined;
  /** the page URL served by the Python server, e.g. http://127.0.0.1:41234/ */
  url = "";
  port = 0;
  lanAddresses: string[] = [];
  pid = 0;

  private constructor(child: ChildProcessWithoutNullStreams, log: WriteStream) {
    this.#child = child;
    this.#log = log;
    this.#exited = new Promise((resolve) => {
      child.on("exit", (code) => {
        this.#exitCode = code;
        for (const p of this.#pending.values()) p.reject(new Error(`backend exited (${String(code)}) during ${p.cmd}`));
        this.#pending.clear();
        resolve(code);
      });
    });
  }

  /** Starts the backend; resolves once its server listens. `logPath` receives its stderr (the server log). */
  static async start(options: BackendOptions, logPath: string, scratch: string): Promise<Backend> {
    const { python, reason } = backendPython();
    if (python === null) throw new Error(reason);
    if (!existsSync(path.join(WEB_DIST, "index.html"))) throw new Error(`no built bundle in ${WEB_DIST}`);
    const args = [BACKEND_SCRIPT, "--web-root", WEB_DIST, "--scratch", scratch, "--host", options.host ?? "127.0.0.1"];
    if (options.device !== null) args.push("--device", options.device ?? "RCSNode");
    if (options.tls === true) args.push("--tls");
    if (options.staleInputTimeout !== undefined) args.push("--stale-input-timeout", String(options.staleInputTimeout));
    const child = spawn(python, args, {
      env: { ...process.env, MUJOCO_GL: process.env.MUJOCO_GL ?? "egl", RCS_WEBXR_MESH_CACHE: MESH_CACHE, PYTHONUNBUFFERED: "1" },
      stdio: ["pipe", "pipe", "pipe"],
    });
    const log = createWriteStream(logPath);
    child.stderr.pipe(log);
    const backend = new Backend(child, log);
    ALIVE.add(backend);
    const ready = new Promise<Record<string, unknown>>((resolve, reject) => {
      const lines = createInterface({ input: child.stdout });
      lines.on("line", (line) => {
        let msg: Record<string, unknown>;
        try {
          msg = JSON.parse(line) as Record<string, unknown>;
        } catch {
          log.write(`[control] unparsable line: ${line}\n`);
          return;
        }
        if (msg.event === "ready") resolve(msg);
        else if (msg.event === "error") reject(new Error(String(msg.error)));
        else backend.#answer(msg);
      });
      void backend.#exited.then((code) => {
        reject(new Error(`backend exited with ${String(code)} before it was ready; see ${logPath}`));
      });
    });
    let timer: NodeJS.Timeout | undefined;
    const timeout = new Promise<never>((_, reject) => {
      timer = setTimeout(() => {
        reject(new Error(`backend not ready within ${String(START_TIMEOUT_MS)} ms; see ${logPath}`));
      }, START_TIMEOUT_MS);
    });
    try {
      const info = await Promise.race([ready, timeout]);
      backend.url = String(info.url);
      backend.port = Number(info.port);
      backend.pid = Number(info.pid);
      backend.lanAddresses = (info.lan_addresses as string[] | undefined) ?? [];
    } catch (err) {
      await backend.stop();
      throw err;
    } finally {
      clearTimeout(timer);
    }
    return backend;
  }

  #answer(msg: Record<string, unknown>): void {
    const id = Number(msg.id);
    const pending = this.#pending.get(id);
    if (pending === undefined) return;
    this.#pending.delete(id);
    if (msg.ok === true) pending.resolve(msg.result);
    else pending.reject(new Error(`backend ${pending.cmd}: ${String(msg.error)}\n${typeof msg.traceback === "string" ? msg.traceback : ""}`));
  }

  /** Sends a command and resolves with its result (rejects with the Python error). */
  async request<T = unknown>(cmd: string, args: Record<string, unknown> = {}, timeoutMs = 60_000): Promise<T> {
    if (this.#exitCode !== undefined) throw new Error(`backend has exited (${String(this.#exitCode)})`);
    const id = this.#nextId++;
    const result = new Promise<unknown>((resolve, reject) => {
      this.#pending.set(id, { resolve, reject, cmd });
    });
    this.#child.stdin.write(`${JSON.stringify({ id, cmd, args })}\n`);
    let timer: NodeJS.Timeout | undefined;
    const timeout = new Promise<never>((_, reject) => {
      timer = setTimeout(() => {
        this.#pending.delete(id);
        reject(new Error(`backend ${cmd} did not answer within ${String(timeoutMs)} ms`));
      }, timeoutMs);
    });
    try {
      return (await Promise.race([result, timeout])) as T;
    } finally {
      clearTimeout(timer);
    }
  }

  /** Ends the backend: closes stdin (it shuts down), kills it if it has not exited in time. Idempotent. */
  async stop(): Promise<number | null> {
    ALIVE.delete(this);
    if (this.#exitCode === undefined) {
      this.#child.stdin.end();
      const timer = setTimeout(() => {
        this.#child.kill("SIGKILL");
      }, STOP_TIMEOUT_MS);
      await this.#exited;
      clearTimeout(timer);
    }
    await new Promise<void>((resolve) => {
      this.#log.end(resolve);
    });
    return this.#exitCode ?? null;
  }

  // -- inspection --------------------------------------------------------------------------------------------

  controller(): Promise<ControllerReading> {
    return this.request<ControllerReading>("controller");
  }

  /** The device's hold reason, connection and input count, without calling `get_controller_data()`. */
  hold(): Promise<HoldInfo> {
    return this.request<HoldInfo>("hold");
  }

  /** Waits (without calling `get_controller_data()`) until `predicate` holds for the hold state. */
  async waitHold(predicate: (h: HoldInfo) => boolean, timeoutMs = 10_000, what = "hold state"): Promise<HoldInfo> {
    return poll(
      async () => {
        const h = await this.hold();
        return predicate(h) ? h : undefined;
      },
      timeoutMs,
      what,
    );
  }

  events(): Promise<Events> {
    return this.request<Events>("events");
  }

  inputCount(): Promise<number> {
    return this.request<number>("input_count");
  }

  async inputs(from = 0): Promise<ServerInput[]> {
    return (await this.request<{ items: ServerInput[] }>("inputs", { from })).items;
  }

  /** Waits for the next `input` the server receives after this call (optionally matching `predicate`). */
  async nextInput(predicate: (m: ServerInput) => boolean = () => true, timeoutMs = 10_000): Promise<ServerInput> {
    let from = await this.inputCount();
    const end = Date.now() + timeoutMs;
    for (;;) {
      const items = await this.inputs(from);
      const hit = items.find(predicate);
      if (hit !== undefined) return hit;
      if (items.length > 0) from = (items.at(-1) as ServerInput).index + 1;
      if (Date.now() > end) throw new Error(`no matching input within ${String(timeoutMs)} ms`);
      await sleep(15);
    }
  }

  /** The input of a frame that started after everything set so far took effect (two frames later). */
  async settledInput(predicate: (m: ServerInput) => boolean = () => true): Promise<ServerInput> {
    await this.nextInput();
    return this.nextInput(predicate);
  }

  /** Waits until a `session` event (any so far, or only after `since` records) has arrived. */
  async waitForSession(event: Session["event"], since = 0, timeoutMs = 10_000): Promise<SessionRecord> {
    return poll(
      async () => (await this.events()).sessions.slice(since).find((s) => s.event === event),
      timeoutMs,
      `session event ${event}`,
    );
  }

  /** Waits until `get_controller_data()` returns something for which `predicate` holds; returns it. */
  async waitController(predicate: (r: ControllerReading) => boolean, timeoutMs = 10_000, what = "controller data"): Promise<ControllerReading> {
    return poll(
      async () => {
        const reading = await this.controller();
        return predicate(reading) ? reading : undefined;
      },
      timeoutMs,
      what,
    );
  }
}

/** Polls an async probe until it returns something other than undefined. */
export async function poll<T>(probe: () => Promise<T | undefined>, timeoutMs = 10_000, what = "condition"): Promise<T> {
  const end = Date.now() + timeoutMs;
  for (;;) {
    const value = await probe();
    if (value !== undefined) return value;
    if (Date.now() > end) throw new Error(`timed out after ${String(timeoutMs)} ms waiting for ${what}`);
    await sleep(20);
  }
}

export function sleep(ms: number): Promise<void> {
  return new Promise((resolve) => setTimeout(resolve, ms));
}

/** Backends of this worker that are not stopped yet; killed if the worker exits without stopping them. */
const ALIVE = new Set<Backend>();
process.on("exit", () => {
  for (const backend of ALIVE) {
    if (backend.pid > 0) {
      try {
        process.kill(backend.pid, "SIGKILL");
      } catch {
        // gone already
      }
    }
  }
});

export { TELEOP_START_TIMEOUT_MS, waitUntil };
