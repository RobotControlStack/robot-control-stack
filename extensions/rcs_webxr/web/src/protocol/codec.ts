// Encoder and strict decoder of the rcs_webxr WebSocket protocol (see protocol/README.md).
//
// Mirrors rcs_webxr/protocol.py: the same validation rules (driven by the runtime schema in generated.ts),
// the same error codes for the same inputs, byte-identical encodings. Binary frames are decoded into typed
// array views on the received buffer without copying.

import {
  BINARY_MAGIC,
  KIND_MESH,
  KIND_STATE,
  KIND_TEXTURE,
  MAX_BINARY_FRAME_BYTES,
  MAX_TEXT_FRAME_BYTES,
  MAX_TO_SERVER_FRAME_BYTES,
  MESH_FLAG_NORMALS,
  MESH_FLAG_UVS,
  MESH_HEADER_SIZE,
  MESSAGES,
  PROTOCOL_VERSION,
  STATE_HEADER_SIZE,
  TEXTURE_FORMAT_CODES,
  TEXTURE_HEADER_SIZE,
  TYPES,
  UNIT_QUAT_TOLERANCE,
} from "./generated";
import type {
  Asset,
  Direction,
  ErrorCode,
  FieldSpec,
  MeshAsset,
  Message,
  MessageSpec,
  MessageType,
  State,
  StateFrame,
  TextureAsset,
  TypeSpec,
} from "./generated";
import { sha256, toHex } from "./sha256";

export * from "./generated";

/** Raised for every malformed, invalid or unexpected message; `code` is the same as in Python. */
export class ProtocolError extends Error {
  readonly code: ErrorCode;
  readonly detail: string;

  constructor(code: ErrorCode, detail: string) {
    super(`${code}: ${detail}`);
    this.name = "ProtocolError";
    this.code = code;
    this.detail = detail;
  }
}

/** A `hello`, `welcome` or binary frame with another protocol version. */
export class ProtocolVersionError extends ProtocolError {
  readonly remoteVersion: number;

  constructor(remoteVersion: number, detail: string) {
    super("version_mismatch", detail);
    this.name = "ProtocolVersionError";
    this.remoteVersion = remoteVersion;
  }
}

export interface DecodeOptions {
  /** Only accept messages that may travel in this direction ("to_browser" in the app). */
  readonly direction?: Direction | null;
  /** Verify that asset ids match the content (SHA-256); default true. */
  readonly verifyAssetIds?: boolean;
}

/** Close reason sent with CLOSE_VERSION_MISMATCH. */
export function versionMismatchReason(serverVersion: number, clientVersion: number): string {
  return `protocol version mismatch: server ${String(serverVersion)}, client ${String(clientVersion)}`;
}

const PNG_SIGNATURE = [0x89, 0x50, 0x4e, 0x47, 0x0d, 0x0a, 0x1a, 0x0a];
const JPEG_SIGNATURE = [0xff, 0xd8, 0xff];
const TEXTURE_FORMATS: Readonly<Record<number, "jpeg" | "png">> = { 1: "jpeg", 2: "png" };
const VERSIONED = new Set(["hello", "welcome"]);

// ---------------------------------------------------------------------------------------------------------
// validation against the schema
// ---------------------------------------------------------------------------------------------------------

type JsonObject = Record<string, unknown>;

function isObject(value: unknown): value is JsonObject {
  return typeof value === "object" && value !== null && !Array.isArray(value) && !ArrayBuffer.isView(value);
}

function typeName(value: unknown): string {
  if (value === null) return "null";
  if (Array.isArray(value)) return "array";
  if (typeof value === "number") return Number.isInteger(value) ? "int" : "float";
  if (typeof value === "string") return "str";
  if (typeof value === "boolean") return "bool";
  return typeof value;
}

function wrong(path: string, expected: string, value: unknown): ProtocolError {
  return new ProtocolError("wrong_type", `${path}: expected ${expected}, got ${typeName(value)}`);
}

function invalid(path: string, message: string): ProtocolError {
  return new ProtocolError("invalid_value", `${path}: ${message}`);
}

function hasLoneSurrogate(s: string): boolean {
  for (let i = 0; i < s.length; i++) {
    const c = s.charCodeAt(i);
    if (c >= 0xd800 && c <= 0xdbff) {
      const next = s.charCodeAt(i + 1);
      if (!(next >= 0xdc00 && next <= 0xdfff)) return true;
      i++;
    } else if (c >= 0xdc00 && c <= 0xdfff) {
      return true;
    }
  }
  return false;
}

function codePoints(s: string): number {
  let n = 0;
  for (let i = 0; i < s.length; i++) {
    const c = s.charCodeAt(i);
    if (c >= 0xd800 && c <= 0xdbff && i + 1 < s.length) i++;
    n++;
  }
  return n;
}

const patternCache = new Map<string, RegExp>();

function fullMatch(pattern: string, value: string): boolean {
  let re = patternCache.get(pattern);
  if (re === undefined) {
    re = new RegExp(`^(?:${pattern})$`, "u");
    patternCache.set(pattern, re);
  }
  return re.test(value);
}

function checkNumberRange(spec: { min?: number; max?: number; gt?: number }, value: number, path: string): void {
  if (spec.min !== undefined && value < spec.min) {
    throw invalid(path, `must be >= ${String(spec.min)}, got ${String(value)}`);
  }
  if (spec.max !== undefined && value > spec.max) {
    throw invalid(path, `must be <= ${String(spec.max)}, got ${String(value)}`);
  }
  if (spec.gt !== undefined && value <= spec.gt) {
    throw invalid(path, `must be > ${String(spec.gt)}, got ${String(value)}`);
  }
}

function fieldsOf(name: string): readonly FieldSpec[] {
  if (!Object.hasOwn(TYPES, name)) throw new Error(`unknown payload type ${name}`);
  return TYPES[name] as readonly FieldSpec[];
}

/** Validates a JSON value against a type spec (same rules and order as rcs_webxr/_schema.py). */
function validate(spec: TypeSpec, value: unknown, path: string): void {
  switch (spec.kind) {
    case "bool":
      if (typeof value !== "boolean") throw wrong(path, "boolean", value);
      return;
    case "int":
      if (typeof value !== "number") throw wrong(path, "integer", value);
      if (!Number.isFinite(value)) throw invalid(path, `must be finite, got ${String(value)}`);
      if (!Number.isInteger(value)) throw wrong(path, "integer", value);
      checkNumberRange(spec, value, path);
      return;
    case "float":
      if (typeof value !== "number") throw wrong(path, "number", value);
      if (!Number.isFinite(value)) throw invalid(path, `must be finite, got ${String(value)}`);
      checkNumberRange(spec, value, path);
      return;
    case "str": {
      if (typeof value !== "string") throw wrong(path, "string", value);
      if (hasLoneSurrogate(value)) throw invalid(path, "contains an unpaired surrogate");
      const n = codePoints(value);
      if (n < spec.min_len || n > spec.max_len) {
        throw invalid(path, `length must be within [${String(spec.min_len)}, ${String(spec.max_len)}], got ${String(n)}`);
      }
      if (spec.pattern !== undefined && !fullMatch(spec.pattern, value)) {
        throw invalid(path, `must match ${spec.pattern}, got ${JSON.stringify(value)}`);
      }
      return;
    }
    case "literal":
      if (typeof value !== "string") throw wrong(path, "string", value);
      if (!spec.values.includes(value)) {
        throw invalid(path, `must be one of ${spec.values.join(", ")}, got ${JSON.stringify(value)}`);
      }
      return;
    case "optional":
      if (value !== null) validate(spec.inner, value, path);
      return;
    case "tuple": {
      if (!Array.isArray(value)) throw wrong(path, "array", value);
      const items: readonly unknown[] = value;
      if (items.length !== spec.items.length) {
        throw invalid(path, `must have ${String(spec.items.length)} elements, got ${String(items.length)}`);
      }
      spec.items.forEach((itemSpec, i) => {
        validate(itemSpec, items[i], `${path}[${String(i)}]`);
      });
      if (spec.unit === true) {
        const norm = Math.sqrt((items as number[]).reduce((sum, x) => sum + x * x, 0));
        if (Math.abs(norm - 1) > UNIT_QUAT_TOLERANCE) {
          throw invalid(path, `must be a unit quaternion, norm is ${String(norm)}`);
        }
      }
      return;
    }
    case "array": {
      if (!Array.isArray(value)) throw wrong(path, "array", value);
      const items: readonly unknown[] = value;
      if (items.length > spec.max_items) {
        throw invalid(path, `must have at most ${String(spec.max_items)} elements, got ${String(items.length)}`);
      }
      items.forEach((item, i) => {
        validate(spec.item, item, `${path}[${String(i)}]`);
      });
      return;
    }
    case "ref":
      validateObject(spec.name, fieldsOf(spec.name), value, path, false);
      return;
    case "union":
    case "ndarray":
    case "bytes":
      // only in binary messages, which are validated by their own decoder and encoder
      throw new Error(`${path}: ${spec.kind} fields are not JSON`);
  }
}

function validateObject(
  name: string,
  fields: readonly FieldSpec[],
  value: unknown,
  path: string,
  isMessage: boolean,
): void {
  if (!isObject(value)) throw wrong(path, "object", value);
  const known = new Set(fields.filter((f) => f.init).map((f) => f.name));
  const unknown = Object.keys(value).filter((k) => !known.has(k) && !(isMessage && k === "type"));
  if (unknown.length > 0) {
    throw new ProtocolError("unknown_field", `${path}: unknown field(s) ${unknown.map((k) => `'${k}'`).join(", ")}`);
  }
  const missing = [...known].filter((k) => !Object.hasOwn(value, k));
  if (missing.length > 0) {
    throw new ProtocolError("missing_field", `${path}: missing field(s) ${missing.map((k) => `'${k}'`).join(", ")}`);
  }
  for (const field of fields) {
    if (field.init) validate(field.spec, value[field.name], `${path}.${field.name}`);
  }
  crossChecks(name, value, path);
}

function crossFail(message: string): ProtocolError {
  return new ProtocolError("invalid_value", message);
}

/** Rules between fields, the same as the __post_init__ checks in Python. */
function crossChecks(name: string, value: JsonObject, path: string): void {
  switch (name) {
    case "Session":
      if ((value.event === "reset_acknowledged") !== (value.reset_answer !== null)) {
        throw crossFail(`${path}.reset_answer must be set if and only if event is 'reset_acknowledged'`);
      }
      return;
    case "GeomSpec":
      if ((value.type === "mesh") !== (value.mesh !== null)) {
        throw crossFail(`${path}.mesh must be set if and only if type is 'mesh'`);
      }
      return;
    case "SceneManifest":
      checkManifest(value, path);
      return;
    case "VideoWindows": {
      const windows = value.windows as readonly JsonObject[];
      const names = windows.map((w) => w.name);
      const tracks = windows.map((w) => w.track_id).filter((t) => t !== null);
      if (new Set(names).size !== names.length) throw crossFail(`${path}.windows: window names must be unique`);
      if (new Set(tracks).size !== tracks.length) throw crossFail(`${path}.windows: track ids must be unique`);
      return;
    }
    default:
      return;
  }
}

function checkManifest(m: JsonObject, path: string): void {
  const bodies = m.bodies as readonly JsonObject[];
  const geoms = m.geoms as readonly JsonObject[];
  const materials = m.materials as readonly JsonObject[];
  const lights = m.lights as readonly JsonObject[];
  const assetList = m.assets as readonly string[];
  const n = bodies.length;
  if (n === 0) throw crossFail(`${path}.bodies must contain at least the root body`);
  bodies.forEach((body, i) => {
    const parent = body.parent as number;
    if ((i === 0 && parent !== -1) || (i > 0 && !(parent >= 0 && parent < i))) {
      throw crossFail(`${path}.bodies[${String(i)}].parent ${String(parent)} breaks the body order`);
    }
  });
  const assets = new Set(assetList);
  if (assets.size !== assetList.length) throw crossFail(`${path}.assets must not contain duplicates`);
  geoms.forEach((geom, i) => {
    const where = `${path}.geoms[${String(i)}]`;
    if ((geom.body as number) >= n) throw crossFail(`${where}.body is not a body index`);
    if (geom.material !== null && (geom.material as number) >= materials.length) {
      throw crossFail(`${where}.material is not a material index`);
    }
    if (geom.mesh !== null && !assets.has(geom.mesh as string)) throw crossFail(`${where}.mesh is not listed in assets`);
  });
  materials.forEach((material, i) => {
    if (material.texture !== null && !assets.has(material.texture as string)) {
      throw crossFail(`${path}.materials[${String(i)}].texture is not listed in assets`);
    }
  });
  lights.forEach((light, i) => {
    if ((light.body as number) >= n) throw crossFail(`${path}.lights[${String(i)}].body is not a body index`);
  });
}

// ---------------------------------------------------------------------------------------------------------
// decoding
// ---------------------------------------------------------------------------------------------------------

function checkDirection(spec: MessageSpec, direction: Direction | null | undefined): void {
  if (direction === null || direction === undefined || spec.direction === "both" || spec.direction === direction) {
    return;
  }
  const words = (d: string): string => d.replace("_", " ");
  throw new ProtocolError(
    "wrong_direction",
    `${spec.type} messages travel ${words(spec.direction)}, not ${words(direction)}`,
  );
}

function utf8Length(s: string): number {
  let n = 0;
  for (let i = 0; i < s.length; i++) {
    const c = s.charCodeAt(i);
    if (c < 0x80) n += 1;
    else if (c < 0x800) n += 2;
    else if (c >= 0xd800 && c <= 0xdbff && i + 1 < s.length) {
      const next = s.charCodeAt(i + 1);
      if (next >= 0xdc00 && next <= 0xdfff) {
        n += 4;
        i++;
      } else {
        n += 3;
      }
    } else n += 3;
  }
  return n;
}

function decodeText(text: string, options: DecodeOptions): Message {
  const limit = options.direction === "to_server" ? MAX_TO_SERVER_FRAME_BYTES : MAX_TEXT_FRAME_BYTES;
  if (text.length > limit || (text.length * 3 > limit && utf8Length(text) > limit)) {
    throw new ProtocolError("too_large", `text frame is larger than ${String(limit)} bytes`);
  }
  let obj: unknown;
  try {
    obj = JSON.parse(text);
  } catch (e) {
    throw new ProtocolError("malformed", `invalid JSON: ${e instanceof Error ? e.message : String(e)}`);
  }
  if (!isObject(obj)) throw new ProtocolError("malformed", "a text frame must be a JSON object");
  if (!Object.hasOwn(obj, "type")) throw new ProtocolError("missing_field", "message: missing field 'type'");
  const type = obj.type;
  if (typeof type !== "string") throw wrong("message.type", "string", type);
  if (!Object.hasOwn(MESSAGES, type)) throw new ProtocolError("unknown_type", `unknown message type '${type}'`);
  const spec = MESSAGES[type as MessageType];
  if (spec.binary) throw new ProtocolError("malformed", `${type} messages are binary frames, not JSON`);
  checkDirection(spec, options.direction);
  if (VERSIONED.has(type)) {
    const version = obj.protocol_version;
    if (typeof version === "number" && Number.isInteger(version) && version !== PROTOCOL_VERSION) {
      throw new ProtocolVersionError(
        version,
        `${type}.protocol_version is ${String(version)}, this side speaks version ${String(PROTOCOL_VERSION)}`,
      );
    }
  }
  validateObject(spec.name, spec.fields, obj, type, true);
  return obj as unknown as Message;
}

function bad(message: string): ProtocolError {
  return new ProtocolError("bad_binary", message);
}

function requireSize(name: string, bytes: Uint8Array, header: number, expected?: number): void {
  if (bytes.byteLength < header) {
    throw bad(`${name} frame is truncated: ${String(bytes.byteLength)} bytes, the header has ${String(header)}`);
  }
  if (expected !== undefined && bytes.byteLength !== expected) {
    const word = bytes.byteLength < expected ? "truncated" : "too long";
    throw bad(`${name} frame is ${word}: ${String(bytes.byteLength)} bytes, the header announces ${String(expected)}`);
  }
}

function checkFinite(values: Float32Array, path: string): void {
  for (const v of values) {
    if (!Number.isFinite(v)) throw invalid(path, "must contain only finite values");
  }
}

function asBytes(data: ArrayBuffer | ArrayBufferView): Uint8Array {
  if (data instanceof ArrayBuffer) return new Uint8Array(data);
  return new Uint8Array(data.buffer, data.byteOffset, data.byteLength);
}

function decodeState(bytes: Uint8Array, view: DataView): State {
  requireSize("state", bytes, STATE_HEADER_SIZE);
  const sceneId = view.getUint32(4, true);
  const seq = view.getUint32(8, true);
  const count = view.getUint32(12, true);
  const simTime = view.getFloat64(16, true);
  requireSize("state", bytes, STATE_HEADER_SIZE, STATE_HEADER_SIZE + 28 * count);
  if (!Number.isFinite(simTime)) throw invalid("state.StateFrame.sim_time", `must be finite, got ${String(simTime)}`);
  const poses = new Float32Array(bytes.buffer, bytes.byteOffset + STATE_HEADER_SIZE, 7 * count);
  checkFinite(poses, "state.StateFrame.poses");
  const frame: StateFrame = { scene_id: sceneId, seq, sim_time: simTime, poses };
  return { type: "state", frame };
}

function verifyId(digest: Uint8Array, bytes: Uint8Array, options: DecodeOptions): string {
  const id = toHex(digest);
  if (options.verifyAssetIds !== false) {
    const actual = toHex(sha256(bytes.subarray(36)));
    if (actual !== id) throw invalid("asset", `asset id ${id} does not match the content (sha256 ${actual})`);
  }
  return id;
}

function decodeMesh(bytes: Uint8Array, view: DataView, options: DecodeOptions): Asset {
  requireSize("mesh asset", bytes, MESH_HEADER_SIZE);
  const nVert = view.getUint32(36, true);
  const nFace = view.getUint32(40, true);
  const flags = view.getUint32(44, true);
  if ((flags & ~(MESH_FLAG_NORMALS | MESH_FLAG_UVS)) !== 0) {
    throw bad(`mesh asset has unknown flags 0x${flags.toString(16)}`);
  }
  const hasNormals = (flags & MESH_FLAG_NORMALS) !== 0;
  const hasUvs = (flags & MESH_FLAG_UVS) !== 0;
  const expected = MESH_HEADER_SIZE + 12 * nVert + 12 * nFace + (hasNormals ? 12 * nVert : 0) + (hasUvs ? 8 * nVert : 0);
  requireSize("mesh asset", bytes, MESH_HEADER_SIZE, expected);
  let offset = bytes.byteOffset + MESH_HEADER_SIZE;
  const take = <T>(make: (buffer: ArrayBufferLike, offset: number, length: number) => T, count: number): T => {
    const arr = make(bytes.buffer, offset, count);
    offset += 4 * count;
    return arr;
  };
  const f32 = (b: ArrayBufferLike, o: number, n: number): Float32Array => new Float32Array(b, o, n);
  const vertices = take(f32, 3 * nVert);
  const faces = take((b, o, n) => new Uint32Array(b, o, n), 3 * nFace);
  const normals = hasNormals ? take(f32, 3 * nVert) : null;
  const uvs = hasUvs ? take(f32, 2 * nVert) : null;
  checkFinite(vertices, "asset.MeshAsset.vertices");
  if (normals !== null) checkFinite(normals, "asset.MeshAsset.normals");
  if (uvs !== null) checkFinite(uvs, "asset.MeshAsset.uvs");
  checkMeshIndices(nVert, nFace, faces, "asset");
  const id = verifyId(bytes.subarray(4, 36), bytes, options);
  const asset: MeshAsset = { kind: "mesh", vertices, faces, normals, uvs, id };
  return { type: "asset", asset };
}

function checkMeshIndices(nVert: number, nFace: number, faces: Uint32Array, path: string): void {
  if (nVert === 0 || nFace === 0) throw invalid(path, "MeshAsset must have at least one vertex and one face");
  let max = 0;
  for (const index of faces) if (index > max) max = index;
  if (max >= nVert) {
    throw invalid(path, `MeshAsset.faces index ${String(max)} is out of range for ${String(nVert)} vertices`);
  }
}

function checkTexture(format: "jpeg" | "png", width: number, height: number, data: Uint8Array, path: string): void {
  for (const [name, value] of [
    ["width", width],
    ["height", height],
  ] as const) {
    if (value < 1 || value > 16384) throw invalid(`${path}.${name}`, `must be within [1, 16384], got ${String(value)}`);
  }
  const signature = format === "png" ? PNG_SIGNATURE : JPEG_SIGNATURE;
  if (data.byteLength < signature.length || signature.some((b, i) => data[i] !== b)) {
    throw invalid(path, `TextureAsset.data does not start with the ${format} signature`);
  }
}

function decodeTexture(bytes: Uint8Array, view: DataView, options: DecodeOptions): Asset {
  requireSize("texture asset", bytes, TEXTURE_HEADER_SIZE);
  const width = view.getUint32(36, true);
  const height = view.getUint32(40, true);
  const formatCode = view.getUint8(44);
  const format = TEXTURE_FORMATS[formatCode];
  if (format === undefined) throw bad(`texture asset has unknown format ${String(formatCode)}`);
  if (view.getUint8(45) !== 0 || view.getUint8(46) !== 0 || view.getUint8(47) !== 0) {
    throw bad("texture asset reserved bytes must be zero");
  }
  const length = view.getUint32(48, true);
  requireSize("texture asset", bytes, TEXTURE_HEADER_SIZE, TEXTURE_HEADER_SIZE + length);
  const data = bytes.subarray(TEXTURE_HEADER_SIZE);
  checkTexture(format, width, height, data, "asset.TextureAsset");
  const id = verifyId(bytes.subarray(4, 36), bytes, options);
  const asset: TextureAsset = { kind: "texture", format, width, height, data, id };
  return { type: "asset", asset };
}

function decodeBinary(bytes: Uint8Array, options: DecodeOptions): Message {
  const size = bytes.byteLength;
  if (size > MAX_BINARY_FRAME_BYTES) {
    throw new ProtocolError("too_large", `binary frame is larger than ${String(MAX_BINARY_FRAME_BYTES)} bytes`);
  }
  if (size < 4) throw bad(`binary frame is truncated: ${String(size)} bytes, the common header has 4`);
  if (bytes.byteOffset % 4 !== 0) {
    throw bad(`binary frame must start at a 4-byte aligned offset, got ${String(bytes.byteOffset)}`);
  }
  if (bytes[0] !== BINARY_MAGIC[0] || bytes[1] !== BINARY_MAGIC[1]) throw bad('binary frame does not start with "RX"');
  const kind = bytes[2] as number;
  const version = bytes[3] as number;
  if (version !== PROTOCOL_VERSION) {
    throw new ProtocolVersionError(
      version,
      `binary frame has protocol version ${String(version)}, this side speaks version ${String(PROTOCOL_VERSION)}`,
    );
  }
  const view = new DataView(bytes.buffer, bytes.byteOffset, bytes.byteLength);
  if (kind === KIND_STATE) {
    checkDirection(MESSAGES.state, options.direction);
    return decodeState(bytes, view);
  }
  if (kind === KIND_MESH || kind === KIND_TEXTURE) {
    checkDirection(MESSAGES.asset, options.direction);
    return kind === KIND_MESH ? decodeMesh(bytes, view, options) : decodeTexture(bytes, view, options);
  }
  throw bad(`unknown binary frame kind ${String(kind)}`);
}

/**
 * Decodes a WebSocket frame payload: a string is a text frame (JSON), an ArrayBuffer or a view is a binary
 * frame. Typed arrays in the result are views on `data`. Throws ProtocolError.
 */
export function decode(data: string | ArrayBuffer | ArrayBufferView, options: DecodeOptions = {}): Message {
  if (typeof data === "string") return decodeText(data, options);
  if (data instanceof ArrayBuffer || ArrayBuffer.isView(data)) return decodeBinary(asBytes(data), options);
  throw new ProtocolError("malformed", `frame payload must be a string or binary, got ${typeName(data)}`);
}

// ---------------------------------------------------------------------------------------------------------
// encoding
// ---------------------------------------------------------------------------------------------------------

/** Rebuilds a validated value with object keys in field order. */
function ordered(spec: TypeSpec, value: unknown): unknown {
  switch (spec.kind) {
    case "optional":
      return value === null ? null : ordered(spec.inner, value);
    case "tuple":
      return (value as readonly unknown[]).map((v, i) => ordered(spec.items[i] as TypeSpec, v));
    case "array":
      return (value as readonly unknown[]).map((v) => ordered(spec.item, v));
    case "ref":
      return orderedObject(fieldsOf(spec.name), value as JsonObject);
    default:
      return value;
  }
}

function orderedObject(fields: readonly FieldSpec[], value: JsonObject): JsonObject {
  const out: JsonObject = {};
  for (const field of fields) {
    if (field.init) out[field.name] = ordered(field.spec, value[field.name]);
  }
  return out;
}

function encodeState(frame: StateFrame): Uint8Array {
  const path = "state.frame";
  if (!isObject(frame)) throw wrong(path, "object", frame);
  const fields = fieldsOf("StateFrame");
  for (const field of fields.slice(0, 3)) {
    validate(field.spec, (frame as unknown as JsonObject)[field.name], `${path}.${field.name}`);
  }
  if (!(frame.poses instanceof Float32Array) || frame.poses.length % 7 !== 0) {
    throw invalid(`${path}.poses`, "must be a Float32Array with 7 values per body");
  }
  checkFinite(frame.poses, `${path}.poses`);
  const count = frame.poses.length / 7;
  const out = new Uint8Array(STATE_HEADER_SIZE + 28 * count);
  const view = new DataView(out.buffer);
  out.set([BINARY_MAGIC[0], BINARY_MAGIC[1], KIND_STATE, PROTOCOL_VERSION]);
  view.setUint32(4, frame.scene_id, true);
  view.setUint32(8, frame.seq, true);
  view.setUint32(12, count, true);
  view.setFloat64(16, frame.sim_time, true);
  new Float32Array(out.buffer, STATE_HEADER_SIZE, 7 * count).set(frame.poses);
  return out;
}

function finishAsset(out: Uint8Array, kind: number, id: string, path: string): Uint8Array {
  out.set([BINARY_MAGIC[0], BINARY_MAGIC[1], kind, PROTOCOL_VERSION]);
  const digest = sha256(out.subarray(36));
  out.set(digest, 4);
  if (toHex(digest) !== id) throw invalid(`${path}.id`, `does not match the content (sha256 ${toHex(digest)})`);
  return out;
}

function encodeMesh(asset: MeshAsset): Uint8Array {
  const path = "asset.asset";
  const arrays = [
    ["vertices", asset.vertices, 3],
    ["normals", asset.normals, 3],
    ["uvs", asset.uvs, 2],
  ] as const;
  if (!(asset.vertices instanceof Float32Array) || asset.vertices.length % 3 !== 0) {
    throw invalid(`${path}.vertices`, "must be a Float32Array with 3 values per vertex");
  }
  if (!(asset.faces instanceof Uint32Array) || asset.faces.length % 3 !== 0) {
    throw invalid(`${path}.faces`, "must be a Uint32Array with 3 indices per face");
  }
  const nVert = asset.vertices.length / 3;
  const nFace = asset.faces.length / 3;
  for (const [name, arr, width] of arrays) {
    if (arr === null) continue;
    if (!(arr instanceof Float32Array) || arr.length !== width * nVert) {
      throw invalid(`${path}.${name}`, `must be a Float32Array with ${String(width)} values per vertex`);
    }
    checkFinite(arr, `${path}.${name}`);
  }
  checkMeshIndices(nVert, nFace, asset.faces, path);
  const flags = (asset.normals !== null ? MESH_FLAG_NORMALS : 0) | (asset.uvs !== null ? MESH_FLAG_UVS : 0);
  const size =
    MESH_HEADER_SIZE + 12 * nFace + 12 * nVert + (asset.normals !== null ? 12 * nVert : 0) + (asset.uvs !== null ? 8 * nVert : 0);
  const out = new Uint8Array(size);
  const view = new DataView(out.buffer);
  view.setUint32(36, nVert, true);
  view.setUint32(40, nFace, true);
  view.setUint32(44, flags, true);
  let offset = MESH_HEADER_SIZE;
  for (const arr of [asset.vertices, asset.faces, asset.normals, asset.uvs]) {
    if (arr === null) continue;
    out.set(new Uint8Array(arr.buffer, arr.byteOffset, arr.byteLength), offset);
    offset += arr.byteLength;
  }
  return finishAsset(out, KIND_MESH, asset.id, path);
}

function encodeTexture(asset: TextureAsset): Uint8Array {
  const path = "asset.asset";
  validate({ kind: "literal", values: ["jpeg", "png"] }, asset.format, `${path}.format`);
  for (const name of ["width", "height"] as const) {
    validate({ kind: "int", min: 1, max: 16384 }, asset[name], `${path}.${name}`);
  }
  if (!(asset.data instanceof Uint8Array)) throw wrong(`${path}.data`, "Uint8Array", asset.data);
  checkTexture(asset.format, asset.width, asset.height, asset.data, path);
  const out = new Uint8Array(TEXTURE_HEADER_SIZE + asset.data.byteLength);
  const view = new DataView(out.buffer);
  view.setUint32(36, asset.width, true);
  view.setUint32(40, asset.height, true);
  view.setUint8(44, TEXTURE_FORMAT_CODES[asset.format]);
  view.setUint32(48, asset.data.byteLength, true);
  out.set(asset.data, TEXTURE_HEADER_SIZE);
  return finishAsset(out, KIND_TEXTURE, asset.id, path);
}

/**
 * Encodes a message: a string for a JSON text frame, a Uint8Array for a binary frame (`asset`, `state`).
 * The message is validated first; the JSON is canonical (fields in schema order), byte-identical to the
 * Python encoder. Throws ProtocolError for an invalid message.
 */
export function encode(msg: Message): string | Uint8Array {
  if (!isObject(msg)) throw wrong("message", "object", msg);
  const type = (msg as JsonObject).type;
  if (typeof type !== "string" || !Object.hasOwn(MESSAGES, type)) {
    throw new ProtocolError("unknown_type", `unknown message type ${typeof type === "string" ? type : typeName(type)}`);
  }
  if (msg.type === "state") return encodeState(msg.frame);
  if (msg.type === "asset") {
    const asset: unknown = msg.asset;
    if (!isObject(asset)) throw wrong("asset.asset", "MeshAsset or TextureAsset", asset);
    if (asset.kind === "mesh") return encodeMesh(asset as unknown as MeshAsset);
    if (asset.kind === "texture") return encodeTexture(asset as unknown as TextureAsset);
    throw invalid("asset.asset.kind", `must be one of mesh, texture, got ${typeName(asset.kind)}`);
  }
  const spec = MESSAGES[msg.type];
  validateObject(spec.name, spec.fields, msg, msg.type, true);
  return JSON.stringify({ type: msg.type, ...orderedObject(spec.fields, msg) });
}
