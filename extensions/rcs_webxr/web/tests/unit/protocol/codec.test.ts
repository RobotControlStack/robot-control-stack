import { describe, expect, it } from "vitest";

import {
  CLOSE_VERSION_MISMATCH,
  MAX_TO_SERVER_FRAME_BYTES,
  MESSAGES,
  ProtocolError,
  ProtocolVersionError,
  decode,
  encode,
  versionMismatchReason,
} from "../../../src/protocol/codec";
import type { Asset, Hello, Input, Message, MeshAsset, Ping, SceneBegin, State, TextureAsset } from "../../../src/protocol/codec";
import { sha256Hex } from "../../../src/protocol/sha256";
import { INDEX, INVALID, fromBase64, readBinary, readJson, readText } from "./fixtures";

interface ArrayDesc {
  dtype: string;
  shape: number[];
  data: number[];
}

function expectError(fn: () => unknown, code: string): ProtocolError {
  try {
    fn();
  } catch (e) {
    expect(e).toBeInstanceOf(ProtocolError);
    const err = e as ProtocolError;
    expect(err.code, err.message).toBe(code);
    expect(err.message.startsWith(`${code}: `)).toBe(true);
    return err;
  }
  throw new Error(`expected a ProtocolError ${code}`);
}

function textFixture(name: string): string {
  return readText(`messages/${name}.json`);
}

function decodeText(name: string): Message {
  return decode(textFixture(name));
}

const textEntries = INDEX.filter((e) => e.expected === undefined);
const binaryEntries = INDEX.filter((e) => e.expected !== undefined);

describe("golden fixtures", () => {
  it("cover every message type", () => {
    expect(new Set(INDEX.map((e) => e.type))).toEqual(new Set(Object.keys(MESSAGES)));
  });

  it.each(textEntries)("decodes and re-encodes $name byte for byte", (entry) => {
    const text = readText(entry.file);
    const msg = decode(text);
    expect(msg.type).toBe(entry.type);
    expect(encode(msg)).toBe(text);
    // and the decoded value is plain data equal to the JSON
    expect(msg).toEqual(JSON.parse(text));
  });

  it.each(binaryEntries)("decodes $name to the expected content and re-encodes it", (entry) => {
    const buffer = readBinary(entry.file);
    const msg = decode(buffer);
    const expected = readJson(entry.expected ?? "") as Record<string, unknown>;
    expect(msg.type).toBe(expected.type);
    if (msg.type === "state") {
      const frame = expected.frame as Record<string, unknown>;
      expect(msg.frame.scene_id).toBe(frame.scene_id);
      expect(msg.frame.seq).toBe(frame.seq);
      expect(msg.frame.sim_time).toBe(frame.sim_time);
      const poses = frame.poses as ArrayDesc;
      expect(Array.from(msg.frame.poses)).toEqual(poses.data);
      expect(msg.frame.poses.length).toBe((poses.shape[0] ?? -1) * 7);
      expect(msg.frame.poses.buffer).toBe(buffer);
    } else if (msg.type === "asset") {
      const asset = expected.asset as Record<string, unknown>;
      expect(msg.asset.kind).toBe(asset.kind);
      expect(msg.asset.id).toBe(asset.id);
      if (msg.asset.kind === "mesh") {
        for (const name of ["vertices", "faces", "normals", "uvs"] as const) {
          const desc = asset[name] as ArrayDesc | null;
          const value = msg.asset[name];
          if (desc === null) {
            expect(value).toBeNull();
          } else {
            expect(value).not.toBeNull();
            expect(Array.from(value ?? [])).toEqual(desc.data);
            expect(value?.buffer).toBe(buffer);
            expect(value instanceof (desc.dtype === "uint32" ? Uint32Array : Float32Array)).toBe(true);
          }
        }
      } else {
        expect(msg.asset.format).toBe(asset.format);
        expect(msg.asset.width).toBe(asset.width);
        expect(msg.asset.height).toBe(asset.height);
        const data = (asset.data as { base64: string }).base64;
        expect(Buffer.from(msg.asset.data).toString("base64")).toBe(data);
        expect(msg.asset.data.buffer).toBe(buffer);
      }
    }
    const encoded = encode(msg);
    expect(encoded).toBeInstanceOf(Uint8Array);
    expect(Buffer.from(encoded as Uint8Array).equals(Buffer.from(buffer))).toBe(true);
  });

  it("asset ids are the sha256 of the bytes after the id", () => {
    for (const entry of binaryEntries) {
      const bytes = new Uint8Array(readBinary(entry.file));
      const msg = decode(bytes);
      if (msg.type === "asset") expect(msg.asset.id).toBe(sha256Hex(bytes.subarray(36)));
    }
  });
});

describe("invalid frames", () => {
  it.each(INVALID)("rejects $name with $code", (c) => {
    const data = c.text ?? fromBase64(c.binary_base64 ?? "");
    expectError(() => decode(data, { direction: c.direction }), c.code);
  });

  it("covers every error code except too_large", () => {
    const codes = new Set(INVALID.map((c) => c.code));
    expect(codes.size).toBe(9);
    expect(codes.has("too_large")).toBe(false);
  });
});

describe("decoder", () => {
  it("rejects oversized text frames per direction", () => {
    const big = `{"type":"rtc_offer","sdp":"${"x".repeat(MAX_TO_SERVER_FRAME_BYTES)}"}`;
    expectError(() => decode(big, { direction: "to_server" }), "too_large");
    expectError(() => decode(big, { direction: "to_browser" }), "invalid_value");
    const wide = `{"type":"rtc_offer","sdp":"${"ä".repeat(MAX_TO_SERVER_FRAME_BYTES / 2)}"}`;
    expectError(() => decode(wide, { direction: "to_server" }), "too_large");
    const astral = `{"type":"rtc_offer","sdp":"${"\u{1F600}".repeat(MAX_TO_SERVER_FRAME_BYTES / 4)}"}`;
    expectError(() => decode(astral, { direction: "to_server" }), "too_large");
  });

  it("counts string lengths in code points", () => {
    const hello = JSON.parse(textFixture("hello_viewer")) as Record<string, unknown>;
    const ok = JSON.stringify({ ...hello, device_name: "\u{1F600}".repeat(64) });
    expect((decode(ok) as Hello).device_name).toHaveLength(128);
    expectError(() => decode(JSON.stringify({ ...hello, device_name: "\u{1F600}".repeat(65) })), "invalid_value");
    expectError(() => decode(JSON.stringify({ ...hello, device_name: "\udc00x" })), "invalid_value");
  });

  it("enforces directions", () => {
    for (const entry of textEntries) {
      const msg = decode(readText(entry.file));
      const spec = MESSAGES[msg.type];
      for (const direction of ["to_server", "to_browser"] as const) {
        if (spec.direction === "both" || spec.direction === direction) {
          expect(decode(readText(entry.file), { direction })).toEqual(msg);
        } else {
          expectError(() => decode(readText(entry.file), { direction }), "wrong_direction");
        }
      }
    }
  });

  it("reports the remote version", () => {
    const err = expectError(() => decode('{"type":"welcome","protocol_version":7}'), "version_mismatch");
    if (!(err instanceof ProtocolVersionError)) throw new Error("expected a ProtocolVersionError");
    expect(err.remoteVersion).toBe(7);
    expect(versionMismatchReason(1, 7)).toBe("protocol version mismatch: server 1, client 7");
    expect(CLOSE_VERSION_MISMATCH).toBe(4001);
  });

  it("accepts integral numbers for int fields and any key order", () => {
    expect(decode('{"time":1,"seq":3.0,"type":"ping"}')).toEqual({ type: "ping", seq: 3, time: 1 });
    expect(encode(decode('{"time":1,"seq":3.0,"type":"ping"}'))).toBe('{"type":"ping","seq":3,"time":1}');
  });

  it("rejects prototype keys as unknown", () => {
    expectError(() => decode('{"type":"constructor"}'), "unknown_type");
    expectError(() => decode('{"type":"ping","seq":1,"time":1,"__proto__":{}}'), "unknown_field");
  });

  it("decodes from views and rejects misaligned views", () => {
    const buffer = readBinary("messages/state.bin");
    const padded = new Uint8Array(buffer.byteLength + 8);
    padded.set(new Uint8Array(buffer), 4);
    const aligned = decode(new Uint8Array(padded.buffer, 4, buffer.byteLength)) as State;
    expect(aligned.frame.poses.byteOffset).toBe(4 + 24);
    padded.copyWithin(2, 4);
    expectError(() => decode(new Uint8Array(padded.buffer, 2, buffer.byteLength)), "bad_binary");
    expect(decode(new DataView(buffer))).toEqual(decode(buffer));
  });

  it("rejects payloads of other types", () => {
    expectError(() => decode(42 as unknown as string), "malformed");
  });

  it("can skip asset id verification", () => {
    const c = INVALID.find((x) => x.name === "mesh_id_mismatch");
    const data = fromBase64(c?.binary_base64 ?? "");
    expectError(() => decode(data), "invalid_value");
    expect((decode(data, { verifyAssetIds: false }) as Asset).asset.kind).toBe("mesh");
  });
});

describe("encoder", () => {
  it("validates JSON messages before encoding", () => {
    const ping = decodeText("ping") as Ping;
    expectError(() => encode({ ...ping, seq: -1 }), "invalid_value");
    expectError(() => encode({ ...ping, extra: 1 } as unknown as Message), "unknown_field");
    expectError(() => encode({ type: "nope" } as unknown as Message), "unknown_type");
    expectError(() => encode(null as unknown as Message), "wrong_type");
    const input = decodeText("input") as Input;
    expectError(() => encode({ ...input, left: { ...input.left, rot: [0, 0, 0, 2] } }), "invalid_value");
    const scene = decodeText("scene_begin") as SceneBegin;
    const bodies = scene.manifest.bodies.slice(0, 1);
    expectError(() => encode({ ...scene, manifest: { ...scene.manifest, bodies } }), "invalid_value");
  });

  it("orders keys canonically", () => {
    const ping = { time: 0.5, seq: 2, type: "ping" } as const;
    expect(encode(ping)).toBe('{"type":"ping","seq":2,"time":0.5}');
  });

  it("validates state frames", () => {
    const state = decode(readBinary("messages/state.bin")) as State;
    expectError(() => encode({ ...state, frame: { ...state.frame, poses: new Float32Array(6) } }), "invalid_value");
    expectError(() => encode({ ...state, frame: { ...state.frame, seq: -1 } }), "invalid_value");
    expectError(() => encode({ ...state, frame: { ...state.frame, poses: new Float32Array(7).fill(NaN) } }), "invalid_value");
    expectError(() => encode({ ...state, frame: null as unknown as State["frame"] }), "wrong_type");
  });

  it("validates mesh assets", () => {
    const mesh = (decode(readBinary("messages/asset_mesh.bin")) as Asset).asset as MeshAsset;
    const make = (patch: Partial<MeshAsset>): Asset => ({ type: "asset", asset: { ...mesh, ...patch } });
    expectError(() => encode(make({ id: "0".repeat(64) })), "invalid_value");
    expectError(() => encode(make({ vertices: new Float32Array(4) })), "invalid_value");
    expectError(() => encode(make({ faces: new Uint32Array([0, 1, 9]) })), "invalid_value");
    expectError(() => encode(make({ faces: new Uint32Array(2) })), "invalid_value");
    expectError(() => encode(make({ normals: new Float32Array(3) })), "invalid_value");
    expectError(() => encode(make({ uvs: new Float32Array(8).fill(Infinity) })), "invalid_value");
    expectError(() => encode(make({ vertices: new Float32Array(0), faces: new Uint32Array(0) })), "invalid_value");
    const plain = make({ normals: null, uvs: null });
    expectError(() => encode(plain), "invalid_value"); // id no longer matches
    const fixture = (decode(readBinary("messages/asset_mesh_plain.bin")) as Asset).asset as MeshAsset;
    expect(encode(make({ normals: null, uvs: null, id: fixture.id }))).toEqual(
      new Uint8Array(readBinary("messages/asset_mesh_plain.bin")),
    );
  });

  it("validates texture assets", () => {
    const tex = (decode(readBinary("messages/asset_texture_png.bin")) as Asset).asset as TextureAsset;
    const make = (patch: Record<string, unknown>): Asset =>
      ({ type: "asset", asset: { ...tex, ...patch } }) as unknown as Asset;
    expectError(() => encode(make({ width: 0 })), "invalid_value");
    expectError(() => encode(make({ format: "gif" })), "invalid_value");
    expectError(() => encode(make({ format: "jpeg" })), "invalid_value");
    expectError(() => encode(make({ data: [1, 2] })), "wrong_type");
    expectError(() => encode(make({ data: new Uint8Array([0x89]) })), "invalid_value");
    expectError(() => encode(make({ kind: "video" })), "invalid_value");
    expectError(() => encode({ type: "asset", asset: null } as unknown as Message), "wrong_type");
  });
});
