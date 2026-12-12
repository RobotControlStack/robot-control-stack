import { createHash } from "node:crypto";
import { describe, expect, it } from "vitest";

import { sha256, sha256Hex, toHex } from "../../../src/protocol/sha256";

function reference(data: Uint8Array): string {
  return createHash("sha256").update(data).digest("hex");
}

describe("sha256", () => {
  it("matches the FIPS test vectors", () => {
    const enc = new TextEncoder();
    expect(sha256Hex(enc.encode(""))).toBe("e3b0c44298fc1c149afbf4c8996fb92427ae41e4649b934ca495991b7852b855");
    expect(sha256Hex(enc.encode("abc"))).toBe("ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad");
    expect(sha256Hex(enc.encode("abcdbcdecdefdefgefghfghighijhijkijkljklmklmnlmnomnopnopq"))).toBe(
      "248d6a61d20638b8e5c026930c3e6039a33ce45964ff2167f6ecedd419db06c1",
    );
  });

  it("matches node's crypto for every length around the block boundaries", () => {
    const data = new Uint8Array(300);
    for (let i = 0; i < data.length; i++) data[i] = (i * 31 + 7) & 0xff;
    for (let n = 0; n <= 200; n++) {
      expect(sha256Hex(data.subarray(0, n))).toBe(reference(data.subarray(0, n)));
    }
    // a view with an offset into a larger buffer
    expect(sha256Hex(data.subarray(13, 213))).toBe(reference(data.subarray(13, 213)));
  });

  it("hashes a larger buffer", () => {
    const data = new Uint8Array(1 << 20).map((_, i) => i % 251);
    expect(toHex(sha256(data))).toBe(reference(data));
  });
});
