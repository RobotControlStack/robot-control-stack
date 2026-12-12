import { describe, expect, it, vi } from "vitest";

import { Emitter } from "../../../src/util/emitter";
import { truncateUtf8 } from "../../../src/util/text";

describe("Emitter", () => {
  it("calls listeners in order with the payload and removes them", () => {
    const emitter = new Emitter<{ a: number; b: string }>();
    const calls: string[] = [];
    const off1 = emitter.on("a", (n) => calls.push(`1:${String(n)}`));
    emitter.on("a", (n) => calls.push(`2:${String(n)}`));
    emitter.emit("a", 5);
    off1();
    emitter.emit("a", 6);
    emitter.emit("b", "no listener for b, no error");
    expect(calls).toEqual(["1:5", "2:5", "2:6"]);
  });

  it("tolerates a listener that removes itself during emit", () => {
    const emitter = new Emitter<{ a: null }>();
    const second = vi.fn();
    const off = emitter.on("a", () => {
      off();
    });
    emitter.on("a", second);
    emitter.emit("a", null);
    emitter.emit("a", null);
    expect(second).toHaveBeenCalledTimes(2);
  });
});

describe("truncateUtf8", () => {
  it("keeps short text", () => {
    expect(truncateUtf8("abc", 3)).toBe("abc");
  });

  it("cuts at the byte limit without splitting a code point", () => {
    expect(truncateUtf8("abcdef", 4)).toBe("abcd");
    // "ä" is 2 bytes, "😀" is 4 bytes
    expect(truncateUtf8("aää", 4)).toBe("aä");
    expect(truncateUtf8("a😀b", 4)).toBe("a");
    expect(new TextEncoder().encode(truncateUtf8("x".repeat(200), 123)).length).toBe(123);
  });
});
