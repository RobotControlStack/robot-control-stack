import { describe, expect, it } from "vitest";

import { RESET_IDS, RESET_SPEC, resetAnswer } from "../../../src/menu/reset-popup";
import { layoutPanel } from "../../../src/panel/layout";

describe("reset pop-up", () => {
  it("says what happened and has exactly two answers", () => {
    const items = RESET_SPEC.rows.flatMap((r) => r.items);
    expect(items.map((i) => i.text)).toContain("The robot frame may have moved.");
    expect(items.filter((i) => i.kind === "button").map((i) => [i.id, i.text])).toEqual([
      [RESET_IDS.realign, "Realign now"],
      [RESET_IDS.frameOk, "Frame is still correct"],
    ]);
    expect(layoutPanel(RESET_SPEC).boxes).toHaveLength(items.length);
  });

  it("maps clicks to answers", () => {
    expect(resetAnswer({ type: "click", id: RESET_IDS.realign })).toBe("realign");
    expect(resetAnswer({ type: "click", id: RESET_IDS.frameOk })).toBe("frame_ok");
    expect(resetAnswer({ type: "press", id: RESET_IDS.frameOk })).toBeNull();
    expect(resetAnswer({ type: "click", id: "reset-title" })).toBeNull();
  });
});
