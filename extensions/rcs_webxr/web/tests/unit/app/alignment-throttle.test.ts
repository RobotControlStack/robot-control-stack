import { describe, expect, it } from "vitest";

import { AlignmentThrottle, MIN_INTERVAL } from "../../../src/app/alignment-throttle";
import type { AlignmentEvent } from "../../../src/xr/aligned-frame";

function ev(x: number, final = false, method: AlignmentEvent["method"] = "offset"): AlignmentEvent {
  return { method, pose: [x, 0, 0, 0, 0, 0, 1], persistent: false, final };
}

describe("AlignmentThrottle", () => {
  it("sends the first change at once and holds the newest one back until the interval passed", () => {
    const t = new AlignmentThrottle();
    expect(t.offer(ev(1), 0)).toEqual(ev(1));
    expect(t.offer(ev(2), 0.02)).toBeNull();
    expect(t.offer(ev(3), 0.05)).toBeNull();
    expect(t.poll(0.09)).toBeNull();
    expect(t.poll(MIN_INTERVAL)).toEqual(ev(3));
    expect(t.poll(0.5)).toBeNull();
    expect(t.offer(ev(4), 0.5)).toEqual(ev(4));
  });

  it("never holds back a final event or another method, and drops what waits on the end of the session", () => {
    const t = new AlignmentThrottle();
    t.offer(ev(1), 0);
    expect(t.offer(ev(2), 0.01)).toBeNull();
    expect(t.offer(ev(3, true), 0.02)).toEqual(ev(3, true));
    expect(t.poll(1)).toBeNull();
    expect(t.offer(ev(4, true, "manual"), 1.01)).toEqual(ev(4, true, "manual"));
    expect(t.offer(ev(5), 1.02)).toBeNull();
    t.reset();
    expect(t.poll(5)).toBeNull();
    expect(t.offer(ev(6), 5)).toEqual(ev(6));
  });

  it("keeps at most 10 messages per second under a stream of changes", () => {
    const t = new AlignmentThrottle();
    let sent = 0;
    for (let i = 0; i < 300; i++) {
      const now = i / 120;
      if (t.offer(ev(i), now) !== null) sent += 1;
      if (t.poll(now) !== null) sent += 1;
    }
    // 2.5 s of changes at 120 Hz
    expect(sent).toBeLessThanOrEqual(26);
    expect(sent).toBeGreaterThanOrEqual(24);
  });
});
