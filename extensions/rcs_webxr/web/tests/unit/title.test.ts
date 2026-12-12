import { describe, expect, it } from "vitest";

import { APP_TITLE } from "../../src/title";

describe("app title", () => {
  it("names the app", () => {
    expect(APP_TITLE).toBe("RCS WebXR");
  });
});
