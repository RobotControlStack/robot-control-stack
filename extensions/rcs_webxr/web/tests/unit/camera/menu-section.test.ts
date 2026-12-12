import { describe, expect, it } from "vitest";

import { CameraMenuSection, convergenceId } from "../../../src/camera/menu-section";
import { CameraWindows } from "../../../src/camera/windows";
import { Menu } from "../../../src/menu/menu";
import { videoWindow } from "./fixtures";

function build() {
  const model = new CameraWindows<string>();
  const section = new CameraMenuSection(model);
  let changes = 0;
  section.onChange(() => (changes += 1));
  return { model, section, changes: () => changes };
}

function ids(section: CameraMenuSection<string>): string[] {
  return section.rows().flatMap((r) => r.items.map((i) => i.id));
}

describe("CameraMenuSection convergence", () => {
  it("has a convergence stepper per stereo window", () => {
    const { model, section } = build();
    model.tracks.setWindows([videoWindow("wrist", "0"), videoWindow("head", "1", { stereo: true })]);
    const id = convergenceId("head");
    expect(ids(section)).toEqual([`${id}-label`, `${id}-m10`, `${id}-m1`, `${id}-value`, `${id}-p1`, `${id}-p10`]);
    expect(section.rows()).toBe(section.rows());
  });

  it("steps convergence on press and repeat, not on release", () => {
    const { model, section } = build();
    model.tracks.setWindows([videoWindow("head", "1", { stereo: true })]);
    const id = convergenceId("head");
    expect(section.handle({ type: "press", id: `${id}-p10` })).toBe(true);
    expect(section.handle({ type: "repeat", id: `${id}-p1` })).toBe(true);
    expect(section.handle({ type: "release", id: `${id}-p1` })).toBe(true);
    expect(model.get("head")?.convergence).toBe(11);
    const value = section.rows()[0]?.items.find((i) => i.id === `${id}-value`);
    expect(value?.text).toBe("+1.1 %");
    expect(section.handle({ type: "click", id: "close" })).toBe(false);
  });

  it("reports changes of its rows only", () => {
    const { model, section, changes } = build();
    section.rows();
    model.tracks.setWindows([videoWindow("head", "1", { stereo: true })]);
    expect(changes()).toBe(1);
    // a track arriving changes the model but not the rows
    model.tracks.addTrack("1", "t");
    expect(changes()).toBe(1);
    model.stepConvergence("head", 1);
    expect(changes()).toBe(2);
  });

  it("plugs into the menu", () => {
    const { model, section } = build();
    const menu = new Menu({ close: () => undefined, exitXr: () => undefined, stepOffset: () => undefined, offsetDone: () => undefined, resetOffset: () => undefined });
    menu.setCameraWindows(section);
    model.tracks.setWindows([videoWindow("head", "1", { stereo: true })]);
    const all = menu.spec().rows.flatMap((r) => r.items.map((i) => i.id));
    expect(all).toContain(`${convergenceId("head")}-value`);
    menu.activate(`${convergenceId("head")}-p10`, true);
    expect(model.get("head")?.convergence).toBe(10);
  });
});
