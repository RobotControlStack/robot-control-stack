import { describe, expect, it } from "vitest";

import { CAMERA_IDS, CameraMenuSection, convergenceId, showId } from "../../../src/camera/menu-section";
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
  it("has a show toggle per window, a convergence stepper per stereo window and the layout controls", () => {
    const { model, section } = build();
    expect(section.rows()).toEqual([]);
    model.tracks.setWindows([videoWindow("wrist", "0"), videoWindow("head", "1", { stereo: true })]);
    const id = convergenceId("head");
    expect(ids(section)).toEqual([
      showId("wrist"),
      showId("head"),
      `${id}-label`,
      `${id}-m10`,
      `${id}-m1`,
      `${id}-value`,
      `${id}-p1`,
      `${id}-p10`,
      CAMERA_IDS.arrange,
      CAMERA_IDS.faceViewer,
      CAMERA_IDS.resetLayout,
    ]);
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
    const value = section.rows()[1]?.items.find((i) => i.id === `${id}-value`);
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

describe("CameraMenuSection layout controls", () => {
  const item = (section: CameraMenuSection<string>, id: string) => section.rows().flatMap((r) => r.items).find((i) => i.id === id);

  it("shows and hides windows on click", () => {
    const { model, section } = build();
    model.tracks.setWindows([videoWindow("wrist", "0")]);
    expect(section.handle({ type: "press", id: showId("wrist") })).toBe(true);
    expect(model.get("wrist")?.visible).toBe(true);
    section.handle({ type: "click", id: showId("wrist") });
    expect(model.get("wrist")?.visible).toBe(false);
    expect(item(section, showId("wrist"))?.on).toBe(false);
  });

  it("switches arrange mode and face-me, with a hint while arranging", () => {
    const { model, section } = build();
    model.tracks.setWindows([videoWindow("wrist", "0")]);
    const modes: boolean[] = [];
    section.events.on("arrange", (on) => modes.push(on));
    expect(section.handle({ type: "press", id: CAMERA_IDS.arrange })).toBe(true);
    expect(section.arranging).toBe(false);
    section.handle({ type: "click", id: CAMERA_IDS.arrange });
    expect(section.arranging).toBe(true);
    expect(item(section, CAMERA_IDS.hint)).toBeDefined();
    section.setArranging(true);
    section.handle({ type: "click", id: CAMERA_IDS.arrange });
    expect(modes).toEqual([true, false]);
    expect(section.faceViewer).toBe(true);
    expect(section.handle({ type: "release", id: CAMERA_IDS.faceViewer })).toBe(true);
    section.handle({ type: "click", id: CAMERA_IDS.faceViewer });
    expect(section.faceViewer).toBe(false);
    section.setFaceViewer(false);
    expect(item(section, CAMERA_IDS.faceViewer)?.on).toBe(false);
  });

  it("enables Reset layout once a window was moved or scaled, and resets", () => {
    const { model, section } = build();
    model.tracks.setWindows([videoWindow("wrist", "0")]);
    expect(item(section, CAMERA_IDS.resetLayout)?.enabled).toBe(false);
    model.place("wrist", { scale: 2 });
    expect(item(section, CAMERA_IDS.resetLayout)?.enabled).toBe(true);
    expect(section.handle({ type: "press", id: CAMERA_IDS.resetLayout })).toBe(true);
    expect(model.get("wrist")?.scale).toBe(2);
    section.handle({ type: "click", id: CAMERA_IDS.resetLayout });
    expect(model.get("wrist")?.scale).toBe(1);
  });
});
