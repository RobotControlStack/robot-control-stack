// End to end: the MuJoCo scene in the built app. The scene frames are real exporter output
// (tests/fixtures/generate_scene_fixtures.py), and the expected world poses of the geoms are MuJoCo's own
// (geom_xpos / geom_xmat), so Python is the ground truth for where everything is drawn.

import type { Page } from "@playwright/test";

import { enterXr, expect, openApp, test } from "./helpers/fixtures";
import type { MockConnection, MockServer } from "./helpers/mock-server";
import {
  fr3Scene,
  geomPose,
  poseError,
  renderNow,
  sceneInfo,
  sendScene,
  sendState,
  shiftedState,
  smallScene,
  waitForScene,
} from "./helpers/scene";
import type { Expected, SceneFixture } from "./helpers/scene";

const POS_TOLERANCE = 1e-4;
const ROT_TOLERANCE = 1e-3;

async function openDebug(page: Page, server: MockServer, params: Record<string, string> = {}): Promise<MockConnection> {
  const conn = await openApp(page, server, { debug: "1", ...params });
  await waitForScene(page, (i) => i.renders > 0);
  return conn;
}

async function showScene(page: Page, conn: MockConnection, fixture: SceneFixture, sceneId?: number): Promise<void> {
  sendScene(conn, fixture, sceneId === undefined ? {} : { sceneId });
  const id = sceneId ?? fixture.manifest.scene_id;
  await waitForScene(page, (i) => i.sceneId === id && i.status.error === null, 60_000);
}

/** Compares the drawn pose of every checked geom with MuJoCo's, for the initial or the moved configuration. */
async function expectGeomPoses(page: Page, expected: Expected, which: "initial" | "moved"): Promise<void> {
  for (const g of expected.checked_geoms) {
    const actual = await geomPose(page, g.index);
    const err = poseError(actual.rcs, g[which]);
    expect.soft(err.pos, `${which} position of geom ${String(g.index)} ${g.name} (${g.type})`).toBeLessThan(POS_TOLERANCE);
    expect.soft(err.rot, `${which} orientation of geom ${String(g.index)} ${g.name} (${g.type})`).toBeLessThan(ROT_TOLERANCE);
  }
}

test.describe("scene transfer", () => {
  test("shows the scene only after scene_end, as one piece", async ({ page, server }) => {
    const fixture = smallScene();
    const conn = await openDebug(page, server);
    await expect(page.getByTestId("scene")).toHaveText("no scene");
    sendScene(conn, fixture, { end: false });
    await expect(page.getByTestId("scene")).toHaveText("receiving scene 7: 3/3 assets");
    await page.waitForTimeout(300);
    let info = await sceneInfo(page);
    expect(info.sceneId).toBeNull();
    expect(info.geoms).toBe(0);
    conn.send({ type: "scene_end", scene_id: 7 });
    info = await waitForScene(page, (i) => i.sceneId === 7);
    const e = fixture.expected;
    expect(info.bodies).toBe(e.bodies);
    expect(info.geoms).toBe(e.geoms);
    expect(info.lights).toBe(e.lights);
    expect(info.rootInRobotFrame).toBe(true);
    // meshes exactly as exported, plus the tessellated primitives
    expect(info.triangles).toBeGreaterThan(e.mesh_geom_triangles);
    expect(info.cachedAssets.slice().sort()).toEqual(e.assets.slice().sort());
    await expect(page.getByTestId("scene")).toHaveText(
      `small (7): ${String(e.bodies)} bodies, ${String(e.geoms)} geoms, ${String(info.triangles)} triangles`,
    );
    await expect(page.getByTestId("stats")).toHaveText(`${String(e.bodies)} bodies · ${String(info.triangles)} triangles · state -`);
    await expect(page.getByTestId("scene-error")).toBeHidden();
    // the desktop camera is framed on the model
    expect(info.camera.target).not.toEqual([0, 0, 0]);
  });

  test("draws every geom where MuJoCo has it, before and after a state frame", async ({ page, server }) => {
    const fixture = smallScene();
    const conn = await openDebug(page, server);
    await showScene(page, conn, fixture);
    // before the first state frame: BodySpec.pos/rot (qpos0)
    await expectGeomPoses(page, fixture.expected, "initial");
    sendState(conn, fixture.stateMoved);
    await waitForScene(page, (i) => i.appliedSeq === 2);
    await expectGeomPoses(page, fixture.expected, "moved");
    // the moved bodies' geoms really moved
    const moved = fixture.expected.checked_geoms.filter((g) => fixture.expected.moved_bodies.includes(g.body));
    expect(moved.length).toBeGreaterThan(2);
    expect(moved.some((g) => poseError(g.moved, g.initial).pos > 0.01)).toBe(true);
  });

  test("a body moved by a state frame moves in the scene and the state rate shows", async ({ page, server }) => {
    const fixture = smallScene();
    const conn = await openDebug(page, server);
    await showScene(page, conn, fixture);
    const crate = fixture.expected.checked_geoms.find((g) => g.name === "crate_mesh");
    if (crate === undefined) throw new Error("fixture lacks crate_mesh");
    const before = await geomPose(page, crate.index);
    for (let seq = 10; seq < 80; seq++) {
      conn.send(shiftedState(fixture, crate.body, [0, 0, (seq - 9) * 0.01], seq));
      await page.waitForTimeout(16);
    }
    await waitForScene(page, (i) => i.appliedSeq === 79);
    const after = await geomPose(page, crate.index);
    expect(after.rcs.pos[2] - before.rcs.pos[2]).toBeCloseTo(0.7, 4);
    expect(after.rcs.pos[0]).toBeCloseTo(before.rcs.pos[0], 5);
    await expect(page.getByTestId("stats")).toHaveText(/state \d+ Hz$/);
  });

  test("tolerates state frames of a new scene before its scene_end and ignores the old scene's", async ({ page, server }) => {
    const fixture = smallScene();
    const conn = await openDebug(page, server);
    await showScene(page, conn, fixture);
    sendScene(conn, fixture, { sceneId: 8, skip: fixture.manifest.assets, end: false });
    sendState(conn, fixture.stateMoved, { sceneId: 7, seq: 4 });
    sendState(conn, fixture.stateMoved, { sceneId: 8, seq: 5 });
    await waitForScene(page, (i) => i.statesReceived + i.statesIgnored === 2);
    const info = await sceneInfo(page);
    expect(info.sceneId).toBe(7);
    expect(info.appliedSeq).toBeNull();
    expect(info.statesIgnored).toBe(1);
    conn.send({ type: "scene_end", scene_id: 8 });
    await waitForScene(page, (i) => i.sceneId === 8 && i.appliedSeq === 5);
    await expectGeomPoses(page, fixture.expected, "moved");
  });

  test("replacing and clearing the scene releases its GPU resources", async ({ page, server }) => {
    const fixture = smallScene();
    const conn = await openDebug(page, server);
    // renderer.info.memory counts what a render uploaded and what was disposed since: render explicitly after
    // every step, with the same camera, so the counts are comparable
    await renderNow(page);
    const baseline = (await sceneInfo(page)).memory;
    await showScene(page, conn, fixture);
    await renderNow(page);
    const first = (await sceneInfo(page)).memory;
    expect(first.geometries).toBeGreaterThan(baseline.geometries);
    expect(first.textures).toBeGreaterThan(baseline.textures);
    // the same model again under a new id: the assets are cached, none are sent
    expect(sendScene(conn, fixture, { sceneId: 8, skip: fixture.manifest.assets })).toBe(0);
    await waitForScene(page, (i) => i.sceneId === 8);
    await renderNow(page);
    expect((await sceneInfo(page)).memory).toEqual(first);
    conn.send({ type: "scene_clear", scene_id: 8 });
    await waitForScene(page, (i) => i.sceneId === null);
    await renderNow(page);
    expect((await sceneInfo(page)).memory).toEqual(baseline);
    await expect(page.getByTestId("scene")).toHaveText("no scene");
  });

  test("reports missing assets, keeps the old scene and closes with 4000", async ({ page, server }) => {
    const fixture = smallScene();
    const conn = await openDebug(page, server);
    await showScene(page, conn, fixture);
    const errors: string[] = [];
    page.on("console", (msg) => {
      if (msg.type() === "error") errors.push(msg.text());
    });
    sendScene(conn, fixture, { sceneId: 9, skip: fixture.manifest.assets, extraAssets: ["ab".repeat(32)] });
    await expect(page.getByTestId("scene-error")).toBeVisible();
    await expect(page.getByTestId("scene-error")).toHaveText(/^Scene error: scene 9 ended with 1 of 4 assets missing \(abababababab\)$/);
    const close = await conn.waitForClose();
    expect(close.code).toBe(4000);
    expect(close.reason).toMatch(/^invalid_value: scene 9 ended with 1 of 4 assets missing/);
    const info = await sceneInfo(page);
    expect(info.sceneId).toBe(7);
    expect(errors.some((e) => e.includes("scene transfer failed"))).toBe(true);
    // and the page reconnects
    await server.connection(1, 5000);
  });

  test("announces cached assets on reconnect, so the server can skip them", async ({ page, server }) => {
    const fixture = smallScene();
    const conn = await openDebug(page, server);
    expect(conn.hello?.cached_assets).toEqual([]);
    await showScene(page, conn, fixture);
    conn.closeWith(1001, "server restart");
    const next = await server.connection(1, 5000);
    expect(next.hello?.cached_assets.slice().sort()).toEqual(fixture.manifest.assets.slice().sort());
    await expect(page.getByTestId("connection")).toHaveText("connected");
    // the old scene stays on screen until the new one is complete
    expect((await sceneInfo(page)).sceneId).toBe(7);
    expect(sendScene(next, fixture, { sceneId: 12, skip: next.hello?.cached_assets ?? [] })).toBe(0);
    await waitForScene(page, (i) => i.sceneId === 12);
    await expectGeomPoses(page, fixture.expected, "initial");
  });
});

test.describe("desktop viewer", () => {
  test.use({ viewport: { width: 1000, height: 700 } });

  test("renders the small scene (screenshot smoke test)", async ({ page, server }, testInfo) => {
    const fixture = smallScene();
    const conn = await openDebug(page, server);
    await showScene(page, conn, fixture);
    await renderNow(page);
    const png = await page.getByTestId("viewport").screenshot();
    await testInfo.attach("desktop-viewer.png", { body: png, contentType: "image/png" });
    // simple pixel statistics instead of a golden image
    const stats = await page.evaluate(async (b64) => {
      const bytes = Uint8Array.from(atob(b64), (c) => c.charCodeAt(0));
      const bitmap = await createImageBitmap(new Blob([bytes], { type: "image/png" }));
      const canvas = new OffscreenCanvas(bitmap.width, bitmap.height);
      const ctx = canvas.getContext("2d");
      if (ctx === null) throw new Error("no 2d context");
      ctx.drawImage(bitmap, 0, 0);
      const { data } = ctx.getImageData(0, 0, bitmap.width, bitmap.height);
      const bg = [data[0] ?? 0, data[1] ?? 0, data[2] ?? 0];
      let differing = 0;
      let reddish = 0;
      const colours = new Set<number>();
      for (let i = 0; i < data.length; i += 4) {
        const r = data[i] ?? 0;
        const g = data[i + 1] ?? 0;
        const b = data[i + 2] ?? 0;
        if (Math.abs(r - (bg[0] ?? 0)) + Math.abs(g - (bg[1] ?? 0)) + Math.abs(b - (bg[2] ?? 0)) > 30) differing += 1;
        if (r > 120 && r > 2.5 * g && r > 2.5 * b) reddish += 1;
        colours.add(((r >> 4) << 8) | ((g >> 4) << 4) | (b >> 4));
      }
      return { pixels: data.length / 4, differing, reddish, colours: colours.size };
    }, png.toString("base64"));
    expect(stats.differing / stats.pixels).toBeGreaterThan(0.05);
    expect(stats.colours).toBeGreaterThan(20);
    // the red base box is visible
    expect(stats.reddish).toBeGreaterThan(50);
  });
});

test.describe("in an emulated XR session", () => {
  test("draws the scene at the robot frame with RCS +z up and hides the floor", async ({ page, server, quest }) => {
    expect(quest).toBeDefined();
    const fixture = smallScene();
    const conn = await openDebug(page, server);
    await showScene(page, conn, fixture);
    expect((await sceneInfo(page)).floorsVisible).toEqual([true]);
    await enterXr(page, conn);
    const info = await waitForScene(page, (i) => i.floorsVisible.every((v) => !v));
    expect(info.rootInRobotFrame).toBe(true);
    expect(info.markerPresent).toBe(true);
    // identity robot frame: at the origin of local-floor, rotated from RCS to WebXR axes
    expect(info.robotRoot.pos).toEqual([0, 0, 0]);
    for (const g of fixture.expected.checked_geoms) {
      const pose = await geomPose(page, g.index);
      const [x, y, z] = pose.rcs.pos;
      // RCS x forward -> -z, y left -> -x, z up -> +y (world up)
      expect(pose.world.pos[0]).toBeCloseTo(-y, 5);
      expect(pose.world.pos[1]).toBeCloseTo(z, 5);
      expect(pose.world.pos[2]).toBeCloseTo(-x, 5);
    }
    const sphere = fixture.expected.checked_geoms.find((g) => g.name === "hand_sphere");
    expect((await geomPose(page, sphere?.index ?? -1)).world.pos[1]).toBeCloseTo(sphere?.initial.pos[2] ?? NaN, 4);
    // state frames are applied in the XR frame loop too
    sendState(conn, fixture.stateMoved);
    await waitForScene(page, (i) => i.appliedSeq === 2);
    await expectGeomPoses(page, fixture.expected, "moved");
  });

  test("shows the floor in AR with ar_floor=1", async ({ page, server, quest }) => {
    expect(quest).toBeDefined();
    const conn = await openDebug(page, server, { ar_floor: "1" });
    await showScene(page, conn, smallScene());
    await enterXr(page, conn);
    await page.waitForTimeout(200);
    expect((await sceneInfo(page)).floorsVisible).toEqual([true]);
  });
});

test.describe("FR3 duo scene", () => {
  test("loads, reports its triangle count and matches MuJoCo", async ({ page, server }, testInfo) => {
    test.setTimeout(240_000);
    const fixture = fr3Scene();
    if ("unavailable" in fixture) {
      test.skip(true, `FR3 fixture unavailable: ${fixture.unavailable}`);
      return;
    }
    const conn = await openDebug(page, server);
    const started = Date.now();
    sendScene(conn, fixture);
    const info = await waitForScene(page, (i) => i.sceneId === fixture.manifest.scene_id, 180_000);
    const loadMs = Date.now() - started;
    const e = fixture.expected;
    // exported without simplification: the geometric comparison holds mesh by mesh
    expect(e.simplified).toBe(false);
    expect(info.bodies).toBe(e.bodies);
    expect(info.geoms).toBe(e.geoms);
    // only meshes in this scene: the triangle count is exactly the exporter's
    expect(e.primitive_geoms).toBe(0);
    expect(info.triangles).toBe(e.mesh_geom_triangles);
    const drawn = await renderNow(page);
    const report =
      `FR3 duo: ${(fixture.bytes / 1e6).toFixed(1)} MB in ${String(e.assets.length)} assets, loaded in ${String(loadMs)} ms ` +
      `(build ${String(Math.round(info.status.shown?.buildMs ?? -1))} ms after scene_end); ${String(info.triangles)} triangles in the scene, ` +
      `${String(drawn.triangles)} drawn by the renderer in ${String(drawn.calls)} draw calls`;
    console.log(report);
    testInfo.annotations.push({ type: "fr3-load", description: report });
    expect(drawn.triangles).toBeGreaterThan(0);
    await expectGeomPoses(page, e, "initial");
    sendState(conn, fixture.stateMoved);
    await waitForScene(page, (i) => i.appliedSeq === 2);
    await expectGeomPoses(page, e, "moved");
  });

  test("the simplified scene loads within the exporter's triangle budget and matches MuJoCo", async ({ page, server }, testInfo) => {
    test.setTimeout(240_000);
    const fixture = fr3Scene("fr3-duo-simplified");
    if ("unavailable" in fixture) {
      test.skip(true, `FR3 fixture unavailable: ${fixture.unavailable}`);
      return;
    }
    const e = fixture.expected;
    expect(e.simplified).toBe(true);
    expect(e.max_triangles).not.toBeNull();
    expect(e.budget_met).toBe(true);
    const conn = await openDebug(page, server);
    sendScene(conn, fixture);
    const info = await waitForScene(page, (i) => i.sceneId === fixture.manifest.scene_id, 180_000);
    expect(info.bodies).toBe(e.bodies);
    expect(info.geoms).toBe(e.geoms);
    // the three.js scene's triangles are exactly what the exporter reports as rendered, within its budget
    expect(info.triangles).toBe(e.rendered_triangles);
    expect(info.triangles).toBe(e.mesh_geom_triangles);
    expect(info.triangles).toBeLessThanOrEqual(e.max_triangles ?? 0);
    expect(info.triangles).toBeLessThan(e.rendered_triangles_before);
    const drawn = await renderNow(page);
    const report =
      `FR3 duo simplified: ${(fixture.bytes / 1e6).toFixed(1)} MB, ${String(info.triangles)} triangles ` +
      `(budget ${String(e.max_triangles)}, ${String(e.rendered_triangles_before)} before), ` +
      `${String(drawn.triangles)} drawn in ${String(drawn.calls)} draw calls`;
    console.log(report);
    testInfo.annotations.push({ type: "fr3-simplified-load", description: report });
    await expectGeomPoses(page, e, "initial");
  });
});

