// End to end against the real Python server: MujocoPublisher with a small MJCF (one geom of every type, a
// textured mesh, lights). The three.js scene must match the poses MuJoCo computes from mjData, initially and
// after joints move; late joiners, reconnects with the asset cache, and replacing and clearing the scene.
// The FR3 duo scene is in fr3.spec.ts (one FR3 backend at a time).

import type { SceneInfo } from "../helpers/backend";
import { poll } from "../helpers/backend";
import { expect, openReal, test } from "../helpers/real";
import { waitForPoses } from "../helpers/real-scene";
import { sceneInfo, waitForScene } from "../helpers/scene";

interface Frames {
  client_id: number;
  role: string;
  sent: Record<string, number | undefined>;
}

async function frames(backend: Parameters<typeof openReal>[1]): Promise<Frames[]> {
  return backend.request<Frames[]>("frames");
}

test.describe("MujocoPublisher scene in the browser", () => {
  test("draws every geom where MuJoCo has it, initially and after the joints move", async ({ page, backend }) => {
    const scene = await backend.request<SceneInfo>("scene", { model: "small" });
    await openReal(page, backend);
    await expect(page.getByTestId("mode")).toHaveText("simulation");
    const info = await waitForScene(page, (i) => i.sceneId === scene.scene_id && i.appliedSeq !== null);
    expect(info.bodies).toBe(scene.bodies);
    expect(info.geoms).toBe(scene.geoms);
    await waitForPoses(page, scene.expected);

    const moved = await backend.request<SceneInfo["expected"]>("scene_move", { seed: 5 });
    // the joints really moved something
    const shift = Math.max(...moved.map((g, i) => Math.hypot(...g.pos.map((v, k) => v - (scene.expected[i]?.pos[k] ?? 0)))));
    expect(shift).toBeGreaterThan(0.01);
    await waitForPoses(page, moved);
    await expect(page.getByTestId("scene")).toHaveText(/state \d+ Hz/);

    const back = await backend.request<SceneInfo["expected"]>("scene_move", { seed: 0 });
    await waitForPoses(page, back);
  });

  test("a page that connects later gets the scene and the current poses", async ({ page, backend, context }) => {
    await backend.request<SceneInfo>("scene", { model: "small" });
    await openReal(page, backend);
    await waitForScene(page, (i) => i.appliedSeq !== null);
    const moved = await backend.request<SceneInfo["expected"]>("scene_move", { seed: 3 });
    await waitForPoses(page, moved);
    const late = await context.newPage();
    await openReal(late, backend, { role: "viewer" });
    await waitForScene(late, (i) => i.appliedSeq !== null);
    await waitForPoses(late, moved);
    await late.close();
  });

  test("a reconnecting page announces its cached assets and the server sends none again", async ({ page, backend }) => {
    const scene = await backend.request<SceneInfo>("scene", { model: "small" });
    expect(scene.assets.length).toBeGreaterThan(0);
    await openReal(page, backend);
    await waitForScene(page, (i) => i.appliedSeq !== null);
    const first = (await frames(backend))[0] as Frames;
    expect((first.sent.mesh ?? 0) + (first.sent.texture ?? 0)).toBe(scene.assets.length);
    expect((await sceneInfo(page)).cachedAssets.sort()).toEqual([...scene.assets].sort());

    await backend.request("drop_operator", { mode: "abort" });
    await expect(page.getByTestId("close")).toHaveText(/^1006/);
    await expect(page.getByTestId("connection")).toHaveText("connected", { timeout: 5000 });
    const second = await poll(async () => (await frames(backend)).find((f) => f.client_id !== first.client_id && (f.sent.scene_end ?? 0) > 0));
    expect(second.sent.scene_begin).toBe(1);
    expect(second.sent.mesh ?? 0).toBe(0);
    expect(second.sent.texture ?? 0).toBe(0);
    await waitForScene(page, (i) => i.sceneId === scene.scene_id && i.appliedSeq !== null);
    await waitForPoses(page, scene.expected);
  });

  test("a new scene of the same model reuses the assets; clearing removes it", async ({ page, backend }) => {
    const scene = await backend.request<SceneInfo>("scene", { model: "small" });
    await openReal(page, backend);
    await waitForScene(page, (i) => i.sceneId === scene.scene_id && i.appliedSeq !== null);
    const replaced = await backend.request<SceneInfo>("scene", { model: "small" });
    expect(replaced.scene_id).not.toBe(scene.scene_id);
    await waitForScene(page, (i) => i.sceneId === replaced.scene_id && i.appliedSeq !== null);
    await waitForPoses(page, replaced.expected);
    const sent = ((await frames(backend))[0] as Frames).sent;
    expect(sent.scene_begin).toBe(2);
    expect((sent.mesh ?? 0) + (sent.texture ?? 0)).toBe(scene.assets.length); // only the first transfer
    // the old scene published its clear before the new one began: nothing of it is left
    expect(sent.scene_clear ?? 0).toBeLessThanOrEqual(1);

    await backend.request("scene_close");
    await expect(page.getByTestId("scene")).toHaveText("no scene");
    await expect(page.getByTestId("mode")).toHaveText("simulation"); // the mode is fixed per connection
    const info = await sceneInfo(page);
    expect(info.sceneId).toBeNull();
    expect(info.memory.geometries).toBeLessThan(5);
  });
});
