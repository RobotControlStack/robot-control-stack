import { expect, test } from "@playwright/test";

test("serves the built app and renders the title", async ({ page }) => {
  await page.goto("/");
  await expect(page).toHaveTitle("RCS WebXR");
  await expect(page.getByRole("heading", { level: 1 })).toHaveText("RCS WebXR");
});
