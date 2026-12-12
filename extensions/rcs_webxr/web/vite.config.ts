import { readFileSync, readdirSync } from "node:fs";
import { createRequire } from "node:module";
import { dirname, join } from "node:path";
import { fileURLToPath } from "node:url";
import { defineConfig } from "vite";
import type { Plugin } from "vite";

// The bundle is written into the Python package so that it ships in the wheel.
const outDir = fileURLToPath(new URL("../src/rcs_webxr/web_dist", import.meta.url));

/** File name of the license notices of the npm packages bundled into the app (written next to index.html). */
const NOTICES_FILE = "THIRD_PARTY_NOTICES.txt";
const LICENSE_FILE = /^(licen[cs]e|copying|notice)(\.|$)/i;
const OWN_LICENSE_END = "\n# Licenses of bundled dependencies";

/**
 * The package directory (`.../node_modules/<name>` or `.../node_modules/@scope/<name>`) of a module id. Vite's own
 * virtual modules (`\0vite/...`, e.g. the modulepreload polyfill it injects) belong to the vite package.
 */
function packageDir(id: string): string | null {
  if (id.startsWith("\0vite/")) return dirname(createRequire(import.meta.url).resolve("vite/package.json"));
  const path = id.replace(/\\/g, "/").split("?")[0] ?? "";
  const marker = "/node_modules/";
  const at = path.lastIndexOf(marker);
  if (at < 0) return null;
  const parts = path.slice(at + marker.length).split("/");
  const name = parts[0]?.startsWith("@") === true ? parts.slice(0, 2) : parts.slice(0, 1);
  return path.slice(0, at + marker.length) + name.join("/");
}

/**
 * Writes the name, version, license and license text of every npm package that ends up in the bundle (three.js)
 * to `THIRD_PARTY_NOTICES.txt` in the output. The build fails if a bundled package has no license file, so a new
 * dependency cannot ship without its notice.
 */
function thirdPartyNotices(): Plugin {
  return {
    name: "rcs-webxr-third-party-notices",
    apply: "build",
    generateBundle(_options, bundle) {
      const dirs = new Set<string>();
      for (const output of Object.values(bundle)) {
        if (output.type !== "chunk") continue;
        for (const id of Object.keys(output.modules)) {
          const dir = packageDir(id);
          if (dir !== null) dirs.add(dir);
        }
      }
      const sections = [...dirs].sort().map((dir) => {
        const pkg = JSON.parse(readFileSync(join(dir, "package.json"), "utf8")) as {
          name: string;
          version: string;
          license?: string;
          homepage?: string;
        };
        const files = readdirSync(dir).filter((file) => LICENSE_FILE.test(file)).sort();
        if (files.length === 0) this.error(`${pkg.name} is bundled but has no license file in ${dir}`);
        const header = [`${pkg.name} ${pkg.version}`, `License: ${pkg.license ?? "see below"}`];
        if (pkg.homepage !== undefined) header.push(`Homepage: ${pkg.homepage}`);
        // vite's license file goes on with the licenses of the packages bundled into vite itself, none of which is
        // part of this bundle: keep vite's own license
        const texts = files.map((file) => readFileSync(join(dir, file), "utf8").split(OWN_LICENSE_END)[0]?.trim() ?? "");
        return [...header, "", ...texts].join("\n");
      });
      const intro =
        "Third-party software bundled into the rcs_webxr browser app (web_dist).\n" +
        "Each package is distributed under its own license, reproduced below.";
      const rule = `\n\n${"-".repeat(80)}\n\n`;
      this.emitFile({ type: "asset", fileName: NOTICES_FILE, source: [intro, ...sections].join(rule) + "\n" });
    },
  };
}

export default defineConfig({
  // relative asset paths: the Python server may mount the app under any path
  base: "./",
  plugins: [thirdPartyNotices()],
  build: {
    outDir,
    emptyOutDir: true,
  },
  preview: {
    port: 4173,
    strictPort: true,
  },
});
