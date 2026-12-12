// Entry point: reads the page parameters, checks WebXR support, and wires the app controller to the DOM
// and to a browser WebSocket.

import "./style.css";

import { AppController } from "./app/controller";
import { parseParams } from "./app/params";
import { Connection } from "./net/connection";
import { headsetNow } from "./net/clock";
import { ShellView } from "./ui/shell";

async function immersiveArSupported(): Promise<boolean> {
  const xr = navigator.xr;
  if (xr === undefined) return false;
  try {
    return await xr.isSessionSupported("immersive-ar");
  } catch {
    return false;
  }
}

async function main(): Promise<void> {
  const root = document.getElementById("app");
  if (root === null) throw new Error("missing #app element");
  const params = parseParams(window.location);
  const xrSupported = await immersiveArSupported();
  const connection = new Connection({
    url: params.wsUrl,
    hello: () => ({
      device_name: params.deviceName,
      role: params.role,
      xr_available: xrSupported,
      cached_assets: [],
    }),
    createSocket: (url) => new WebSocket(url),
    timers: {
      setTimeout: (fn, ms) => window.setTimeout(fn, ms),
      clearTimeout: (id) => {
        window.clearTimeout(id as number);
      },
      setInterval: (fn, ms) => window.setInterval(fn, ms),
      clearInterval: (id) => {
        window.clearInterval(id as number);
      },
    },
    now: headsetNow,
  });
  const app = new AppController({ params, xrSupported, connection });
  const view = new ShellView(root, {
    enterXr: () => {
      // the immersive-ar session is added in the XR layer
    },
    reconnect: () => {
      connection.reconnect();
    },
  });
  view.render(app.model);
  app.events.on("change", (model) => {
    view.render(model);
  });
  window.addEventListener("pagehide", () => {
    connection.stop();
  });
  app.start();
}

void main();
