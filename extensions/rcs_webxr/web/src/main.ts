// Entry point: reads the page parameters, checks WebXR support, and wires the app controller to the DOM,
// a browser WebSocket, the three.js view and the WebXR session.

import "./style.css";

import { AppController } from "./app/controller";
import { parseParams } from "./app/params";
import { headsetNow } from "./net/clock";
import { Connection } from "./net/connection";
import { View } from "./render/view";
import { ShellView } from "./ui/shell";
import { StaticRobotFrame } from "./xr/robot-frame";
import type { RobotFrame } from "./xr/robot-frame";
import { sampleFrame } from "./xr/sample";
import { XrSessionManager } from "./xr/session";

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
  const robotFrame: RobotFrame = new StaticRobotFrame();
  const app = new AppController({
    params,
    xrSupported,
    connection,
    robotFrame,
    now: headsetNow,
    timeOrigin: performance.timeOrigin,
  });

  let xrSession: XrSessionManager | null = null;
  const shell = new ShellView(root, {
    enterXr: () => {
      xrSession?.enter().catch((err: unknown) => {
        shell.showMessage(`Could not start AR: ${err instanceof Error ? err.message : String(err)}`);
      });
    },
    exitXr: () => {
      void xrSession?.exit();
    },
    reconnect: () => {
      connection.reconnect();
    },
    acknowledgeReset: (answer) => {
      app.acknowledgeReset(answer);
    },
  });
  shell.render(app.model);
  if (params.wsWarning !== null) {
    shell.showWarning(params.wsWarning);
    console.warn(`rcs_webxr: ${params.wsWarning}`);
  }
  app.events.on("change", (model) => {
    shell.render(model);
  });
  app.events.on("sendError", (err) => {
    console.error("rcs_webxr: message not sent", err);
  });

  const view = new View(shell.viewport);
  view.setRobotFrame(robotFrame.pose);
  robotFrame.onChange((pose) => {
    view.setRobotFrame(pose);
    view.render();
  });
  xrSession = new XrSessionManager(view.renderer, {
    onEntered: () => {
      shell.showMessage("");
      app.state.xrEntered();
    },
    onExited: () => {
      app.state.xrExited();
      view.resize();
    },
    onVisibility: (state) => {
      app.state.setVisibility(state);
    },
    onReset: () => {
      app.state.trackingReset();
    },
    onFrame: (time, frame, referenceSpace) => {
      robotFrame.update(frame, referenceSpace);
      app.onXrFrame(sampleFrame(frame, referenceSpace, time));
      view.setRobotFrame(robotFrame.pose);
      view.render();
    },
  });

  // small hook for debugging in the browser console and for the end-to-end tests
  Object.assign(window, { rcsWebxr: { app, acknowledgeReset: app.acknowledgeReset.bind(app) } });
  window.addEventListener("pagehide", () => {
    connection.stop();
  });
  app.start();
}

void main();
