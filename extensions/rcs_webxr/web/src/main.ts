// Entry point: reads the page parameters, checks WebXR support, and wires the app controller to the DOM,
// a browser WebSocket, the three.js view and the WebXR session.

import "./style.css";

import type { ResetAnswer } from "./app/app-state";
import { AppController } from "./app/controller";
import { parseParams } from "./app/params";
import { Feedback } from "./app/feedback";
import { UiController } from "./app/ui-controller";
import { headsetNow, headsetSeconds } from "./net/clock";
import { Connection } from "./net/connection";
import { createSceneDebug } from "./render/debug";
import { createUiDebug } from "./render/ui-debug";
import { View } from "./render/view";
import { FeedbackView, XrUiView } from "./render/xr-ui-view";
import { AssetCache } from "./scene/asset-cache";
import { SceneController, sceneStatusText, statsText } from "./scene/controller";
import { decodeTexture } from "./scene/texture-decode";
import { PanelDom } from "./ui/panel-dom";
import { ShellView } from "./ui/shell";
import { AlignedRobotFrame } from "./xr/aligned-frame";
import { AlignmentStore, serverKey } from "./xr/alignment-store";
import { webxrAnchorApi } from "./xr/anchors-webxr";
import { selectControllers } from "./xr/gamepad";
import { HapticPlayer } from "./xr/haptics";
import type { HapticGamepadLike } from "./xr/haptics";
import { sampleFrame } from "./xr/sample";
import type { XrInputSourceLike } from "./xr/sample";
import { XrSessionManager } from "./xr/session";
import { webrtcPeerFactory } from "./camera/peer-webrtc";
import { VideoSignalling } from "./camera/signalling";
import { CameraWindows } from "./camera/windows";
import { LayoutStore } from "./camera/layout-store";
import { CameraMenuSection } from "./camera/menu-section";
import { createCameraDebug } from "./render/camera-debug";
import { CameraView } from "./render/camera-view";

async function immersiveArSupported(): Promise<boolean> {
  const xr = navigator.xr;
  if (xr === undefined) return false;
  try {
    return await xr.isSessionSupported("immersive-ar");
  } catch {
    return false;
  }
}

/** `window.localStorage`, or null where it is unavailable (some private modes throw on access). */
function localStorageOrNull(): Storage | null {
  try {
    return window.localStorage;
  } catch {
    return null;
  }
}

async function main(): Promise<void> {
  const root = document.getElementById("app");
  if (root === null) throw new Error("missing #app element");
  const params = parseParams(window.location);
  const xrSupported = await immersiveArSupported();
  // assets received on any connection of this page; announced in every hello
  const assetCache = new AssetCache();
  const connection = new Connection({
    url: params.wsUrl,
    hello: () => ({
      device_name: params.deviceName,
      role: params.role,
      xr_available: xrSupported,
      cached_assets: assetCache.ids(),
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
  // the alignment (persistent anchor handle, offset, "Keep level") is remembered per server
  const alignmentStore = new AlignmentStore(localStorageOrNull(), serverKey(params.wsUrl));
  const robotFrame = new AlignedRobotFrame(alignmentStore);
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
      uiController.acknowledgeReset(answer);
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

  // the menu window: in the headset as panels in the scene, on the page as HTML (same state machine)
  const uiController = new UiController(app, robotFrame, {
    exitXr: () => {
      void xrSession?.exit();
    },
    store: alignmentStore,
  });
  const uiView = new XrUiView(uiController.ui, (id) => uiController.metersPerPixel(id));
  view.scene.add(uiView.group);
  // status line and recording dot: in the headset and on the page
  const feedback = new Feedback(app, robotFrame);
  const feedbackView = new FeedbackView();
  view.scene.add(feedbackView.group);
  shell.renderStatusLine(feedback.line);
  feedback.events.on("change", (line) => {
    shell.renderStatusLine(line);
  });
  const menuDom = new PanelDom(shell.menu, "menu", (id, repeat) => {
    uiController.menu.activate(id, repeat);
  });
  menuDom.render(uiController.menu.spec());
  uiController.menu.events.on("change", () => {
    menuDom.render(uiController.menu.spec());
  });

  const scene = new SceneController({
    parent: view.robotRoot,
    cache: assetCache,
    decodeTexture: (asset) => decodeTexture(asset),
    showFloorInXr: params.showFloorInXr,
    onState: () => {
      view.requestRender();
    },
  });
  // the newest state frame is written into the bodies right before each render (desktop and XR frames)
  view.beforeRender = () => {
    scene.applyState();
  };
  // camera windows: textures are updated when their video has a new frame; the desktop viewer renders then
  const videoFrames = (): void => {
    requestAnimationFrame(videoFrames);
    if (view.renderer.xr.isPresenting || !cameraView.playing) return;
    if (cameraView.poll(performance.now() / 1000)) view.render();
  };
  requestAnimationFrame(videoFrames);
  // a refused autoplay is retried on the next user gesture
  for (const type of ["pointerdown", "keydown"] as const) {
    window.addEventListener(type, () => {
      cameraView.retryPlay();
    });
  }
  shell.renderScene(sceneStatusText(scene.status), null);
  view.setStats(statsText(scene.status));
  scene.events.on("change", (status) => {
    shell.renderScene(sceneStatusText(status), status.error);
    view.setStats(statsText(status));
    view.requestRender();
  });
  // the desktop camera is framed on the first scene of a model; replacing the scene of the same model keeps
  // the user's view
  let framedModel: string | null = null;
  scene.events.on("shown", (built) => {
    const m = built.manifest;
    if (m.name === framedModel) return;
    framedModel = m.name;
    view.frame(m.center, m.extent);
  });
  scene.events.on("transferError", (error) => {
    // a server bug (protocol/README.md section 6): keep the old scene, report, close with 4000
    console.error(`rcs_webxr: scene transfer failed: ${error.message}`);
    connection.failProtocol(error.message);
  });
  scene.events.on("buildError", (error) => {
    console.error("rcs_webxr: building the scene failed", error);
  });
  // camera windows: WebRTC video negotiated over the socket; a failure here never affects input or the scene
  // the operator's window layout (pose, scale, shown, convergence) is remembered per server, like the alignment
  const cameraWindows = new CameraWindows<MediaStreamTrack>(new LayoutStore(localStorageOrNull(), serverKey(params.wsUrl)));
  cameraWindows.events.on("change", () => {
    app.setCameraSummary(cameraWindows.summary);
  });
  const cameraSection = new CameraMenuSection(cameraWindows);
  uiController.attachCameras(cameraSection, cameraWindows);
  const videoTracks = cameraWindows.tracks;
  const cameraView = new CameraView(view.robotRoot, document.body, cameraWindows);
  const signalling = new VideoSignalling<MediaStreamTrack>({
    createPeer: webrtcPeerFactory(),
    send: (msg) => connection.send(msg),
  });
  signalling.events.on("state", (state) => {
    app.setVideoState(state);
  });
  signalling.events.on("track", ({ mid, track }) => {
    videoTracks.addTrack(mid, track);
  });
  signalling.events.on("reset", () => {
    videoTracks.clearTracks();
  });
  signalling.events.on("error", (err) => {
    console.warn(`rcs_webxr: video: ${err.message}`);
  });
  connection.events.on("message", (msg) => {
    scene.handle(msg);
    if (signalling.handle(msg)) return;
    if (msg.type === "video_windows") videoTracks.setWindows(msg.windows);
  });
  connection.events.on("closed", () => {
    scene.connectionLost();
    signalling.connectionLost();
    videoTracks.clear();
  });
  robotFrame.onChange((pose) => {
    // in XR the frame loop renders (and places the robot frame) every frame anyway
    view.setRobotFrame(pose);
    view.requestRender();
  });
  // controller vibration: the gamepads of the newest XR frame; nothing outside a session
  let xrSources: readonly XrInputSourceLike[] = [];
  const haptics = new HapticPlayer(
    (hand) => (selectControllers(xrSources)[hand]?.gamepad ?? null) as HapticGamepadLike | null,
    {
      setTimeout: (fn, ms) => window.setTimeout(fn, ms),
      clearTimeout: (id) => {
        window.clearTimeout(id as number);
      },
    },
  );
  app.events.on("haptic", (cmd) => {
    haptics.play(cmd);
  });

  xrSession = new XrSessionManager(view.renderer, {
    onEntered: (session) => {
      shell.showMessage("");
      scene.setXrMode(true);
      view.setXr(true);
      app.state.xrEntered();
      // after xrEntered: a restored frame is sent as `alignment` within the session
      robotFrame.sessionStarted(webxrAnchorApi(session));
    },
    onExited: () => {
      xrSources = [];
      haptics.cancelAll();
      uiView.hide();
      feedbackView.hide();
      scene.setXrMode(false);
      view.setXr(false);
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
      const sample = sampleFrame(frame, referenceSpace, time);
      xrSources = sample.sources;
      app.onXrFrame(sample);
      uiController.onXrFrame(sample, headsetSeconds(performance.timeOrigin, time));
      uiView.sync();
      feedback.onXrFrame(sample);
      feedbackView.sync(feedback);
      cameraView.setHighlight(uiController.arrange.hover, uiController.arrange.held);
      cameraView.poll(time / 1000);
      view.setMarkerState(uiController.marker);
      view.setRobotFrame(robotFrame.pose);
      view.render();
    },
  });

  // small hook for debugging in the browser console and for the end-to-end tests
  Object.assign(window, {
    rcsWebxr: {
      app,
      acknowledgeReset: (answer: ResetAnswer) => uiController.acknowledgeReset(answer),
      // scene internals for the end-to-end tests, only with ?debug=1
      ...(params.debug
        ? {
            scene: createSceneDebug(view, scene),
            ui: createUiDebug(uiController, uiView, feedback),
            camera: createCameraDebug(view, cameraView, cameraWindows, signalling, () => ({
              arranging: cameraSection.arranging,
              hover: uiController.arrange.hover,
              held: uiController.arrange.held,
            })),
          }
        : {}),
    },
  });
  window.addEventListener("pagehide", () => {
    connection.stop();
  });
  app.start();
}

void main();
