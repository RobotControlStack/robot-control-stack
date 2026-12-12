# Tests of the browser app

Run everything from `extensions/rcs_webxr/web`.

| Command | What |
| --- | --- |
| `npm test` | Vitest unit tests (`tests/unit`), in Node, no browser |
| `npm run coverage` | the same with coverage; fails below 90% line coverage |
| `npm run test:e2e` | Playwright end-to-end tests (`tests/e2e`) in headless Chromium |

## Unit tests

Logic lives in pure modules (`src/app`, `src/net`, `src/xr`, `src/util`, `src/protocol`) that get the browser
APIs injected: the WebSocket, timers and clocks in `Connection`, XRFrame-like plain objects in `sampleFrame`,
XRInputSource-like objects in the gamepad mapper. `tests/unit/fakes.ts` has a fake WebSocket (the test plays
the server), manually advanced timers and a settable clock; `tests/unit/xr/sources.ts` builds gamepads, XR
poses and frame samples; `tests/unit/app/setup.ts` builds a complete `AppController` on the fakes; `tests/unit/xr/anchors-fake.ts` has an
in-memory anchor adapter (anchors, persistent handles, failures, delayed results) and localStorage.

The DOM and rendering layer (`src/main.ts`, `src/ui`, `src/render`, `src/xr/session.ts`) is excluded from
coverage and is exercised by the end-to-end tests. The scene modules (`src/scene`: builder, asset cache,
transfer, state frames, camera framing) are pure and unit tested in Node: three.js builds geometry and
materials without WebGL, texture decoding is injected (`tests/unit/scene/scene-fixtures.ts` has hand-written
scenes and fake images).

## End-to-end tests

`playwright.config.ts` builds the bundle and serves it with `vite preview` (port 4173; set
`RCS_WEBXR_E2E_PORT` if that port is taken; an already running server is never reused). Tests run with two
workers. Each test gets its own mock WebSocket server on a free port, and the page is pointed at it with the
`?ws=` URL parameter.

The page honours `?ws=` only when the WebSocket's host name equals the page's host name, or when the page
itself is served from `localhost`, `127.0.0.1` or `[::1]` (as `vite preview` serves it in these tests).
Otherwise it ignores the parameter, connects to `/ws` on its own origin and shows a warning (`warning` test
id), so a crafted link cannot point a headset at another machine. `connection.spec.ts` checks both cases; the
foreign-host page is served through `page.route` under the name `robot-pc.test`.

### Helpers (`tests/e2e/helpers/`)

- `fixtures.ts`: the `test` object to import instead of Playwright's. Fixtures:
  - `server`: a `MockServer` started for the test and closed after it. Configure it per `describe` with
    `test.use({ serverOptions: { ... } })`.
  - `quest`: installs the emulated Quest 3 into the page before the app loads and returns a `Quest` driver.
    Tests that do not request it run as a desktop browser without WebXR.

  Helpers: `appUrl(wsUrl, params)`, `openApp(page, server, params)` (open and wait for the handshake),
  `enterXr(page, conn)`, `clickButton(page, testId)` and `settledInput(conn)`.
- `mock-server.ts`: `MockServer` speaks the protocol with the app's own codec (`src/protocol/codec.ts`). It
  answers `hello` with `welcome` (role as requested, mode `simulation`) and a `status`, answers pings, and
  records every decoded message per connection (`MockConnection.received`, `.inputs`, `.sessions`,
  `.sessionEvents`, `.of(type)`); frames that fail to decode land in `.invalid`. Options: `welcome`
  (override fields of `welcome`), `onHello` (take over the handshake; return `false` to skip the default
  answer, e.g. to close with 4001), `answerPings`. Waiting: `server.connection(i)`, `conn.waitFor(...)`,
  `conn.nextInput(predicate)`, `conn.waitForSession(event)` (any so far), `conn.nextSession(event)` (only
  after the call), `conn.waitForClose()`. Send with `conn.send(msg)`, `conn.sendRaw(text)`, close with
  `conn.closeWith(code, reason)`.
- `quest.ts`: `installQuest(page)` adds IWER (`iwer/build/iwer.min.js`) and an init script that creates a
  Meta Quest 3 `XRDevice` and installs it as `navigator.xr`; the device is `window.__iwer`. `Quest` drives
  it: `setControllerPose`, `setHeadsetPose` (WebXR axes of IWER's global space, which is the app's
  `local-floor` space), `setButton(hand, index, value)` by xr-standard index, `setThumbstick`,
  `setConnected`, `setEmulatedPosition`, `recenter` (fires the reference-space `reset`), `setVisibility`,
  `gripOffset` (IWER's grip offset matrix, to compute expected grip poses), `aimAt(hand, position, target)`
  (points a controller's ray, which in IWER is the controller pose's -z axis, at a world point); `lookQuat`.
- `quest.hapticPulses()`: every pulse the page started on the emulated controllers' haptic actuators
  (`installQuest` wraps `hapticActuators[0].pulse`, as IWER only keeps the last one).
- Quest options (`test.use({ questOptions: { ... } })`): `anchors: false` removes the WebXR `anchors` feature
  from the emulated headset; `persistentAnchors: false` removes `XRSession.restorePersistentAnchor` and
  `deletePersistentAnchor` (a private window). IWER 2.9 implements anchors and persistent handles itself,
  stored on its own localStorage key, so persistence survives a page reload within a test. Its
  `deletePersistentAnchor` drops the anchor from the session's `persistentAnchors` list but not from that
  localStorage copy.
- `ui.ts`: the in-headset UI through the `?debug=1` hook `window.rcsWebxr.ui` (`src/render/ui-debug.ts`):
  `panelInfo(page, id)` (shown, pose, size, item ids, hovered and pressed items), `itemCenter` (world point of
  an item, to aim at), `itemText`; `pointAt(quest, conn, panel, item, hand)` and `clickItem(...)` aim a
  controller ray at an item and pull and release its index trigger.
- `alignment.ts`: robot-frame alignment: `frameInfo(page)` (frame pose in RCS axes, status, marker state),
  `setGrip(quest, hand, matrix)` (puts a controller so that its grip pose is the given WebXR matrix, using
  IWER's grip offset), `startAligning` (menu open, "Align by hand" on), `grabAndPlace(page, quest, conn, from,
  to)` (grab by reach, move, release; returns the `alignment` sent), `rcsPose(matrix)` and `expectPose` (pose
  comparison in RCS axes, q and -q equal).

- `mock-server.ts` also has `conn.sendBinary(bytes)` to send a pre-encoded binary frame unchanged.
- `scene.ts`: scene fixtures and the page's scene diagnostics. `smallScene()` / `fr3Scene()` load a fixture
  (frames, manifest, state frames, `expected`); `sendScene(conn, fixture, { sceneId, skip, extraAssets, end })`
  replays the transfer (optionally under another scene id, without the assets the browser announced, or with
  a missing asset); `sendState(conn, frame, { sceneId, seq })` and `shiftedState(...)` send state frames.
  `sceneInfo(page)`, `waitForScene(page, predicate)`, `geomPose(page, index)` and `renderNow(page)` read the
  debug hook; `poseError` compares a drawn pose with MuJoCo's.

- `camera-sender.ts`: the server side of the camera windows over real WebRTC, without native Node modules.
  `CameraSender.open(context)` opens a second page in the same browser that plays the "server peer": per app
  connection (`sender.connect(conn, windows)`) it creates an `RTCPeerConnection` with one send-only video
  transceiver per window (H.264 preferred), fed by `canvas.captureStream()` of a test pattern (`quadrants`
  for mono windows, `stereo`: left image red and right image blue side by side, `stereo-edges`, `solid`). The
  helper relays the signalling through the mock server in the Python server's order: `rtc_offer` with all
  candidates in its SDP, the end-of-candidates marker, then `video_windows` with each `track_id` set to its
  transceiver's mid (`windowsFirst` sends the list first); the app's `rtc_answer` and trickled candidates go
  back to the sender page (`MockConnection.onMessage`). `SenderPeer` re-offers when windows are added or
  removed (`add`, `remove`), stops and resumes a window's frames (`stop`, `resume`) and reports the codec in
  use. `near(rgba, rgb)` compares a read-back colour with a tolerance (the codec is lossy).

### Chromium flags (`playwright.config.ts`)

The camera-window tests connect two pages of one headless Chromium over WebRTC. Two launch flags make that
work on any machine:

- `--disable-features=WebRtcHideLocalIpsWithMdns`: host candidates carry real addresses instead of mDNS
  `.local` names, which would need multicast DNS on the test machine to resolve.
- `--autoplay-policy=no-user-gesture-required`: the app's `<video>` elements play without a click. The app
  itself only relies on muted autoplay (allowed without a gesture in Chromium and the Quest browser) and
  retries refused playback on the next user gesture.

### Scene fixtures and the debug hook

The scene tests replay real exporter output. `tests/fixtures/generate_scene_fixtures.py` builds a model, exports
it with `rcs_webxr.scene.export_scene`, encodes the transfer and two state frames with `rcs_webxr.protocol`,
and writes `expected.json` with MuJoCo's own world pose (`geom_xpos`/`geom_xmat`) of the checked geoms at
`qpos0` and with all hinge and slide joints moved. Python is the ground truth for where each geom is drawn.

- `tests/fixtures/small/` (committed): a small MJCF with one geom of every type, a textured mesh and three
  lights. Regenerate after exporter changes with the repository's virtualenv:
  `.venv/bin/python extensions/rcs_webxr/web/tests/fixtures/generate_scene_fixtures.py small`.
- `tests/fixtures/generated/fr3-duo/` (ignored, about 38 MB): the FR3 duo scene of the teleop example
  (`EmptyWorldFR3Duo`, geom groups 1 and 2), exported without mesh simplification (`simplify=False`), so the
  mesh-by-mesh comparison with MuJoCo holds.
- `tests/fixtures/generated/fr3-duo-simplified/` (ignored): the same scene simplified at the exporter's default
  triangle budget; its `expected.json` also has the budget (`max_triangles`) and the rendered triangle count
  the exporter reports (`rendered_triangles`, `rendered_triangles_before`, `budget_met`). The test checks that
  it loads, that the three.js scene has exactly that many triangles, within the budget, and that the poses
  match MuJoCo.
- The Playwright global setup (`tests/e2e/global-setup.ts`) generates both once, in one process, and again
  when the generator or `FIXTURE_VERSION` in the global setup changes. Simplified meshes are cached by the
  exporter; the generator and the global setup point that cache (`RCS_WEBXR_MESH_CACHE`) at the ignored
  `tests/fixtures/generated/mesh_cache/`, so tests never write to `~/.rcs`. It uses `$RCS_WEBXR_PYTHON`, else
  `.venv/bin/python` of the repository, else `python3`, whichever imports `mujoco`, `rcs.envs.configs` and
  `rcs_webxr.scene`. Without such a Python it writes the reason to `generated/fr3-duo.unavailable`, and the
  FR3 tests are skipped with that message.

With `?debug=1` the page exposes `window.rcsWebxr.ui` (in-headset panels and rays, see `ui.ts` above) and
`window.rcsWebxr.scene` (`src/render/debug.ts`): `info()` (scene status,
counts, applied state `seq`, cached asset ids, `renderer.info` memory and render counters, robot-frame pose,
camera), `geomPose(i)` / `bodyPose(i)` (pose relative to the scene root, i.e. MuJoCo's world frame, and in
three.js world coordinates) and `renderNow()`. Without the parameter nothing is exposed.

`window.rcsWebxr.camera` (`src/render/camera-debug.ts`) covers the camera windows: `info()` (video link
state, answers, per window its track, frames received, video size, playback, pose and picture layers; the
number of `<video>` elements and textures), `picturePoint(name, u, v)` (world point of a point of a
window's picture), `lookAt(name)` (points the desktop camera at a window) and the pixel probes, which read
the colours actually drawn at points `[u, v]` of a window's picture (u from the left, v from the top) from
the framebuffer right after a render: `probeDesktop(name, points)` renders the desktop view;
`probeXr(name, points)` resolves after the next XR frame with, per eye camera of three.js's XR camera, its
viewport, layer mask and the pixels, so per-eye visibility is the real layer assignment.

### IWER details the helpers handle

- IWER's Touch controller layout has no button at index 7; `installQuest` adds the menu button there on the
  left controller, as the Quest browser reports it.
- IWER marks every space as emulated, so every pose would have `emulatedPosition: true`, which the app
  reports as not tracked. `installQuest` clears the flag on the controllers' grip spaces;
  `setEmulatedPosition(hand, true)` sets it again.
- While a session runs, IWER's canvas covers the page; click page buttons with `clickButton` (it dispatches
  the click event) instead of `locator.click()`.
- IWER updates controllers only while the session is `visible`, and applies changes on the next frame; use
  `settledInput` to read an input that reflects everything set before.

### Adding tests

Import `test` and `expect` from `./helpers/fixtures`, request the fixtures you need, open the app with
`openApp`, and assert on what the mock server recorded. New message handling for the mock server goes into
`onHello` or `conn.send` in the test, or into `MockServer` if several tests need it.

### Against the real Python server

The page connects to `/ws` on its own origin unless `?ws=` names another WebSocket URL (honoured from a
localhost page or for the page's own host, see above). To run a test against the real server instead of the
mock:

1. Start the server (e.g. `python -m rcs_webxr ... --no-tls`, once it exists) and note its URL.
2. Either open the app served by the Python server itself (set Playwright's `baseURL` to the server's
   origin, then `page.goto("/")`), or keep the `vite preview` page and pass the server's WebSocket URL with
   `page.goto(appUrl("ws://127.0.0.1:8443/ws"))`.
3. Assert on the Python side (e.g. `MetaQuest3.get_controller_data()`) instead of `MockConnection`; the
   `quest` fixture and the `Quest` driver work unchanged.
