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

## Against the real Python server (`tests/e2e/real`)

The specs in `tests/e2e/real/` run the built app against the **real** Python server instead of the mock: the
real `WebXRServer`, `MetaQuest3`, `MujocoPublisher`, `VideoStreamerManager` with the aiortc sender, and the
whole teleop loop (`QuestOperator` + `TeleopLoop` + `EmptyWorldFR3Duo`). They run in the same Playwright run as
the mock-based specs.

```sh
# everything (mock-based and real-backend specs); RCS_WEBXR_PYTHON is the Python with rcs-core and rcs_webxr
RCS_WEBXR_PYTHON=$PWD/../../../.venv/bin/python npx playwright test --workers=2
npx playwright test tests/e2e/real            # only the real-backend specs
npx playwright test --grep-invert @slow       # without the FR3 tests (scene and full teleop loop)
npx playwright test --grep @slow              # only those
```

| Spec | What it checks on the Python side |
| --- | --- |
| `connection.spec.ts` | the bundle as the server serves it (content types, relative asset paths, 404s), `/ws` on the page's origin, roles, takeover (4002), device name mismatch, reconnect after 1001 and 1006, ping/pong, `?ws=` from the vite preview page |
| `input.spec.ts` | what `MetaQuest3.get_controller_data()` returns: poses in RCS axes, buttons, triggers, thumbsticks, callbacks and thresholds, input rate, and every hold rule (no XR, hidden, menu, tracking reset and both answers, untracked controller, dropped WebSocket, stale input, reconnect while holding) including "the first data after a hold has released triggers" |
| `alignment.spec.ts` | `alignment` messages (manual, offset, restored) and controller poses in the new frame, persistence across re-entering AR and a reload, replay on a new connection |
| `scene.spec.ts` | `MujocoPublisher` with a small MJCF: the three.js scene against MuJoCo's `geom_xpos`/`geom_xmat` before and after joints move, late joiner, reconnect without re-sent assets (counted on the server), replaced and cleared scene |
| `feedback.spec.ts` | `MetaQuest3.report()`: status line, recording dot, haptic pulses on the emulated gamepads |
| `camera.spec.ts` | video from the aiortc sender: mono pattern, stereo per eye in XR, the default stereo size, re-offer, reconnect, no signal when the camera stalls, H.264 negotiated (`getStats`), mDNS candidates, HTTPS + WSS + WebRTC with the self-signed certificate |
| `fr3.spec.ts` (`@slow`) | the simplified FR3 duo scene against MuJoCo, and the full loop: 5 cm controller motion moves the right TCP 5 cm, A/B/Y record episodes with the right success flags, recording state in the headset, the menu holds mid-motion, and the trigger held through B does not make the TCP jump |

The file names avoid `video*`, which the repository's root `.gitignore` ignores.

### How the harness works

- `extensions/rcs_webxr/tests/e2e_backend/backend.py` is the **backend under test**. Each test starts it as a
  child process (`helpers/backend.ts`, fixture `backend` in `helpers/real.ts`). It starts the real server on an
  ephemeral port of `127.0.0.1` (or of the LAN address with `host: "lan"`, HTTPS with `tls: true`) serving the
  bundle `npm run build` wrote into `src/rcs_webxr/web_dist`, creates `MetaQuest3("RCSNode")` (option
  `device`; `null` for none), and prints a ready line with its URL.
- The test talks to it over a **JSON-lines control channel** on the child's stdin/stdout: one request per line
  (`{"id", "cmd", "args"}`), one answer per request. The commands are the `cmd_*` methods of `Backend` in
  `backend.py`: `controller` (calls `get_controller_data()`), `hold` (the hold reason without calling it),
  `inputs`, `events` (session and alignment events, callbacks, connections), `frames` (frames sent per
  connection, by type), `report`, `vibrate`, `drop_operator`, `scene`, `scene_move`, `scene_close`,
  `video_add`/`video_pause`/`video_resume`/`video_remove`/`video_stats`, `teleop_start`/`teleop_run`/
  `teleop_wait`/`teleop_state`/`teleop_positions`/`teleop_stop`. Its stderr (the server log) goes to
  `<test output dir>/backend.log`, which is attached to a failed test.
- The page is opened at the server's own origin (`openReal(page, backend)` opens `<url>?debug=1`), so the
  WebSocket URL comes from `location` as in the headset. `backend.settledInput()` waits for the input of a frame
  that started after everything set on the emulated Quest so far; `freezeFrames(page)` stops the page's XR frame
  loop (IWER schedules frames with `requestAnimationFrame`) to produce stale input.
- The teleop loop is lockstepped as in `tests/teleop_session.py`: the test changes the controller, waits until
  `QuestOperator` has processed an input sent after the change (`teleop_wait` with its `seq`), then grants env
  steps (`teleop_run`). Every check is deterministic.
- Shutdown: the fixture closes the child's stdin and waits; the backend stops its server, publisher, teleop loop
  and streams and exits with 0 (the test fails otherwise). It also exits on SIGTERM and when its parent process
  dies (`PR_SET_PDEATHSIG`), and the worker kills any backend left when it exits, so no Python process outlives a
  run.
- Resources: the FR3 tests are in one file, run one after another, and their backends hold a machine-wide
  lock (`backendOptions.exclusive`, a directory in `tests/fixtures/generated/locks`; a lock of a dead process is
  taken over), so at most one FR3 backend runs at a time, also with `--repeat-each`. Certificates, the dataset of the teleop loop and other files go to `<test output dir>/backend-scratch`;
  the mesh cache is `tests/fixtures/generated/mesh_cache`. Nothing is written to the home directory.

### Environment variables

| Variable | Meaning |
| --- | --- |
| `RCS_WEBXR_PYTHON` | the Python to run the backend and the fixture generator with; else `.venv/bin/python` of the repository, else `python3`. The global setup checks that it imports `mujoco`, `aiortc`, `rcs.envs.configs`, `rcs.operator.quest` and `rcs_webxr` and passes it to the workers as `RCS_WEBXR_BACKEND_PYTHON` |
| `RCS_WEBXR_E2E_PORT` | port of the `vite preview` server (default 4173) |
| `MUJOCO_GL` | passed to the backend; `egl` by default (`osmesa` works too) |
| `CI` | when set, a missing Python fails the real-backend tests instead of skipping them |

### Troubleshooting

- *"real-backend tests skipped: no Python with ..."*: set `RCS_WEBXR_PYTHON` to a Python in which
  `pip install -e . && pip install -e extensions/rcs_webxr` was run; the message lists what was tried and why
  it failed.
- *"backend not ready"* or a non-zero backend exit code: read `backend.log` in the test's output directory
  (`test-results/<test>/`, attached to the HTML report).
- Camera tests are skipped with *"WebRTC needs a non-loopback IPv4 interface"*: aioice gathers no loopback
  candidates, so WebRTC between the browser and aiortc needs an interface with an address other than
  127.0.0.1 (any LAN or container network address; no traffic leaves the machine).
- *"no built bundle"*: the Playwright `webServer` builds it (`npm run build`) before the tests; run that by hand
  when a spec is run with a reused build.
- Leftover processes after an aborted run: `pgrep -fa e2e_backend/backend.py` lists backends (there should be
  none; they end when their parent ends).
