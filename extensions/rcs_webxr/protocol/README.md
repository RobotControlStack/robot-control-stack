# rcs_webxr wire protocol

This document specifies the WebSocket protocol between the rcs_webxr server (Python) and the browser app
(TypeScript). Both sides implement it from the same definitions:

| Where | What |
| --- | --- |
| `src/rcs_webxr/protocol.py` | `PROTOCOL_VERSION`, one dataclass per message, `encode`, `decode`, `ProtocolError` |
| `src/rcs_webxr/types.py` | payload dataclasses (scene, state, video, alignment, feedback, settings) |
| `python/rcs/operator/controller_data.py` (rcs-core) | `ControllerData`, `HandState`, `Buttons`, `PoseData` |
| `src/rcs_webxr/conventions.py`, `web/src/protocol/conventions.ts` | WebXR to RCS frame conversions |
| `web/src/protocol/generated.ts` | TypeScript types, constants and runtime schema, generated from the Python dataclasses |
| `web/src/protocol/codec.ts` | TypeScript `encode` and `decode` |
| `protocol/fixtures/` | golden messages, malformed messages and conversion reference vectors used by both test suites |
| `protocol/generate.py` | writes `generated.ts`, the fixtures and the field tables at the end of this document |

Run `python extensions/rcs_webxr/protocol/generate.py` after any change to the Python definitions;
`--check` (run by the test suite) fails when a generated file is out of date. The field tables at the end of
this document are generated as well; the prose above them is not.

Version of this document: protocol version **1**.

## 1. Transport

- The page and the WebSocket share one origin: the server serves the app over HTTPS (or HTTP with
  `--no-tls`) on one port, 8443 by default, and the WebSocket endpoint is the path **`/ws`** on that
  origin (`wss://<host>:<port>/ws`, or `ws://` without TLS). The browser builds the URL from
  `location`, so it never needs a configured address.
- One WebSocket per browser carries all messages below. Camera video travels on a separate WebRTC connection
  that is negotiated over this socket.
- Control messages are **JSON text frames**; `asset` and `state` are **binary frames**. A text frame holds
  exactly one JSON object with a `"type"` key; a binary frame holds exactly one binary message.
- The WebSocket is ordered and lossless. Every message is delivered in order, except that the server may
  **drop `state` frames** (section 6).

## 2. Conventions

### 2.1 Frames and units

Everything on the wire uses the RCS convention: metres, seconds, radians, right-handed, **x forward, y left,
z up**, quaternions as **[x, y, z, w]**. This is also the convention of `ControllerData` in Python, so the
server passes `input` through without conversion.

- Controller, head and window poses are expressed in the **aligned robot frame** (section 8). The browser
  converts WebXR poses (x right, y up, z back) into it in one place, with
  `webxr_pose_in_frame(frame_rcs, pose_webxr)` and `webxr_vector_in_frame(frame_rcs, v_webxr)` from
  `conventions.ts` (identical to `conventions.py`). The basis change is the proper rotation
  `x_rcs = -z_webxr, y_rcs = -x_webxr, z_rcs = y_webxr`, applied to positions, vectors and the vector part of
  quaternions (`w` is kept); the WebXR identity orientation maps to the RCS identity orientation.
- Scene data (manifest, assets, state) is in **MuJoCo's world frame**, which has the same axes. The browser
  places the scene root at the aligned robot frame; there is no per-vertex conversion.
- `protocol/fixtures/conventions.json` holds reference vectors for every conversion; implementations must
  match them within 1e-6.

### 2.2 JSON encoding

- Field names on the wire are the Python field names (snake_case; `A`, `B`, `X`, `Y` for buttons). The
  per-hand and button fields of `input` are exactly those of `HandState` and `Buttons`.
- Every field is always present. Optional fields are sent as `null`, never omitted. Unknown fields are an
  error; there is no forward compatibility within a protocol version.
- Fixed-length vectors are JSON arrays (`pos` is `[x, y, z]`). Variable-length lists are JSON arrays.
- **Numbers.** JSON has one number type. Fields typed `number` accept any finite number (`1` and `1.0` are
  equal). Fields typed `int` accept numbers with an integral value (`3` and `3.0`), within the field's range;
  the default range is the JavaScript safe-integer range `±(2^53-1)`. `NaN`, `Infinity` and `-Infinity` are
  not JSON and are rejected; a number that overflows to infinity (`1e400`) is rejected. Booleans are not
  numbers. `-0` is encoded as `0`.
- **Strings** are limited in length, counted in Unicode code points. Strings with unpaired UTF-16 surrogates
  are rejected.
- **Canonical form.** Encoders write compact JSON (no whitespace), keys in this order: `"type"` first, then
  the fields in the order of the tables at the end of this document, nested objects likewise. Numbers are
  written as JavaScript's `Number.prototype.toString` writes them (`1`, `0.5`, `1e-7`, `1e+21`), so
  `JSON.stringify` in the browser and `encode` in Python produce **byte-identical** text. Decoders do not
  require the canonical form (key order and whitespace are free), but the golden fixtures are canonical and
  both codecs re-encode them byte for byte.

### 2.3 Time

- **Headset clock**: `input.timestamp`, `session.timestamp`, `alignment.timestamp` and pings sent by the
  browser use Unix-epoch seconds of the headset, `(performance.timeOrigin + t) / 1000`, where `t` is the
  `XRFrame` time passed to the frame callback (for `input`) or `performance.now()` (otherwise).
- **Server clock**: pings sent by the server use `time.time()` of the server.
- The clocks are not synchronised. `ping`/`pong` measures round-trip time and lets either side estimate the
  offset (section 9). Python never compares a headset timestamp with its own clock; stale input is detected by
  the arrival time on the server.
- `state.sim_time` is MuJoCo's `mjData.time`, unrelated to either clock.

### 2.4 Size limits

| Constant | Value | Applies to |
| --- | --- | --- |
| `MAX_TO_SERVER_FRAME_BYTES` | 65536 | any frame from a browser; the server sets this as the WebSocket `max_size` |
| `MAX_TEXT_FRAME_BYTES` | 16 MiB | a JSON text frame from the server (UTF-8 bytes); the manifest is the largest |
| `MAX_BINARY_FRAME_BYTES` | 256 MiB | a binary frame (one asset) |

Further limits per field (string lengths, list lengths) are in the tables. A decoder told the direction
`to_server` applies the 64 KiB limit to text frames.

## 3. Errors

`decode` raises `ProtocolError` (Python) or `ProtocolError` (TypeScript, `codec.ts`) with one of these codes.
Both codecs raise the same code for the same input; `protocol/fixtures/invalid.json` lists malformed frames
with the expected code.

| Code | Meaning |
| --- | --- |
| `malformed` | not JSON, not a JSON object, a `NaN`/`Infinity` literal, or an `asset`/`state` message sent as JSON |
| `too_large` | the frame exceeds the size limit for its kind and direction |
| `unknown_type` | `type` names no message |
| `missing_field` | a required field (or `type`) is missing, at any depth |
| `unknown_field` | a field that the message or payload type does not have, at any depth |
| `wrong_type` | a field has the wrong JSON type (string for number, fractional number for int, `null` for a non-optional field, ...) |
| `invalid_value` | right type, wrong value: out of range, wrong vector length, not a unit quaternion, pattern mismatch, unknown enum value, non-finite number, a broken cross-field rule (manifest indices, mesh/asset rules, `session.reset_answer`, duplicate windows), an asset id that does not match the content |
| `version_mismatch` | `hello` or `welcome` with another `protocol_version`, or a binary frame with another version byte |
| `wrong_direction` | a message that may not travel in the direction the decoder was told to expect |
| `bad_binary` | binary frame: shorter than its header, bad magic, unknown kind, unknown flags or format, nonzero reserved bytes, or a length that does not match the header |

Order of checks, so that a frame with several problems gets the same code on both sides: size; JSON syntax;
object; `type` present, a string, known, not binary; direction; `protocol_version` (only `hello` and
`welcome`, only if it is an integer); then per object: unknown fields, missing fields, field values in table
order (depth first), cross-field rules of the object. Binary frames: size, common header (4 bytes), magic,
version, kind, direction, then the kind-specific checks in the order given in section 5.

The error message names the field path, e.g. `input.right.index_trigger: must be <= 1, got 1.5`.

**WebSocket close codes** (4000-4999 are reserved for applications):

| Code | Name | Sent by | When | Reason text |
| --- | --- | --- | --- | --- |
| 1000 | normal | either | orderly close | free |
| 1001 | going away | server | server shuts down; browser page unloads | free |
| 1009 | message too big | either | set by the WebSocket library when `max_size` is exceeded | free |
| 4000 | `CLOSE_PROTOCOL_ERROR` | either | the peer sent a frame that failed to decode, or a message out of sequence (section 4) | `"<code>: <message>"`, truncated to 123 UTF-8 bytes; see below for the reasons that are not decode errors |
| 4001 | `CLOSE_VERSION_MISMATCH` | either | `hello` or `welcome` with another protocol version | `protocol version mismatch: server <S>, client <C>` (`version_mismatch_reason`) |
| 4002 | `CLOSE_REPLACED` | server | a new connection took over the operator role of the same device (section 4.2) | free |

Besides the decode error codes above, the server uses two more `<code>` prefixes in 4000 close reasons, for
problems that are not decode errors:

| Situation | Close reason |
| --- | --- |
| any other message before `hello` | `out_of_sequence: <type> before hello` |
| a second `hello` on the same connection | `out_of_sequence: a second hello` |
| no `hello` within 5 s of the socket opening | `timeout: no hello within 5.0 s` (the configured timeout) |

The browser shows the close reason in the status line. On 4001 it tells the user to reload the page (the page
and server must come from the same install), and does not reconnect automatically. After any other close it
reconnects with a back-off (1 s, doubling, at most 10 s).

## 4. Connection lifecycle

### 4.1 Handshake

1. The browser opens the socket and sends `hello` as its first message: protocol version, `device_name` (the
   page uses `"RCSNode"` unless the URL says otherwise, e.g. `?device=Quest2`), requested `role`,
   `xr_available` (`navigator.xr.isSessionSupported("immersive-ar")`) and `cached_assets` (ids of assets it
   still holds from an earlier connection of this page, at most 512; empty after a page load).
2. The server checks the version **before** the other fields (`decode` raises `version_mismatch` with
   `remote_version`). On mismatch it closes with 4001 and sends nothing else. A `hello` that fails to decode
   for another reason, any other message before `hello`, or no `hello` within 5 s: close with 4000.
3. The server answers with `welcome`: its protocol version, the **granted** role, `mode` (`simulation` or
   `hardware`), a `client_id` for logs, the package version and the `ServerSettings`. The server sends
   nothing before `welcome`. The browser checks `welcome.protocol_version` (its `decode` does) and closes
   with 4001 on mismatch.
4. After `welcome` the server sends the current state of the session in this order: `status`,
   `video_windows` (if there are camera windows), and, in simulation with a scene, the scene transfer of
   section 6 followed by `state` frames. After that, messages flow as events occur.

The browser must not send anything but `hello` before it has received `welcome`. The server treats a message
other than `hello` before `welcome` as a protocol error (4000).

### 4.2 Roles

Exactly one connection holds the `operator` role; its `input`, `session` and `alignment` messages drive the
robot. All other connections are `viewer`s: they receive everything the operator receives (scene, state,
status, video), and the server ignores their `input` and `alignment` (not an error) and only logs their
`session` messages.

- A `hello` with `role: "viewer"` is granted `viewer`.
- A `hello` with `role: "operator"` is granted `operator` if the server's device name (the argument of
  `MetaQuest3(device_name)`; if no device was created, any name matches) equals `hello.device_name`, and
  - no operator is connected: the connection becomes operator; or
  - the connected operator has the same `device_name`: **takeover**. The new connection becomes operator and
    the server closes the old one with 4002. This is how a reloaded page or a reconnect after a dropped
    Wi-Fi link gets control back while the old socket has not timed out yet.
- Otherwise the request is granted `viewer` (`welcome.role` says so; the browser shows it).
- The role is fixed for the lifetime of a connection. When the operator disconnects, the role is free and
  the device reports "not connected" (`MetaQuest3.get_controller_data()` returns `None`); viewers are not
  promoted, a browser has to reconnect to become operator.

### 4.3 Keeping the connection alive

Both sides send `ping` every `settings.ping_interval` seconds (1 s by default) and answer every `ping` at once
with `pong` (section 9). These pings are application messages and come in addition to the WebSocket library's
own keepalive.

## 5. Binary frames

All integers and floats are **little-endian**. Every binary frame starts with the same 4 bytes:

| Offset | Size | Type | Field |
| --- | --- | --- | --- |
| 0 | 2 | bytes | magic `"RX"` (`0x52 0x58`) |
| 2 | 1 | u8 | kind: 1 = state, 2 = mesh asset, 3 = texture asset |
| 3 | 1 | u8 | protocol version (`PROTOCOL_VERSION`, currently 1) |

Headers are padded so that every float32 and uint32 array starts at an offset that is a multiple of 4. A
browser receives frames as an `ArrayBuffer` (`ws.binaryType = "arraybuffer"`, offset 0), so it creates
`Float32Array`/`Uint32Array` views on the frame without copying. The TypeScript decoder rejects input views
whose byte offset is not a multiple of 4 (`bad_binary`), since aligned views would be impossible; it never
copies a payload.

### 5.1 `state` (kind 1)

| Offset | Size | Type | Field |
| --- | --- | --- | --- |
| 0 | 4 | | common header, kind 1 |
| 4 | 4 | u32 | `scene_id` |
| 8 | 4 | u32 | `seq`, increments per frame and wraps after 2^32-1 |
| 12 | 4 | u32 | `n`, number of bodies (rows) |
| 16 | 8 | f64 | `sim_time`, s |
| 24 | 28·n | f32[n][7] | `poses`, row-major, row i = `[x, y, z, qx, qy, qz, qw]` of `manifest.bodies[i]`, MuJoCo world frame |

Total length must be exactly `24 + 28·n` (else `bad_binary`). Checks: header length, total length, then
values (`sim_time` and all poses finite, else `invalid_value`). Example (one body at (1, 2, 3), identity
rotation, scene 5, seq 258, time 0.5):
`5258 01 01 05000000 02010000 01000000 000000000000e03f 0000803f 00000040 00004040 00000000 00000000 00000000 0000803f`.

### 5.2 Mesh asset (kind 2)

| Offset | Size | Type | Field |
| --- | --- | --- | --- |
| 0 | 4 | | common header, kind 2 |
| 4 | 32 | bytes | asset id, raw SHA-256 digest (section 5.4) |
| 36 | 4 | u32 | `V`, vertex count |
| 40 | 4 | u32 | `F`, face (triangle) count |
| 44 | 4 | u32 | flags: bit 0 = has normals, bit 1 = has UVs; other bits must be 0 |
| 48 | 12·V | f32[V][3] | vertices, m, mesh frame |
| 48 + 12V | 12·F | u32[F][3] | faces, vertex indices, counter-clockwise seen from outside |
| ... | 12·V | f32[V][3] | normals, if bit 0 |
| ... | 8·V | f32[V][2] | UVs, if bit 1 |

All per-vertex arrays share the vertex index (non-indexed attributes in three.js terms are not needed; use
the faces as the index buffer). UVs have their origin at the **bottom-left** of the texture image (OpenGL
convention, which three.js uses with its default `texture.flipY = true`): `(0, 0)` is the first pixel of the
last image row. MuJoCo puts the first image row at `v = 0`, so the exporter writes `v' = 1 - v`. An exporter
whose model has separate normal or texture-coordinate indices duplicates vertices. Checks, in order: header length (`bad_binary`), flags (`bad_binary`), total length equals
`48 + 12V + 12F + (12V if normals) + (8V if UVs)` (`bad_binary`), then values (`invalid_value`): all floats
finite, `V >= 1` and `F >= 1`, every face index `< V`, and the id equals the SHA-256 of bytes 36..end.

### 5.3 Texture asset (kind 3)

| Offset | Size | Type | Field |
| --- | --- | --- | --- |
| 0 | 4 | | common header, kind 3 |
| 4 | 32 | bytes | asset id, raw SHA-256 digest |
| 36 | 4 | u32 | `width`, pixels |
| 40 | 4 | u32 | `height`, pixels |
| 44 | 1 | u8 | format: 1 = JPEG, 2 = PNG |
| 45 | 3 | | reserved, must be 0 |
| 48 | 4 | u32 | `L`, length of the image data |
| 52 | L | bytes | the encoded image file, first row at the top |

Checks, in order: header length, format, reserved bytes, total length equals `52 + L` (all `bad_binary`), then
values (`invalid_value`): `1 <= width, height <= 16384`, data starts with the PNG signature
(`89 50 4E 47 0D 0A 1A 0A`) or the JPEG signature (`FF D8 FF`) matching the format, id matches the content.
The decoder does not decode the image; `width` and `height` are what the exporter states. Textures are sent
as JPEG, or as PNG when they have an alpha channel. The colour values are **sRGB** encoded (as MuJoCo's
texture data and ordinary image files are); the browser marks them as sRGB (`texture.colorSpace =
SRGBColorSpace` in three.js) so that they are linearised before lighting. Their UV origin is bottom-left,
see 5.2. MuJoCo's 2D textures are exported as they are; cube and skybox textures are not part of protocol
version 1.

### 5.4 Asset ids

An asset id is the **lowercase hex SHA-256 of the frame bytes from offset 36 to the end**, i.e. of everything
after the id field: counts, flags and arrays for meshes; size, format, reserved bytes, length and image for
textures. It is not truncated (64 hex characters in JSON, 32 raw bytes in the frame). The id therefore covers
the content and its layout, not the protocol version byte, so a mesh keeps its id across scenes, reconnects
and server restarts. Python computes it as `MeshAsset.id`/`TextureAsset.id`; the TypeScript decoder verifies
it (synchronously, with its own SHA-256) unless `verifyAssetIds: false` is passed.

## 6. Scene transfer (simulation mode)

1. `scene_begin` carries the `SceneManifest`: a new `scene_id` (chosen by the server; it differs from the
   previous scene's id on this connection), the body list, geoms, materials, lights and the ids of all assets
   the scene needs.
2. Then one `asset` frame for every id in `manifest.assets` that the connection does not hold yet, in the
   order of `manifest.assets`. The server tracks per connection which ids it holds: those announced in
   `hello.cached_assets` plus those sent on this connection. A browser announces only assets it actually
   holds; it keeps every received asset in its cache, keyed by id, also those of earlier scenes.
3. `scene_end` with the same `scene_id`. Now the browser holds every asset of the manifest (if not, that is a
   server bug; the browser reports it in the status line and closes with 4000). It builds the scene and shows
   it **as one piece**.
4. `state` frames follow at `settings.state_rate` (60 Hz by default). The browser sets each body's world pose
   from the newest frame before rendering. World poses are used directly; the browser never computes
   forward kinematics, and `BodySpec.parent` serves only to name and group nodes.

Rules:

- **Body order.** Row `i` of every `state` frame belongs to `manifest.bodies[i]`. `bodies[0]` is the root
  (MuJoCo's world body, `parent == -1`) and is always present; every other body has `0 <= parent < i`.
  The manifest lists every body of the model, so `bodies[i]` is MuJoCo body `i` and a state frame is a plain
  copy of `xpos`/`xquat`. Bodies in `no_rendered_objects` stay in the manifest; the exporter only skips
  their geoms. Bodies in `no_tracked_objects` keep their initial pose (the server repeats it). A state frame
  always has exactly `len(bodies)` rows.
- Until the first `state` frame arrives, bodies are drawn at `BodySpec.pos`/`rot` (initial world pose).
- The browser **ignores** (does not reject) a `state` frame whose `scene_id` is not the scene currently shown
  or whose row count differs from `len(manifest.bodies)`. Such frames can legally arrive around a scene
  change.
- A new `scene_begin` replaces the current scene: the browser keeps showing the old scene until the new
  scene's `scene_end` arrives, then swaps; from `scene_begin` on it ignores `state` frames of the old id.
- `scene_clear` removes the scene with that `scene_id` (no-op if another scene is current). In hardware mode
  no scene is sent.
- Geoms are attached to `bodies[geom.body]` with their local pose. Primitive sizes follow MuJoCo's
  `geom_size` (see GeomSpec); a plane with size 0 in x or y is infinite in MuJoCo and is drawn as a large
  finite plane. Ellipsoids are scaled spheres. A geom uses `materials[geom.material]` if set, else
  `geom.rgba`. Lights are attached to `bodies[light.body]`, `pos` and `dir` in that body's frame.
- `cached_assets` and the per-connection bookkeeping make a reconnecting browser, or a new scene with the
  same model, skip the asset transfer.

## 7. Droppable messages

Only `state` is droppable. The server keeps at most one unsent `state` frame per connection: when a new frame
is produced while the previous one is still waiting (slow browser or network), the older one is discarded.
Sending never blocks the simulation or the input path. A queued `state` frame of a scene that has been
replaced is discarded as well. All other messages are sent in order and never dropped.

## 8. Session, menu, tracking reset and alignment

### 8.1 Input

While an `immersive-ar` session runs, the operator's browser sends one `input` per XR frame (72, 90 or 120 Hz):
both hands, buttons, head pose, headset timestamp and `seq` (0 for the first `input` of a connection, +1 per
message). Outside an XR session (desktop viewer) no `input` is sent.

| Field | WebXR source |
| --- | --- |
| `pos`, `rot` | grip space pose, `webxr_pose_in_frame(robot_frame, grip_pose)` |
| `vel`, `ang_vel` | `XRPose.linearVelocity`/`angularVelocity` through `webxr_vector_in_frame`, zero when absent |
| `index_trigger` | `gamepad.buttons[0].value` |
| `hand_trigger` | `gamepad.buttons[1].value` |
| `thumbstick` | `gamepad.axes[2]`, `gamepad.axes[3]`, unchanged (y is down) |
| `tracked` | false if the input source or its grip pose is missing, or `emulatedPosition` is true |
| `A` / `X` | `buttons[4]` of the right / left controller, `pressed` |
| `B` / `Y` | `buttons[5]` of the right / left controller, `pressed` |
| `head` | viewer pose, `webxr_pose_in_frame(robot_frame, viewer_pose)` |

The menu button (`buttons[7]` of the left controller) is not sent; the browser handles it. A hand that is not
tracked is sent with `tracked: false`, its last known pose (identity before the first), zero velocities and
the trigger values as read. `input` is state, not events: the server derives press and release edges from
consecutive messages.

### 8.2 Session events

The operator's browser sends `session` when something changes:

| `event` | When |
| --- | --- |
| `xr_entered` | the `immersive-ar` session started and its reference space is ready |
| `xr_exited` | the session ended (by the user, "Exit AR", or the system) |
| `visible` | `XRSession.visibilityState` became `"visible"` |
| `hidden` | `visibilityState` became `"hidden"` or `"visible-blurred"` (system overlay; input unreliable) |
| `menu_opened` / `menu_closed` | the menu window opened / closed (menu button, or "Realign now") |
| `tracking_reset` | the reference space fired `reset`; the pop-up "tracking was reset, the robot frame may have moved" is shown |
| `reset_acknowledged` | the operator answered the pop-up; `reset_answer` is `"realign"` ("Realign now", which opens alignment by hand) or `"frame_ok"` ("Frame is still correct") |

`reset_answer` is non-null exactly for `reset_acknowledged`. A session starts `visible` with the menu closed
and no reset pending; `xr_exited` ends all of these (an unanswered pop-up is dropped with the session). The
server logs every event with its arrival time (a `tracking_reset` with a warning).

**Reconnect during an XR session.** The server forgets the session state of a connection when it closes, and
a new connection starts without a session. When the browser reconnects while its `immersive-ar` session
still runs, it therefore sends, right after `welcome`, `xr_entered` and then, as far as they currently apply,
`hidden`, `menu_opened` and `tracking_reset` (an unanswered pop-up). `input.seq` restarts at 0 on the new
connection.

### 8.3 Hold rules

The server (the `MetaQuest3` device) makes the robot **hold**, i.e. reports both index triggers as released
(`ControllerData.released_triggers()`) or returns `None`, while any of these holds:

- no operator is connected (`None`), or no `input` arrived for `settings.stale_input_timeout` (0.2 s, `None`);
- no XR session: before `xr_entered` or after `xr_exited`;
- the session is `hidden`;
- the menu is open (`menu_opened` until `menu_closed`);
- a tracking reset is pending (`tracking_reset` until `reset_acknowledged`); after `"realign"` the menu
  normally opens, which keeps holding until the operator closes it;
- per hand: `tracked` is false (that hand's index trigger reads as released).

The first `input` after any of these ends is delivered with the index triggers released, so the operator
re-clutches and the robot cannot jump. While the whole controller holds (no XR session, `hidden`, menu open,
reset pending), button press callbacks (`MetaQuest3.register_button_press_event`) do not fire either, so that
a button pressed in the menu does not start a recording; a button that is still held when the hold ends
does not fire then, only a new press does. In addition, as defence in depth, the browser itself sends
`index_trigger: 0` for both hands while the menu is open or a reset is pending.

The browser side of the hold, in detail (`web/src/xr/input-gate.ts`):

- While the menu is open or a reset is pending, the browser sends both index triggers as 0 and `A`, `B`, `X`
  and `Y` as released. Hand triggers, thumbsticks and poses pass through unchanged.
- A face button that is held across the end of the hold is sent as released until the operator lets go of
  it, so the end of a hold never looks like a new press to the server.
- When the hold ends, the browser sends at least one `input` with both index triggers at 0, whatever the
  operator holds, before the values read from the controllers follow.

### 8.4 Alignment

The robot frame belongs to the headset. The browser keeps it as a (persistent, if possible) WebXR anchor and
re-derives it every frame; Python only ever sees poses already expressed in it. The browser sends
`alignment` whenever the frame is set or changed:

| `method` | When |
| --- | --- |
| `manual` | the operator released the grabbed frame marker ("Align by hand") |
| `offset` | an offset slider changed the frame (x, y, z in 1 mm steps, rotations in 1 degree steps); at most 10 messages per second while a slider moves, and one when it is released |
| `restored` | the frame was restored from a persistent anchor at session start |

`robot_pose` is the pose of the robot frame in the browser's XR reference space (`local-floor`), in RCS axes:
`frame_rcs` of section 2.1. Its identity value means "robot frame at the reference space origin, x pointing
along the user's initial forward direction"; that is also the frame in use before any alignment, and the
browser sends no `alignment` for it. `persistent` says whether the frame is stored in a persistent anchor
(false e.g. in a private window, where the frame holds for one session only). The reference space differs
between sessions, so the server only logs `alignment` (and keeps the latest for diagnostics); it has no
effect on control.

Details of the browser side (`web/src/xr/offset.ts`, `aligned-frame.ts`, `app/controller.ts`):

- **Offset composition.** The six offsets are whole millimetres (x, y, z) and whole degrees (rotations). They
  are expressed in the placed frame: `frame = placed * T(x, y, z) * Rx(rx) * Ry(ry) * Rz(rz)`, i.e. first a
  translation along the placed frame's own axes, then intrinsic rotations about x, the new y and the new z.
  Translations are clamped to ±1 m; angles wrap to (-180°, 180°].
- The offset is stored together with the persistent anchor handle (per server, in `localStorage`) and
  restored with it. Grabbing the marker folds the current offset into the placed frame.
- While a stepper is held, `offset` messages are rate limited; the message sent when the stepper is
  released is always sent at once (never held back by the rate limit) and carries the final frame.
- `manual` is sent once it is known whether the frame persists: after the anchor and its persistent handle
  were created (`persistent: true`), or after that failed or is unavailable (`persistent: false`).
- The last `alignment` of a running XR session is sent again on a new connection (after `welcome` and the
  replayed `session` events), so a server that restarts during a session still learns the frame.

## 9. Feedback, ping and video

- `status` is sent by the server after `welcome` and whenever recording state, last command or text change.
  The browser shows recording on/off, the last command, the text, the round-trip time and its own input rate
  in the status line, and a red dot at the edge of the view while `recording` is true.
- `haptic` asks the browser to vibrate one or both controllers: `pulses` pulses of `duration` seconds at
  `strength`, `gap` seconds apart (`GamepadHapticActuator.pulse` or `playEffect`). The server sends it when
  recording starts (1 pulse), on success (2 pulses) and on failure (3 pulses), to the operator only. The
  browser passes `duration` to `pulse()` in milliseconds (the WebXR/Gamepad API unit). A new `haptic` for a
  controller replaces the pulses still pending on that controller.
- `ping`/`pong`: `ping.seq` is chosen by the sender (a counter), `ping.time` is the sender's clock. The
  receiver answers at once with `pong` echoing `seq` and `ping_time` and adding its own clock as `time`. The
  sender computes `rtt = now - pong.ping_time` and may estimate `offset = pong.time - (pong.ping_time + now) / 2`
  (the peer's clock minus its own). The browser shows the RTT, the server logs it. Unanswered pings are not
  an error by themselves.
- `video_windows` lists every camera window (replacing any earlier list). For each window: `name`, the
  image size of **one eye**, `stereo` (the video track then carries the left and right images side by side,
  `2·width × height`, left image in the left half), the default `placement` in the robot frame, and
  `track_id`: the SDP `mid` of the transceiver that carries the window's track (`RTCRtpTransceiver.mid`; in
  the browser `RTCTrackEvent.transceiver.mid`), or `null` while it is not negotiated yet.
- WebRTC signalling: the **server** creates the offers (send-only video transceivers, one per window) and
  sends `rtc_offer`; the browser answers with `rtc_answer`. Both sides trickle ICE candidates with
  `rtc_candidate`; an empty `candidate` (with `sdp_mid` and `sdp_mline_index` null) marks the end of
  candidates. When windows are added or removed, the server sends a new offer and then the new
  `video_windows`. The messages are typed "both ways" so that a later version can let the browser offer.
- **One peer connection per WebSocket connection.** The server creates a peer connection for a browser
  connection with its first offer (when there are windows) and closes it when the connection ends; a re-offer
  on the same connection renegotiates the same peer connection, so the windows that stay keep playing. The
  browser creates its peer connection when the first `rtc_offer` of a connection arrives and closes it when
  the WebSocket closes; a reconnect is a new WebSocket connection and negotiates from scratch.
- **End of candidates** is an `rtc_candidate` with `candidate: ""` and both `sdp_mid` and `sdp_mline_index`
  `null`, in both directions. The server sends one right after each `rtc_offer` (aiortc puts all its host
  candidates into the offer's SDP); the browser sends one when its ICE gathering completes (once per peer
  connection, after its trickled candidates). The browser passes the server's marker to
  `addIceCandidate({candidate: "", sdpMid: null, sdpMLineIndex: null})`; the server to
  `addIceCandidate(None)`.
- **Order after a (re)connect.** A browser that connects while windows exist first gets the window list
  without track ids (`track_id: null`, in the session state after `status`), then the offer, the end of
  candidates and the list with the track ids. The browser drops its window list and tracks when the WebSocket
  closes; the windows come back with the next connection's `video_windows`.
- **Stalled cameras.** The server repeats a window's newest image at the window's frame rate for at most 1.5 s
  without a new one, then sends nothing until the next image. The browser shows "no signal" for a window that
  has had no frame for one second, so a camera that stops delivering is never shown as a live picture.
- **H.264 level.** Browsers answer the offer with `profile-level-id` `42e01f` (Constrained Baseline, level
  3.1) whatever level the offer lists; that is the highest level they declare they decode. The server's default
  sizes stay within it (960 pixels wide for a mono window, 896 per eye for a stereo window at 30 frames per
  second) and logs a warning for a window that needs more.

## 10. Using the codecs

Python (server side):

```python
from rcs_webxr import protocol

msg = protocol.decode(frame, direction="to_server")  # frame: str (text) or bytes (binary)
if isinstance(msg, protocol.Input):
    data = msg.to_controller_data()                   # rcs.operator.controller_data.ControllerData
await ws.send(protocol.encode(protocol.Status(status=StatusInfo(recording=True, last_command="start", text=""))))
```

Invalid frames raise `protocol.ProtocolError` (`.code`, `.detail`); a version mismatch raises its subclass
`ProtocolVersionError` (`.remote_version`). Constructing a dataclass with invalid values raises
`ProtocolError` as well (it is a `ValueError`), so an invalid message cannot be built or sent. The example
messages behind the golden fixtures are in `rcs_webxr._examples`.

TypeScript (browser side), `web/src/protocol/codec.ts`:

```ts
import { decode, encode, ProtocolError } from "./protocol/codec";

ws.binaryType = "arraybuffer";
ws.onmessage = (ev) => {
  const msg = decode(ev.data as string | ArrayBuffer, { direction: "to_browser" });
  switch (msg.type) {
    case "state": applyPoses(msg.frame.poses); break; // Float32Array view, 7 values per body
    // ...
  }
};
ws.send(encode({ type: "ping", seq: 1, time: (performance.timeOrigin + performance.now()) / 1000 }));
```

`decode` returns plain readonly objects typed by `generated.ts` (`Message`, `ToBrowserMessage`, ...); typed
arrays are views on the received buffer. `encode` validates before encoding and returns a `string` (text
frame) or `Uint8Array` (binary frame). `conventions.ts` has the frame conversions (`webxrPoseInFrame`, ...).

## 11. Field reference

The tables below are generated from the Python dataclasses. "Type" is the JSON type; `[number, number, number]`
is an array of exactly three numbers; `T[]` is an array of any length up to the limit; a link is a nested
object. All fields are required; `\| null` marks fields whose value may be `null`.

<!-- BEGIN GENERATED: field tables (protocol/generate.py) -->

### Messages

#### `hello`

browser to server, JSON text frame. First message of the browser after the socket opens.

| Field | Type | Constraints | Description |
| --- | --- | --- | --- |
| `protocol_version` | int | 0 .. 2^32-1 | protocol version of the browser; must equal PROTOCOL_VERSION |
| `device_name` | string | length 1 .. 64 | the page's device name, "RCSNode" by default |
| `role` | "operator" \| "viewer" |  | requested role |
| `xr_available` | bool |  | whether navigator.xr supports immersive-ar |
| `cached_assets` | string[] | at most 512 items; each length 64 .. 64; matches `[0-9a-f]{64}` | asset ids the browser holds from earlier connections; the server does not send them again |

#### `welcome`

server to browser, JSON text frame. The server's answer to `hello`.

| Field | Type | Constraints | Description |
| --- | --- | --- | --- |
| `protocol_version` | int | 0 .. 2^32-1 | protocol version of the server |
| `role` | "operator" \| "viewer" |  | granted role |
| `mode` | "simulation" \| "hardware" |  | simulation (a MuJoCo scene follows) or hardware (passthrough only) |
| `client_id` | int | 0 .. 2^32-1 | server-assigned id of this connection, for logs |
| `server_version` | string | length 0 .. 64 | rcs_webxr package version |
| `settings` | [ServerSettings](#serversettings) |  | the server's settings |

#### `input`

browser to server, JSON text frame. Controller and head state of one XR frame, in the aligned robot frame (RCS axes).

| Field | Type | Constraints | Description |
| --- | --- | --- | --- |
| `left` | [HandState](#handstate) |  | left controller, in the aligned robot frame |
| `right` | [HandState](#handstate) |  | right controller, in the aligned robot frame |
| `buttons` | [Buttons](#buttons) |  | face buttons: A, B on the right controller, X, Y on the left |
| `head` | [PoseData](#posedata) |  | head (viewer) pose in the aligned robot frame |
| `timestamp` | number | finite | headset clock, s |
| `seq` | int | 0 .. 2^53-1 | increments by one per input message of a connection, starting at 0 |

#### `session`

browser to server, JSON text frame. A change of the XR session, the menu or tracking in the browser.

| Field | Type | Constraints | Description |
| --- | --- | --- | --- |
| `event` | "xr_entered" \| "xr_exited" \| "visible" \| "hidden" \| "menu_opened" \| "menu_closed" \| "tracking_reset" \| "reset_acknowledged" |  | what happened |
| `reset_answer` | "realign" \| "frame_ok" \| null |  | set if and only if event is "reset_acknowledged" |
| `timestamp` | number | finite | headset clock, s |

#### `alignment`

browser to server, JSON text frame. The aligned robot frame changed.

| Field | Type | Constraints | Description |
| --- | --- | --- | --- |
| `alignment` | [AlignmentInfo](#alignmentinfo) |  | the new robot frame and how it was set |

#### `scene_begin`

server to browser, JSON text frame. Starts a scene: the manifest; the assets the browser lacks follow, then `scene_end`.

| Field | Type | Constraints | Description |
| --- | --- | --- | --- |
| `manifest` | [SceneManifest](#scenemanifest) |  | the scene |

#### `asset`

server to browser, binary frame. One mesh or texture (binary frame).

| Field | Type | Constraints | Description |
| --- | --- | --- | --- |
| `asset` | [MeshAsset](#meshasset) \| [TextureAsset](#textureasset) |  | a MeshAsset or a TextureAsset |

#### `scene_end`

server to browser, JSON text frame. All assets of the scene are sent; the browser shows the scene.

| Field | Type | Constraints | Description |
| --- | --- | --- | --- |
| `scene_id` | int | 0 .. 2^32-1 | SceneManifest.scene_id of the scene whose assets are complete |

#### `state`

server to browser, binary frame. Body poses of the current scene (binary frame, droppable).

| Field | Type | Constraints | Description |
| --- | --- | --- | --- |
| `frame` | [StateFrame](#stateframe) |  | the body poses |

#### `scene_clear`

server to browser, JSON text frame. Removes the scene.

| Field | Type | Constraints | Description |
| --- | --- | --- | --- |
| `scene_id` | int | 0 .. 2^32-1 | SceneManifest.scene_id of the scene to remove |

#### `video_windows`

server to browser, JSON text frame. The complete list of camera windows; replaces any earlier list.

| Field | Type | Constraints | Description |
| --- | --- | --- | --- |
| `windows` | [VideoWindow](#videowindow)[] | at most 64 items | all camera windows; an empty list removes all windows |

#### `rtc_offer`

both ways, JSON text frame. WebRTC session description of type "offer".

| Field | Type | Constraints | Description |
| --- | --- | --- | --- |
| `sdp` | string | length 1 .. 60000 | SDP text (RTCSessionDescription.sdp) |

#### `rtc_answer`

both ways, JSON text frame. WebRTC session description of type "answer".

| Field | Type | Constraints | Description |
| --- | --- | --- | --- |
| `sdp` | string | length 1 .. 60000 | SDP text (RTCSessionDescription.sdp) |

#### `rtc_candidate`

both ways, JSON text frame. A trickled ICE candidate; an empty `candidate` marks the end of candidates.

| Field | Type | Constraints | Description |
| --- | --- | --- | --- |
| `candidate` | string | length 0 .. 2048 | RTCIceCandidate.candidate |
| `sdp_mid` | string \| null | length 0 .. 64 | RTCIceCandidate.sdpMid |
| `sdp_mline_index` | int \| null | 0 .. 65535 | RTCIceCandidate.sdpMLineIndex |

#### `status`

server to browser, JSON text frame. Robot-side status for the status line and the recording indicator.

| Field | Type | Constraints | Description |
| --- | --- | --- | --- |
| `status` | [StatusInfo](#statusinfo) |  | the status |

#### `haptic`

server to browser, JSON text frame. Vibrate a controller.

| Field | Type | Constraints | Description |
| --- | --- | --- | --- |
| `haptic` | [HapticCommand](#hapticcommand) |  | the vibration |

#### `ping`

both ways, JSON text frame. Round-trip probe; the receiver answers with `pong` at once.

| Field | Type | Constraints | Description |
| --- | --- | --- | --- |
| `seq` | int | 0 .. 2^32-1 | chosen by the sender, echoed in pong |
| `time` | number | finite | sender's clock when sending, s |

#### `pong`

both ways, JSON text frame. Answer to `ping`.

| Field | Type | Constraints | Description |
| --- | --- | --- | --- |
| `seq` | int | 0 .. 2^32-1 | ping.seq |
| `ping_time` | number | finite | ping.time, unchanged |
| `time` | number | finite | responder's clock when answering, s |

### Payload types

#### ServerSettings

Settings of the WebXR server; sent to the browser in `welcome`.

| Field | Type | Constraints | Description |
| --- | --- | --- | --- |
| `host` | string | length 1 .. 255 | interface to bind |
| `port` | int | 1 .. 65535 | one port for the page and the WebSocket |
| `tls` | bool |  | HTTPS with a self-signed certificate; off for adb reverse over USB |
| `stale_input_timeout` | number | > 0; <= 60; finite | s without input until "no data" |
| `state_rate` | number | > 0; <= 1000; finite | Hz of state frames |
| `ping_interval` | number | > 0; <= 3600; finite | s between pings of either side |

#### HandState

State of one motion controller.

| Field | Type | Constraints | Description |
| --- | --- | --- | --- |
| `pos` | [number, number, number] | finite | grip position in the aligned robot frame, m |
| `rot` | [number, number, number, number] | unit quaternion (norm within 0.001 of 1); finite | grip orientation in the aligned robot frame, xyzw |
| `vel` | [number, number, number] | finite | linear velocity in the robot frame, m/s; zero if the browser gives none |
| `ang_vel` | [number, number, number] | finite | angular velocity in the robot frame, rad/s; zero if the browser gives none |
| `index_trigger` | number | >= 0; <= 1; finite | index trigger, gamepad buttons[0].value, 0..1 |
| `hand_trigger` | number | >= 0; <= 1; finite | grip trigger, gamepad buttons[1].value, 0..1 |
| `tracked` | bool |  | false while the controller is not tracked; Python then treats triggers as released |
| `thumbstick` | [number, number] | each >= -1; <= 1; finite | gamepad axes[2], axes[3] (x right, y down as WebXR reports), -1..1 |

#### Buttons

Face buttons; A and B are on the right controller, X and Y on the left.

| Field | Type | Constraints | Description |
| --- | --- | --- | --- |
| `A` | bool |  | right controller buttons[4] |
| `B` | bool |  | right controller buttons[5] |
| `X` | bool |  | left controller buttons[4] |
| `Y` | bool |  | left controller buttons[5] |

#### PoseData

A position and orientation (value type; not `rcs.common.Pose`).

| Field | Type | Constraints | Description |
| --- | --- | --- | --- |
| `pos` | [number, number, number] | finite | position, m |
| `rot` | [number, number, number, number] | unit quaternion (norm within 0.001 of 1); finite | orientation, xyzw |

#### AlignmentInfo

The aligned robot frame as the headset holds it.

`robot_pose` is the pose of the robot frame relative to the browser's XR reference space (`local-floor`), expressed in RCS axes (see :mod:`rcs_webxr.conventions`). The reference space moves between sessions and on tracking resets, so Python uses this only for logging; controller poses arrive already expressed in the robot frame.

| Field | Type | Constraints | Description |
| --- | --- | --- | --- |
| `robot_pose` | [PoseData](#posedata) |  | pose of the robot frame in the XR reference space, RCS axes, m and xyzw |
| `method` | "manual" \| "offset" \| "restored" |  | manual: grab and place; offset: slider; restored: from a persistent anchor |
| `persistent` | bool |  | whether the frame is stored in a persistent anchor and survives the session |
| `timestamp` | number | finite | headset clock, s |

#### SceneManifest

Everything the browser needs to build the scene except the binary assets.

Index rules (checked): `bodies[0]` is the root (MuJoCo's world body) with `parent == -1`; every other body has `0 <= parent < its own index`. Geom and light `body` indices, geom `material` indices and all asset ids referenced by geoms and materials point into this manifest; `assets` lists every asset id the scene needs exactly once.

| Field | Type | Constraints | Description |
| --- | --- | --- | --- |
| `scene_id` | int | 0 .. 2^32-1 | chosen by the server, new for every scene_begin |
| `name` | string | length 0 .. 256 | model name |
| `center` | [number, number, number] | finite | centre of the model (mjModel.stat.center), m; for the desktop viewer's camera |
| `extent` | number | > 0; finite | size of the model (mjModel.stat.extent), m |
| `bodies` | [BodySpec](#bodyspec)[] | at most 10000 items | all bodies, index 0 is the root; row i of every state frame belongs to bodies[i] |
| `geoms` | [GeomSpec](#geomspec)[] | at most 100000 items | visual geoms that pass the group filter |
| `materials` | [MaterialSpec](#materialspec)[] | at most 10000 items | materials referenced by index from geoms |
| `lights` | [LightSpec](#lightspec)[] | at most 100 items | lights |
| `assets` | string[] | at most 100000 items; each length 64 .. 64; matches `[0-9a-f]{64}` | ids of all mesh and texture assets the scene uses, each once |

#### BodySpec

One body of the scene. Its index in `SceneManifest.bodies` is its row in every `state` frame.

| Field | Type | Constraints | Description |
| --- | --- | --- | --- |
| `name` | string | length 0 .. 256 | MuJoCo body name, may be empty |
| `parent` | int | -1 .. 2^32-1 | index of the parent body, -1 only for the root (index 0) |
| `pos` | [number, number, number] | finite | initial world position, m |
| `rot` | [number, number, number, number] | unit quaternion (norm within 0.001 of 1); finite | initial world orientation, xyzw |

#### GeomSpec

One visual geom, attached to a body.

`size` follows MuJoCo's `geom_size` (metres): plane (half x, half y, grid spacing; 0 means infinite), box (half x, half y, half z), sphere (radius, 0, 0), capsule and cylinder (radius, half length along z, 0), ellipsoid (radius x, radius y, radius z), mesh (unused, 0, 0, 0; the vertices carry the size).

| Field | Type | Constraints | Description |
| --- | --- | --- | --- |
| `name` | string | length 0 .. 256 | MuJoCo geom name, may be empty |
| `body` | int | 0 .. 2^32-1 | index into SceneManifest.bodies |
| `type` | "plane" \| "box" \| "sphere" \| "capsule" \| "ellipsoid" \| "cylinder" \| "mesh" |  | MuJoCo geom type |
| `size` | [number, number, number] | each >= 0; finite | MuJoCo geom_size, m; meaning per type in the class description |
| `pos` | [number, number, number] | finite | position in the body frame, m |
| `rot` | [number, number, number, number] | unit quaternion (norm within 0.001 of 1); finite | orientation in the body frame, xyzw |
| `rgba` | [number, number, number, number] | each >= 0; <= 1; finite | geom colour, used when material is None |
| `material` | int \| null | 0 .. 2^32-1 | index into SceneManifest.materials |
| `mesh` | string \| null | length 64 .. 64; matches `[0-9a-f]{64}` | asset id, iff type is mesh |
| `group` | int | 0 .. 31 | MuJoCo geom group |

#### MaterialSpec

A MuJoCo material (`mat_*` arrays).

| Field | Type | Constraints | Description |
| --- | --- | --- | --- |
| `name` | string | length 0 .. 256 | MuJoCo material name, may be empty |
| `rgba` | [number, number, number, number] | each >= 0; <= 1; finite | colour, mat_rgba |
| `specular` | number | >= 0; <= 1; finite | mat_specular |
| `shininess` | number | >= 0; <= 1; finite | mat_shininess |
| `reflectance` | number | >= 0; <= 1; finite | mat_reflectance |
| `emission` | number | >= 0; finite | mat_emission |
| `texture` | string \| null | length 64 .. 64; matches `[0-9a-f]{64}` | texture asset id |
| `texrepeat` | [number, number] | finite | texture repetitions, as mat_texrepeat |
| `texuniform` | bool |  | repeat per metre instead of per object, as mat_texuniform |

#### LightSpec

A MuJoCo light. `pos` and `dir` are relative to the body the light is attached to.

| Field | Type | Constraints | Description |
| --- | --- | --- | --- |
| `name` | string | length 0 .. 256 | MuJoCo light name, may be empty |
| `body` | int | 0 .. 2^32-1 | index into SceneManifest.bodies |
| `type` | "directional" \| "spot" \| "point" |  | light type; MuJoCo's image lights are not exported |
| `pos` | [number, number, number] | finite | m, in the body frame |
| `dir` | [number, number, number] | finite | direction in the body frame (spot and directional lights) |
| `diffuse` | [number, number, number] | each >= 0; finite | rgb |
| `ambient` | [number, number, number] | each >= 0; finite | rgb |
| `specular` | [number, number, number] | each >= 0; finite | rgb |
| `attenuation` | [number, number, number] | each >= 0; finite | constant, linear, quadratic |
| `cutoff` | number | >= 0; <= 180; finite | spot cutoff angle, degrees |
| `exponent` | number | >= 0; finite | spot exponent |
| `castshadow` | bool |  | whether the light casts shadows |
| `active` | bool |  | whether the light is on |

#### MeshAsset

A triangle mesh in its mesh frame (as `mjModel.mesh_vert`); the geom pose places that frame.

All per-vertex arrays share the vertex index (as three.js non-indexed attributes): an exporter that has separate normal or UV indices duplicates vertices. Faces are counter-clockwise seen from outside. `id` is the asset id: lowercase hex SHA-256 of the frame bytes after the id (see protocol README).

| Field | Type | Constraints | Description |
| --- | --- | --- | --- |
| `vertices` | float32 (n, 3) | finite | (V, 3), m |
| `faces` | uint32 (n, 3) |  | (F, 3) vertex indices |
| `normals` | float32 (n, 3) \| null | finite | (V, 3) unit normals |
| `uvs` | float32 (n, 2) \| null | finite | (V, 2) texture coordinates |
| `id` | string | length 0 .. 256 | (computed, carried in the binary header) asset id: lowercase hex SHA-256 of the frame bytes after the id (computed) |

#### TextureAsset

An encoded 2D texture image (JPEG, or PNG when it has an alpha channel), first row at the top.

| Field | Type | Constraints | Description |
| --- | --- | --- | --- |
| `format` | "jpeg" \| "png" |  | image encoding |
| `width` | int | 1 .. 16384 | pixels |
| `height` | int | 1 .. 16384 | pixels |
| `data` | bytes |  | the encoded image file |
| `id` | string | length 0 .. 256 | (computed, carried in the binary header) asset id: lowercase hex SHA-256 of the frame bytes after the id (computed) |

#### StateFrame

World poses of all bodies of one scene at one instant.

Row `i` of `poses` is `[x, y, z, qx, qy, qz, qw]` of `SceneManifest.bodies[i]` in MuJoCo's world frame (`mjData.xpos`, `mjData.xquat` reordered to xyzw). A frame whose `scene_id` is not the current scene or whose row count differs from the manifest's body count is ignored by the browser.

| Field | Type | Constraints | Description |
| --- | --- | --- | --- |
| `scene_id` | int | 0 .. 2^32-1 | SceneManifest.scene_id of the scene the poses belong to |
| `seq` | int | 0 .. 2^32-1 | increments per frame, wraps to 0 after 2**32 - 1 |
| `sim_time` | number | finite | mjData.time, s |
| `poses` | float32 (n, 7) | finite | (n, 7) float32 rows [x, y, z, qx, qy, qz, qw], world frame, m |

#### VideoWindow

One camera window in the headset.

| Field | Type | Constraints | Description |
| --- | --- | --- | --- |
| `name` | string | length 1 .. 128 | unique; for a stereo pair the camera name without _left/_right |
| `width` | int | 1 .. 16384 | pixels of one eye's image as sent |
| `height` | int | 1 .. 16384 | pixels |
| `stereo` | bool |  | the video track carries left\|right side by side, 2 * width pixels wide |
| `track_id` | string \| null | length 1 .. 64 | SDP mid of the transceiver; None: not streaming yet |
| `placement` | [WindowPlacement](#windowplacement) |  | default placement; the user's own layout takes precedence |

#### WindowPlacement

Placement of a camera window, relative to the aligned robot frame (RCS axes).

The window's centre is at `pos`. With identity `rot` the picture lies in the frame's y-z plane and its front faces -x, so an operator at -x looking along +x sees it upright: image right is -y and image up is +z. `width` is the width of the picture in metres (for stereo windows of one eye's picture); the height follows from the aspect ratio.

| Field | Type | Constraints | Description |
| --- | --- | --- | --- |
| `pos` | [number, number, number] | finite | m |
| `rot` | [number, number, number, number] | unit quaternion (norm within 0.001 of 1); finite | orientation in the robot frame, xyzw |
| `width` | number | > 0; <= 100; finite | m |

#### StatusInfo

What the status line in the headset shows about the robot side.

| Field | Type | Constraints | Description |
| --- | --- | --- | --- |
| `recording` | bool |  | whether an episode is being recorded; drives the red recording dot |
| `last_command` | "start" \| "success" \| "failure" \| null |  | the last recording command, None before the first |
| `text` | string | length 0 .. 200 | short free text for the status line, may be empty |

#### HapticCommand

A controller vibration: `pulses` pulses of `duration` seconds, `gap` seconds apart.

| Field | Type | Constraints | Description |
| --- | --- | --- | --- |
| `hand` | "left" \| "right" \| "both" |  | controller to vibrate |
| `strength` | number | >= 0; <= 1; finite | intensity 0..1 |
| `duration` | number | > 0; <= 5; finite | s per pulse |
| `pulses` | int | 1 .. 10 | number of pulses (1 for start, e.g. 2 for success, 3 for failure) |
| `gap` | number | >= 0; <= 2; finite | s between pulses |

<!-- END GENERATED: field tables -->
