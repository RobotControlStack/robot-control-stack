// The app's logic without DOM or rendering: owns the connection, the XR app state and the robot frame, and
// derives what the page shows. main.ts wires it to the DOM; the XR layer reports session changes and feeds
// it frames.

import type { Connection } from "../net/connection";
import { headsetSeconds } from "../net/clock";
import type { Clock } from "../net/clock";
import { Emitter } from "../util/emitter";
import { GamepadMapper } from "../xr/gamepad";
import type { ControlsState } from "../xr/gamepad";
import { InputBuilder } from "../xr/input-builder";
import { InputGate } from "../xr/input-gate";
import type { RobotFrame } from "../xr/robot-frame";
import type { FrameSample } from "../xr/sample";
import { AlignmentThrottle } from "./alignment-throttle";
import { AppState } from "./app-state";
import type { ResetAnswer, SessionChange } from "./app-state";
import { closeText } from "./model";
import type { ShellModel } from "./model";
import type { PageParams } from "./params";
import type { HapticCommand, Input } from "../protocol/codec";
import type { AlignmentEvent } from "../xr/aligned-frame";
import type { VideoLinkState } from "../camera/signalling";
import type { CameraSummary } from "../camera/windows";

export interface AppControllerOptions {
  readonly params: PageParams;
  readonly xrSupported: boolean;
  readonly connection: Connection;
  readonly robotFrame: RobotFrame;
  /** headset clock, s */
  readonly now: Clock;
  /** `performance.timeOrigin`, ms: XRFrame times are converted to the headset clock with it */
  readonly timeOrigin: number;
}

/**
 * Inputs are state, so when the socket backs up (slow network) the newest frame matters, not a queue of old
 * ones: no `input` is sent while more than this many bytes wait in the socket.
 */
export const MAX_BUFFERED_BYTES = 32 * 1024;

export type AppEvents = {
  /** the shell model changed */
  change: ShellModel;
  /** sending a message failed (a bug: the message was invalid) */
  sendError: Error;
  /** the server asked for a controller vibration */
  haptic: HapticCommand;
};

export class AppController {
  readonly events = new Emitter<AppEvents>();
  readonly connection: Connection;
  readonly state = new AppState();
  readonly robotFrame: RobotFrame;
  readonly gamepads = new GamepadMapper();
  readonly #inputs = new InputBuilder();
  readonly #gate = new InputGate();
  readonly #now: Clock;
  readonly #timeOrigin: number;
  #inputsSent = 0;
  #inputsSkipped = 0;
  #rateWindow: { start: number; count: number } | null = null;
  #model: ShellModel;
  /** the last alignment of this session, replayed to a new connection */
  #lastAlignment: AlignmentEvent | null = null;
  readonly #alignmentThrottle = new AlignmentThrottle();

  constructor(options: AppControllerOptions) {
    this.connection = options.connection;
    this.robotFrame = options.robotFrame;
    this.#now = options.now;
    this.#timeOrigin = options.timeOrigin;
    this.#model = {
      deviceName: options.params.deviceName,
      requestedRole: options.params.role,
      xrSupported: options.xrSupported,
      connection: this.connection.state,
      role: null,
      mode: null,
      serverVersion: null,
      clientId: null,
      rtt: null,
      lastClose: null,
      ...this.state.snapshot,
      menuPresses: 0,
      inputRate: null,
      status: null,
      video: "off",
      cameras: { windows: 0, noSignal: 0 },
    };
    const conn = this.connection.events;
    conn.on("state", (state) => {
      this.#update({ connection: state });
    });
    conn.on("welcome", (welcome) => {
      this.#update({
        role: welcome.role,
        mode: welcome.mode,
        serverVersion: welcome.server_version,
        clientId: welcome.client_id,
        rtt: null,
      });
      this.#inputs.resetSeq();
      // a new connection knows nothing about a session that is already running
      for (const c of this.state.replay()) this.#sendSession(c);
      if (this.state.inXr && this.#lastAlignment !== null) this.#sendAlignment(this.#lastAlignment);
    });
    conn.on("rtt", (rtt) => {
      this.#update({ rtt });
    });
    conn.on("message", (msg) => {
      if (msg.type === "status") this.#update({ status: msg.status });
      else if (msg.type === "haptic") this.events.emit("haptic", msg.haptic);
    });
    conn.on("closed", (info) => {
      this.#update({
        role: null,
        mode: null,
        clientId: null,
        rtt: null,
        status: null,
        lastClose: closeText(info.code, info.reason),
      });
    });
    this.state.events.on("session", (c) => {
      this.#sendSession(c);
    });
    this.state.events.on("change", (snapshot) => {
      if (snapshot.xr === "none") {
        this.#lastAlignment = null;
        this.#alignmentThrottle.reset();
        this.gamepads.reset();
        this.#gate.reset();
        this.#rateWindow = null;
        this.#update({ ...snapshot, inputRate: null });
        return;
      }
      this.#update(snapshot);
    });
    // the menu button is handled here and never sent; the menu window itself is drawn by the XR UI
    this.gamepads.events.on("menuPressed", () => {
      this.#update({ menuPresses: this.#model.menuPresses + 1 });
      this.state.toggleMenu();
    });
  }

  get model(): ShellModel {
    return this.#model;
  }

  /** Whether this page holds the operator role on a live connection. */
  get isOperator(): boolean {
    return this.connection.state === "connected" && this.connection.welcome?.role === "operator";
  }

  start(): void {
    this.connection.start();
  }

  /** Number of `input` messages sent since the page loaded. */
  get inputsSent(): number {
    return this.#inputsSent;
  }

  /** Number of XR frames whose `input` was not sent because the socket was backed up. */
  get inputsSkipped(): number {
    return this.#inputsSkipped;
  }

  /**
   * One XR frame: reads the gamepads (the menu button acts locally) and, while in a session as operator,
   * sends one `input` with the poses in the robot frame. While the menu is open or a tracking reset is
   * pending, index triggers read 0 and the face buttons read released; afterwards the first input still has
   * the triggers released (xr/input-gate.ts). Returns the message sent, or null.
   */
  onXrFrame(sample: FrameSample): Input | null {
    const controls: ControlsState = this.gamepads.update(sample.sources);
    if (!this.state.inXr) return null;
    const waiting = this.#alignmentThrottle.poll(this.#now());
    if (waiting !== null) this.#sendAlignment(waiting);
    if (!this.isOperator) return null;
    if (this.connection.bufferedAmount > MAX_BUFFERED_BYTES) {
      this.#inputsSkipped += 1;
      return null;
    }
    const hold = this.state.holdTriggers;
    const msg = this.#inputs.build(sample, this.#gate.apply(controls, hold), {
      frameRcs: this.robotFrame.pose,
      holdTriggers: hold,
      timestamp: headsetSeconds(this.#timeOrigin, sample.time),
    });
    if (!this.#send(() => this.connection.send(msg))) return null;
    this.#gate.commit();
    this.#inputs.advance();
    this.#inputsSent += 1;
    this.#countRate(sample.time);
    return msg;
  }

  /**
   * Tells the server that the robot frame was set or changed (protocol/README.md section 8.4). Only in an XR
   * session (the pose is relative to its reference space); remembered and replayed to a new connection.
   * Offset changes while a stepper is held are rate limited to 10 per second (the rest is sent from
   * `onXrFrame`); the final one always goes out. Returns whether it was sent now.
   */
  sendAlignment(event: AlignmentEvent): boolean {
    if (!this.state.inXr) return false;
    this.#lastAlignment = event;
    const now = this.#alignmentThrottle.offer(event, this.#now());
    return now !== null && this.#sendAlignment(now);
  }

  #sendAlignment(event: AlignmentEvent): boolean {
    if (!this.isOperator) return false;
    const p = event.pose;
    return this.#send(() =>
      this.connection.send({
        type: "alignment",
        alignment: {
          robot_pose: { pos: [p[0], p[1], p[2]], rot: [p[3], p[4], p[5], p[6]] },
          method: event.method,
          persistent: event.persistent,
          timestamp: this.#now(),
        },
      }),
    );
  }

  /** The camera windows' WebRTC link changed (src/camera/signalling.ts); shown in the status. */
  setVideoState(video: VideoLinkState): void {
    if (video !== this.#model.video) this.#update({ video });
  }

  /** The camera windows changed (count, windows without a picture); shown in the status line. */
  setCameraSummary(cameras: CameraSummary): void {
    const c = this.#model.cameras;
    if (c.windows !== cameras.windows || c.noSignal !== cameras.noSignal) this.#update({ cameras });
  }

  /** Answer to the tracking-reset pop-up; returns false if no reset is pending. */
  acknowledgeReset(answer: ResetAnswer): boolean {
    return this.state.acknowledgeReset(answer);
  }

  /** Updates the input rate once per second of XR frame time. */
  #countRate(time: number): void {
    if (this.#rateWindow === null) {
      this.#rateWindow = { start: time, count: 0 };
      return;
    }
    this.#rateWindow.count += 1;
    const elapsed = time - this.#rateWindow.start;
    if (elapsed >= 1000) {
      this.#update({ inputRate: (this.#rateWindow.count * 1000) / elapsed });
      this.#rateWindow = { start: time, count: 0 };
    }
  }

  #sendSession(c: SessionChange): void {
    if (!this.isOperator) return;
    this.#send(() =>
      this.connection.send({ type: "session", event: c.event, reset_answer: c.resetAnswer, timestamp: this.#now() }),
    );
  }

  /** Sends via `fn`, reporting (instead of throwing) an invalid message, so the XR loop keeps running. */
  #send(fn: () => boolean): boolean {
    try {
      return fn();
    } catch (err) {
      this.events.emit("sendError", err instanceof Error ? err : new Error(String(err)));
      return false;
    }
  }

  #update(patch: Partial<ShellModel>): void {
    this.#model = { ...this.#model, ...patch };
    this.events.emit("change", this.#model);
  }
}
