// The app's logic without DOM or rendering: owns the connection, the XR app state and the robot frame, and
// derives what the page shows. main.ts wires it to the DOM; the XR layer reports session changes and feeds
// it frames.

import type { Connection } from "../net/connection";
import type { Clock } from "../net/clock";
import { Emitter } from "../util/emitter";
import { GamepadMapper } from "../xr/gamepad";
import type { ControlsState, InputSourceLike } from "../xr/gamepad";
import type { RobotFrame } from "../xr/robot-frame";
import { AppState } from "./app-state";
import type { ResetAnswer, SessionChange } from "./app-state";
import { closeText } from "./model";
import type { ShellModel } from "./model";
import type { PageParams } from "./params";

export interface AppControllerOptions {
  readonly params: PageParams;
  readonly xrSupported: boolean;
  readonly connection: Connection;
  readonly robotFrame: RobotFrame;
  /** headset clock, s */
  readonly now: Clock;
}

export type AppEvents = {
  /** the shell model changed */
  change: ShellModel;
  /** sending a message failed (a bug: the message was invalid) */
  sendError: Error;
};

export class AppController {
  readonly events = new Emitter<AppEvents>();
  readonly connection: Connection;
  readonly state = new AppState();
  readonly robotFrame: RobotFrame;
  readonly gamepads = new GamepadMapper();
  readonly #now: Clock;
  #model: ShellModel;

  constructor(options: AppControllerOptions) {
    this.connection = options.connection;
    this.robotFrame = options.robotFrame;
    this.#now = options.now;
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
      // a new connection knows nothing about a session that is already running
      for (const c of this.state.replay()) this.#sendSession(c);
    });
    conn.on("rtt", (rtt) => {
      this.#update({ rtt });
    });
    conn.on("closed", (info) => {
      this.#update({ role: null, mode: null, clientId: null, rtt: null, lastClose: closeText(info.code, info.reason) });
    });
    this.state.events.on("session", (c) => {
      this.#sendSession(c);
    });
    this.state.events.on("change", (snapshot) => {
      if (snapshot.xr === "none") this.gamepads.reset();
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

  /** Reads the controllers' gamepads of one XR frame (menu button edge included). */
  updateControls(sources: Iterable<InputSourceLike>): ControlsState {
    return this.gamepads.update(sources);
  }

  /** Answer to the tracking-reset pop-up; returns false if no reset is pending. */
  acknowledgeReset(answer: ResetAnswer): boolean {
    return this.state.acknowledgeReset(answer);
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
