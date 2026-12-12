// The app's logic without DOM or rendering: owns the connection and derives what the page shows.
// main.ts wires it to the DOM; the XR layer feeds it frames.

import type { Connection } from "../net/connection";
import { Emitter } from "../util/emitter";
import { closeText } from "./model";
import type { ShellModel } from "./model";
import type { PageParams } from "./params";

export interface AppControllerOptions {
  readonly params: PageParams;
  readonly xrSupported: boolean;
  readonly connection: Connection;
}

export type AppEvents = {
  /** the shell model changed */
  change: ShellModel;
};

export class AppController {
  readonly events = new Emitter<AppEvents>();
  readonly connection: Connection;
  #model: ShellModel;

  constructor(options: AppControllerOptions) {
    this.connection = options.connection;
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
    });
    conn.on("rtt", (rtt) => {
      this.#update({ rtt });
    });
    conn.on("closed", (info) => {
      this.#update({ role: null, mode: null, clientId: null, rtt: null, lastClose: closeText(info.code, info.reason) });
    });
  }

  get model(): ShellModel {
    return this.#model;
  }

  start(): void {
    this.connection.start();
  }

  #update(patch: Partial<ShellModel>): void {
    this.#model = { ...this.#model, ...patch };
    this.events.emit("change", this.#model);
  }
}
