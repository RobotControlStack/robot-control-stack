// A fake RTCPeerConnection behind `PeerLike`: records every call, and lets the test resolve or fail each
// asynchronous step and play the browser's events (local candidates, tracks, connection states).

import type { IceCandidateInit, PeerFactory, PeerHandlers, PeerLike } from "../../../src/camera/signalling";

export interface FakeTrack {
  readonly id: string;
}

interface Deferred {
  resolve: () => void;
  reject: (err: Error) => void;
}

export type PeerCall =
  | { op: "setRemoteDescription"; sdp: string }
  | { op: "createAnswer" }
  | { op: "setLocalDescription"; sdp: string }
  | { op: "addIceCandidate"; candidate: IceCandidateInit | null }
  | { op: "close" };

export class FakePeer implements PeerLike {
  readonly calls: PeerCall[] = [];
  readonly handlers: PeerHandlers<FakeTrack>;
  /** when false, every step waits until `release()` */
  auto = true;
  /** a step to fail: its op name and the error */
  failOn: { op: PeerCall["op"]; error: Error } | null = null;
  closed = false;
  #answerCount = 0;
  readonly #waiting: Deferred[] = [];

  constructor(handlers: PeerHandlers<FakeTrack>) {
    this.handlers = handlers;
  }

  async #step(call: PeerCall): Promise<void> {
    this.calls.push(call);
    if (this.failOn?.op === call.op) {
      const error = this.failOn.error;
      this.failOn = null;
      throw error;
    }
    if (this.auto) return;
    await new Promise<void>((resolve, reject) => {
      this.#waiting.push({ resolve, reject });
    });
  }

  /** Lets the oldest waiting step finish. */
  release(): void {
    this.#waiting.shift()?.resolve();
  }

  get waiting(): number {
    return this.#waiting.length;
  }

  ops(): string[] {
    return this.calls.map((c) => c.op);
  }

  async setRemoteDescription(description: { type: "offer"; sdp: string }): Promise<void> {
    await this.#step({ op: "setRemoteDescription", sdp: description.sdp });
  }

  async createAnswer(): Promise<string> {
    await this.#step({ op: "createAnswer" });
    this.#answerCount += 1;
    return `answer-${String(this.#answerCount)}`;
  }

  async setLocalDescription(description: { type: "answer"; sdp: string }): Promise<void> {
    await this.#step({ op: "setLocalDescription", sdp: description.sdp });
  }

  async addIceCandidate(candidate: IceCandidateInit | null): Promise<void> {
    await this.#step({ op: "addIceCandidate", candidate });
  }

  close(): void {
    this.calls.push({ op: "close" });
    this.closed = true;
  }
}

/** A factory that records every peer it creates. */
export function fakePeers(auto = true): { peers: FakePeer[]; factory: PeerFactory<FakeTrack> } {
  const peers: FakePeer[] = [];
  return {
    peers,
    factory: (handlers) => {
      const peer = new FakePeer(handlers);
      peer.auto = auto;
      peers.push(peer);
      return peer;
    },
  };
}

/** Lets every pending promise callback run. */
export async function flush(): Promise<void> {
  for (let i = 0; i < 10; i++) await Promise.resolve();
}
