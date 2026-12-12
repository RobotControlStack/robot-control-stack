// WebRTC signalling of the camera windows, browser side (protocol/README.md section 9). The server makes the
// offers; the browser only answers:
//
//   rtc_offer      -> setRemoteDescription(offer), createAnswer, setLocalDescription(answer) -> rtc_answer
//   rtc_candidate  -> addIceCandidate (an empty `candidate` marks the end of the server's candidates)
//   local ICE      -> rtc_candidate (null candidate: the end-of-candidates marker)
//
// - Receive-only and LAN only: the peer connection gets no ICE servers and adds no tracks of its own.
// - One peer connection per WebSocket connection. A re-offer on the same connection (windows added or
//   removed) renegotiates the same peer connection, so the windows that stay keep playing.
// - Every step runs in one serial queue, so an offer that arrives while the previous one is still being
//   answered waits for it, and candidates are only added once the offer they belong to is applied
//   (candidates that arrive before any offer wait for it). Only the server offers, so glare cannot happen.
// - When the WebSocket closes, the peer connection is closed and forgotten; results of its pending steps are
//   discarded. The next connection negotiates afresh when its server sends an offer.
// - Video failures never affect input or the scene: errors only change `state` and are reported.
//
// Pure: the RTCPeerConnection is behind `PeerLike` (src/camera/peer-webrtc.ts in the browser, a fake in tests).

import type { RtcCandidate, ToBrowserMessage, ToServerMessage } from "../protocol/codec";
import { Emitter } from "../util/emitter";

/** RTCIceCandidateInit as the app uses it. */
export interface IceCandidateInit {
  readonly candidate: string;
  readonly sdpMid: string | null;
  readonly sdpMLineIndex: number | null;
}

/** RTCPeerConnection.connectionState */
export type PeerConnectionState = "new" | "connecting" | "connected" | "disconnected" | "failed" | "closed";

/** What the peer connection reports to the signalling. */
export interface PeerHandlers<T> {
  /** a local ICE candidate; null: gathering is complete (end of candidates) */
  onCandidate(candidate: IceCandidateInit | null): void;
  /** a remote track arrived; `mid` is its transceiver's mid (RTCTrackEvent.transceiver.mid) */
  onTrack(mid: string | null, track: T): void;
  onState(state: PeerConnectionState): void;
}

/** The parts of RTCPeerConnection the signalling uses. */
export interface PeerLike {
  setRemoteDescription(description: { type: "offer"; sdp: string }): Promise<void>;
  /** the answer's SDP */
  createAnswer(): Promise<string>;
  setLocalDescription(description: { type: "answer"; sdp: string }): Promise<void>;
  /** null: the remote end of candidates */
  addIceCandidate(candidate: IceCandidateInit | null): Promise<void>;
  close(): void;
}

export type PeerFactory<T> = (handlers: PeerHandlers<T>) => PeerLike;

/**
 * The video link as the status shows it:
 * - `off`: no offer on this connection (no camera windows, or not connected)
 * - `connecting`: negotiating or establishing the connection
 * - `connected`: media flows
 * - `interrupted`: the connection was established and is disconnected now (may recover)
 * - `failed`: negotiation or the connection failed; the next offer tries again
 */
export type VideoLinkState = "off" | "connecting" | "connected" | "interrupted" | "failed";

export interface RemoteTrack<T> {
  readonly mid: string | null;
  readonly track: T;
}

export type SignallingEvents<T> = {
  state: VideoLinkState;
  /** a remote track of the current peer connection */
  track: RemoteTrack<T>;
  /** the peer connection was closed: every track reported so far is gone */
  reset: null;
  /** a step failed (negotiation, candidate); the video link is `failed` unless the error was harmless */
  error: Error;
};

export interface SignallingOptions<T> {
  readonly createPeer: PeerFactory<T>;
  /** sends a message to the server; returns false if not connected */
  readonly send: (msg: ToServerMessage) => boolean;
}

/** The longest `candidate` and `sdp_mid` the protocol carries (generated.ts field limits). */
export const MAX_CANDIDATE_LENGTH = 2048;
export const MAX_MID_LENGTH = 64;

/** An `rtc_candidate` for a local candidate (null: end of candidates), or null if it cannot be sent. */
export function candidateMessage(c: IceCandidateInit | null): RtcCandidate | null {
  if (c === null || c.candidate === "") return { type: "rtc_candidate", candidate: "", sdp_mid: null, sdp_mline_index: null };
  if (c.candidate.length > MAX_CANDIDATE_LENGTH) return null;
  if (c.sdpMid !== null && (c.sdpMid.length > MAX_MID_LENGTH || c.sdpMid === "")) return null;
  const index = c.sdpMLineIndex;
  const validIndex = index !== null && Number.isInteger(index) && index >= 0 && index <= 65535;
  return { type: "rtc_candidate", candidate: c.candidate, sdp_mid: c.sdpMid, sdp_mline_index: validIndex ? index : null };
}

/** The candidate of an `rtc_candidate` from the server; null for the end-of-candidates marker. */
export function remoteCandidate(msg: RtcCandidate): IceCandidateInit | null {
  if (msg.candidate === "") return null;
  return { candidate: msg.candidate, sdpMid: msg.sdp_mid, sdpMLineIndex: msg.sdp_mline_index };
}

function asError(err: unknown): Error {
  return err instanceof Error ? err : new Error(String(err));
}

export class VideoSignalling<T> {
  readonly events = new Emitter<SignallingEvents<T>>();
  readonly #options: SignallingOptions<T>;
  #peer: PeerLike | null = null;
  /** bumped when the peer connection is torn down; steps of an older generation are dropped */
  #generation = 0;
  #queue: Promise<void> = Promise.resolve();
  /** remote candidates that arrived before any offer of this connection */
  #early: (IceCandidateInit | null)[] = [];
  #state: VideoLinkState = "off";
  #peerState: PeerConnectionState = "new";
  #answers = 0;
  #endSent = false;

  constructor(options: SignallingOptions<T>) {
    this.#options = options;
  }

  get state(): VideoLinkState {
    return this.#state;
  }

  /** Answers sent since the page loaded. */
  get answers(): number {
    return this.#answers;
  }

  /** Whether a peer connection exists (an offer arrived on this connection). */
  get active(): boolean {
    return this.#peer !== null;
  }

  /** Resolves when every step queued so far has run (tests). */
  idle(): Promise<void> {
    return this.#queue;
  }

  /** A message from the server; returns true if it was a signalling message. */
  handle(msg: ToBrowserMessage): boolean {
    switch (msg.type) {
      case "rtc_offer":
        this.#offer(msg.sdp);
        return true;
      case "rtc_candidate":
        this.#candidate(remoteCandidate(msg));
        return true;
      case "rtc_answer":
        // the browser never offers, so there is nothing to answer
        this.events.emit("error", new Error("unexpected rtc_answer from the server (the browser makes no offers)"));
        return true;
      default:
        return false;
    }
  }

  /** The WebSocket closed: close the peer connection; the next connection negotiates afresh. */
  connectionLost(): void {
    this.#teardown();
    this.#setState("off");
  }

  #offer(sdp: string): void {
    if (this.#state !== "connected") this.#setState("connecting");
    this.#enqueue(async (generation) => {
      const peer = this.#peer ?? this.#createPeer(generation);
      await peer.setRemoteDescription({ type: "offer", sdp });
      const answer = await peer.createAnswer();
      if (generation !== this.#generation) return;
      await peer.setLocalDescription({ type: "answer", sdp: answer });
      if (generation !== this.#generation) return;
      if (this.#options.send({ type: "rtc_answer", sdp: answer })) this.#answers += 1;
      // candidates the server sent before its first offer
      const early = this.#early;
      this.#early = [];
      for (const c of early) await this.#addCandidate(peer, c);
    });
  }

  #candidate(c: IceCandidateInit | null): void {
    this.#enqueue(async () => {
      const peer = this.#peer;
      if (peer === null) {
        this.#early.push(c);
        return;
      }
      await this.#addCandidate(peer, c);
    });
  }

  async #addCandidate(peer: PeerLike, c: IceCandidateInit | null): Promise<void> {
    try {
      await peer.addIceCandidate(c);
    } catch (err) {
      // a candidate that cannot be used (e.g. an unknown mid) or an end marker the browser rejects does not
      // break the connection: report it, keep going
      this.events.emit("error", asError(err));
    }
  }

  #createPeer(generation: number): PeerLike {
    this.#endSent = false;
    this.#peerState = "new";
    const peer = this.#options.createPeer({
      onCandidate: (c) => {
        if (generation !== this.#generation) return;
        const end = c === null || c.candidate === "";
        if (end && this.#endSent) return;
        const msg = candidateMessage(c);
        if (msg === null) return;
        if (end) this.#endSent = true;
        this.#options.send(msg);
      },
      onTrack: (mid, track) => {
        if (generation === this.#generation) this.events.emit("track", { mid, track });
      },
      onState: (state) => {
        if (generation === this.#generation) this.#onPeerState(state);
      },
    });
    this.#peer = peer;
    return peer;
  }

  #onPeerState(state: PeerConnectionState): void {
    const before = this.#peerState;
    this.#peerState = state;
    switch (state) {
      case "connected":
        this.#setState("connected");
        break;
      case "disconnected":
        this.#setState(before === "connected" || this.#state === "connected" ? "interrupted" : "connecting");
        break;
      case "failed":
        this.#setState("failed");
        break;
      case "new":
      case "connecting":
        if (this.#state !== "interrupted") this.#setState("connecting");
        break;
      case "closed":
        break;
    }
  }

  #enqueue(step: (generation: number) => Promise<void>): void {
    const generation = this.#generation;
    this.#queue = this.#queue.then(async () => {
      if (generation !== this.#generation) return;
      try {
        await step(generation);
      } catch (err) {
        if (generation !== this.#generation) return;
        this.#setState("failed");
        this.events.emit("error", asError(err));
      }
    });
  }

  #teardown(): void {
    this.#generation += 1;
    this.#early = [];
    const peer = this.#peer;
    this.#peer = null;
    if (peer === null) return;
    try {
      peer.close();
    } catch {
      // already closed
    }
    this.events.emit("reset", null);
  }

  #setState(state: VideoLinkState): void {
    if (state === this.#state) return;
    this.#state = state;
    this.events.emit("state", state);
  }
}
