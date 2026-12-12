import { describe, expect, it } from "vitest";

import type { RtcCandidate, ToServerMessage } from "../../../src/protocol/codec";
import { encode } from "../../../src/protocol/codec";
import { MAX_CANDIDATE_LENGTH, VideoSignalling, candidateMessage, remoteCandidate } from "../../../src/camera/signalling";
import type { VideoLinkState } from "../../../src/camera/signalling";
import { fakePeers, flush } from "./fake-peer";
import type { FakeTrack } from "./fake-peer";

const CANDIDATE = "candidate:1 1 udp 2122260223 192.168.1.20 50000 typ host generation 0";

function build(connected = true, auto = true) {
  const { peers, factory } = fakePeers(auto);
  const sent: ToServerMessage[] = [];
  const link = { connected };
  const signalling = new VideoSignalling<FakeTrack>({
    createPeer: factory,
    send: (msg) => {
      if (!link.connected) return false;
      // every message the signalling sends must be valid on the wire
      encode(msg);
      sent.push(msg);
      return true;
    },
  });
  const states: VideoLinkState[] = [];
  const tracks: { mid: string | null; track: FakeTrack }[] = [];
  const errors: string[] = [];
  let resets = 0;
  signalling.events.on("state", (s) => states.push(s));
  signalling.events.on("track", (t) => tracks.push(t));
  signalling.events.on("error", (e) => errors.push(e.message));
  signalling.events.on("reset", () => {
    resets += 1;
  });
  const offer = (sdp: string) => signalling.handle({ type: "rtc_offer", sdp });
  const candidate = (c: string, mid: string | null = "0", index: number | null = 0) =>
    signalling.handle({ type: "rtc_candidate", candidate: c, sdp_mid: mid, sdp_mline_index: index });
  return { signalling, peers, sent, link, states, tracks, errors, offer, candidate, resets: () => resets };
}

describe("candidate conversion", () => {
  it("converts local candidates to rtc_candidate and marks the end of candidates", () => {
    expect(candidateMessage({ candidate: CANDIDATE, sdpMid: "0", sdpMLineIndex: 0 })).toEqual({
      type: "rtc_candidate",
      candidate: CANDIDATE,
      sdp_mid: "0",
      sdp_mline_index: 0,
    });
    const end = { type: "rtc_candidate", candidate: "", sdp_mid: null, sdp_mline_index: null };
    expect(candidateMessage(null)).toEqual(end);
    expect(candidateMessage({ candidate: "", sdpMid: "0", sdpMLineIndex: 0 })).toEqual(end);
    expect(candidateMessage({ candidate: CANDIDATE, sdpMid: null, sdpMLineIndex: 70000 })?.sdp_mline_index).toBeNull();
  });

  it("drops candidates the protocol cannot carry", () => {
    expect(candidateMessage({ candidate: "x".repeat(MAX_CANDIDATE_LENGTH + 1), sdpMid: "0", sdpMLineIndex: 0 })).toBeNull();
    expect(candidateMessage({ candidate: CANDIDATE, sdpMid: "m".repeat(65), sdpMLineIndex: 0 })).toBeNull();
    expect(candidateMessage({ candidate: CANDIDATE, sdpMid: "", sdpMLineIndex: 0 })).toBeNull();
  });

  it("reads the server's candidates and its end marker", () => {
    const msg: RtcCandidate = { type: "rtc_candidate", candidate: CANDIDATE, sdp_mid: "1", sdp_mline_index: 1 };
    expect(remoteCandidate(msg)).toEqual({ candidate: CANDIDATE, sdpMid: "1", sdpMLineIndex: 1 });
    expect(remoteCandidate({ ...msg, candidate: "", sdp_mid: null, sdp_mline_index: null })).toBeNull();
  });
});

describe("VideoSignalling", () => {
  it("answers an offer: remote description, answer, local description, rtc_answer", async () => {
    const s = build();
    expect(s.signalling.state).toBe("off");
    expect(s.offer("offer-1")).toBe(true);
    expect(s.signalling.state).toBe("connecting");
    await s.signalling.idle();
    const peer = s.peers[0];
    expect(s.peers).toHaveLength(1);
    expect(peer?.calls).toEqual([
      { op: "setRemoteDescription", sdp: "offer-1" },
      { op: "createAnswer" },
      { op: "setLocalDescription", sdp: "answer-1" },
    ]);
    expect(s.sent).toEqual([{ type: "rtc_answer", sdp: "answer-1" }]);
    expect(s.signalling.answers).toBe(1);
    expect(s.signalling.active).toBe(true);
  });

  it("ignores messages that are not signalling and reports an rtc_answer from the server", () => {
    const s = build();
    expect(s.signalling.handle({ type: "status", status: { recording: false, last_command: null, text: "" } })).toBe(false);
    expect(s.signalling.handle({ type: "rtc_answer", sdp: "x" })).toBe(true);
    expect(s.errors).toHaveLength(1);
    expect(s.peers).toHaveLength(0);
  });

  it("follows the peer connection state", async () => {
    const s = build();
    s.offer("o");
    await s.signalling.idle();
    const h = s.peers[0]?.handlers;
    h?.onState("connecting");
    h?.onState("connected");
    expect(s.signalling.state).toBe("connected");
    h?.onState("disconnected");
    expect(s.signalling.state).toBe("interrupted");
    h?.onState("connecting");
    expect(s.signalling.state).toBe("interrupted");
    h?.onState("connected");
    h?.onState("failed");
    h?.onState("closed");
    expect(s.states).toEqual(["connecting", "connected", "interrupted", "connected", "failed"]);
  });

  it("reports a disconnect before the first connection as connecting", async () => {
    const s = build();
    s.offer("o");
    await s.signalling.idle();
    s.peers[0]?.handlers.onState("disconnected");
    expect(s.signalling.state).toBe("connecting");
  });

  it("trickles local candidates and sends the end marker once", async () => {
    const s = build();
    s.offer("o");
    await s.signalling.idle();
    const h = s.peers[0]?.handlers;
    h?.onCandidate({ candidate: CANDIDATE, sdpMid: "0", sdpMLineIndex: 0 });
    h?.onCandidate({ candidate: "x".repeat(3000), sdpMid: "0", sdpMLineIndex: 0 });
    h?.onCandidate({ candidate: "", sdpMid: "0", sdpMLineIndex: 0 });
    h?.onCandidate(null);
    expect(s.sent.slice(1)).toEqual([
      { type: "rtc_candidate", candidate: CANDIDATE, sdp_mid: "0", sdp_mline_index: 0 },
      { type: "rtc_candidate", candidate: "", sdp_mid: null, sdp_mline_index: null },
    ]);
  });

  it("adds the server's candidates after the offer, also those that came first", async () => {
    const s = build();
    s.candidate(CANDIDATE, "0", 0);
    await s.signalling.idle();
    expect(s.peers).toHaveLength(0);
    s.offer("o");
    s.candidate("", null, null);
    await s.signalling.idle();
    expect(s.peers[0]?.calls.slice(3)).toEqual([
      { op: "addIceCandidate", candidate: { candidate: CANDIDATE, sdpMid: "0", sdpMLineIndex: 0 } },
      { op: "addIceCandidate", candidate: null },
    ]);
  });

  it("keeps going when a candidate is rejected", async () => {
    const s = build();
    s.offer("o");
    await s.signalling.idle();
    const peer = s.peers[0];
    if (peer === undefined) throw new Error("no peer");
    peer.failOn = { op: "addIceCandidate", error: new Error("bad candidate") };
    s.candidate(CANDIDATE);
    await s.signalling.idle();
    expect(s.errors).toEqual(["bad candidate"]);
    expect(s.signalling.state).toBe("connecting");
  });

  it("renegotiates the same peer connection on a re-offer", async () => {
    const s = build();
    s.offer("o1");
    await s.signalling.idle();
    s.peers[0]?.handlers.onState("connected");
    s.offer("o2");
    // a re-offer keeps a working link "connected"
    expect(s.signalling.state).toBe("connected");
    await s.signalling.idle();
    expect(s.peers).toHaveLength(1);
    expect(s.sent.map((m) => (m.type === "rtc_answer" ? m.sdp : m.type))).toEqual(["answer-1", "answer-2"]);
  });

  it("queues an offer that arrives while the previous one is being answered", async () => {
    const s = build(true, false);
    s.offer("o1");
    await flush();
    const peer = s.peers[0];
    if (peer === undefined) throw new Error("no peer");
    // o1 is being applied; o2 and a candidate arrive meanwhile
    s.offer("o2");
    s.candidate(CANDIDATE);
    await flush();
    expect(peer.ops()).toEqual(["setRemoteDescription"]);
    for (let i = 0; i < 7; i++) {
      peer.release();
      await flush();
    }
    await s.signalling.idle();
    expect(peer.calls.map((c) => ("sdp" in c ? `${c.op}:${c.sdp}` : c.op))).toEqual([
      "setRemoteDescription:o1",
      "createAnswer",
      "setLocalDescription:answer-1",
      "setRemoteDescription:o2",
      "createAnswer",
      "setLocalDescription:answer-2",
      "addIceCandidate",
    ]);
    expect(s.sent.map((m) => m.type)).toEqual(["rtc_answer", "rtc_answer"]);
  });

  it("reports a failed negotiation and tries again with the next offer", async () => {
    const s = build();
    s.offer("o1");
    await flush();
    const peer = s.peers[0];
    if (peer === undefined) throw new Error("no peer");
    await s.signalling.idle();
    peer.failOn = { op: "setRemoteDescription", error: new Error("bad sdp") };
    s.offer("o2");
    await s.signalling.idle();
    expect(s.signalling.state).toBe("failed");
    expect(s.errors).toEqual(["bad sdp"]);
    s.offer("o3");
    expect(s.signalling.state).toBe("connecting");
    await s.signalling.idle();
    expect(s.sent.map((m) => (m.type === "rtc_answer" ? m.sdp : ""))).toEqual(["answer-1", "answer-2"]);
  });

  it("reports a non-Error rejection as an error", async () => {
    const { factory } = fakePeers();
    const errors: Error[] = [];
    const signalling = new VideoSignalling<FakeTrack>({
      createPeer: (h) => {
        const peer = factory(h);
        // eslint-disable-next-line @typescript-eslint/prefer-promise-reject-errors -- a browser API rejecting with a non-Error
        peer.setRemoteDescription = () => Promise.reject("plain string");
        return peer;
      },
      send: () => true,
    });
    signalling.events.on("error", (e) => errors.push(e));
    signalling.handle({ type: "rtc_offer", sdp: "o" });
    await signalling.idle();
    expect(errors[0]?.message).toBe("plain string");
  });

  it("emits tracks with their mid", async () => {
    const s = build();
    s.offer("o");
    await s.signalling.idle();
    const track = { id: "t0" };
    s.peers[0]?.handlers.onTrack("0", track);
    expect(s.tracks).toEqual([{ mid: "0", track }]);
  });

  it("closes the peer connection when the socket closes and negotiates afresh on the next connection", async () => {
    const s = build();
    s.offer("o1");
    await s.signalling.idle();
    const first = s.peers[0];
    if (first === undefined) throw new Error("no peer");
    first.handlers.onState("connected");
    s.signalling.connectionLost();
    expect(first.closed).toBe(true);
    expect(s.signalling.state).toBe("off");
    expect(s.signalling.active).toBe(false);
    expect(s.resets()).toBe(1);
    // late events of the closed peer are ignored
    first.handlers.onTrack("0", { id: "late" });
    first.handlers.onCandidate({ candidate: CANDIDATE, sdpMid: "0", sdpMLineIndex: 0 });
    first.handlers.onState("failed");
    expect(s.tracks).toHaveLength(0);
    expect(s.signalling.state).toBe("off");
    // a second connectionLost without a peer changes nothing
    s.signalling.connectionLost();
    expect(s.resets()).toBe(1);
    s.offer("o2");
    await s.signalling.idle();
    expect(s.peers).toHaveLength(2);
    expect(s.peers[1]?.calls[0]).toEqual({ op: "setRemoteDescription", sdp: "o2" });
  });

  it("drops the results of a negotiation that was running when the socket closed", async () => {
    const s = build();
    s.offer("o1");
    await s.signalling.idle();
    const peer = s.peers[0];
    if (peer === undefined) throw new Error("no peer");
    peer.auto = false;
    s.offer("o2");
    s.candidate(CANDIDATE);
    await flush();
    s.signalling.connectionLost();
    for (let i = 0; i < 5; i++) {
      peer.release();
      await flush();
    }
    await s.signalling.idle();
    expect(s.sent.map((m) => m.type)).toEqual(["rtc_answer"]);
    expect(peer.ops().filter((o) => o === "addIceCandidate")).toHaveLength(0);
    expect(s.signalling.state).toBe("off");
  });

  it("drops a step that fails after the socket closed", async () => {
    const s = build();
    s.offer("o1");
    await flush();
    const peer = s.peers[0];
    if (peer === undefined) throw new Error("no peer");
    await s.signalling.idle();
    peer.auto = false;
    s.offer("o2");
    await flush();
    s.signalling.connectionLost();
    peer.failOn = { op: "createAnswer", error: new Error("closed") };
    peer.release();
    await s.signalling.idle();
    expect(s.errors).toEqual([]);
    expect(s.signalling.state).toBe("off");
  });

  it("does not count an answer that could not be sent", async () => {
    const s = build(false);
    s.offer("o");
    await s.signalling.idle();
    expect(s.signalling.answers).toBe(0);
    expect(s.peers[0]?.ops()).toContain("setLocalDescription");
  });

  it("drops candidates that were waiting for an offer when the socket closes", async () => {
    const s = build();
    s.candidate(CANDIDATE);
    await s.signalling.idle();
    s.signalling.connectionLost();
    s.offer("o");
    await s.signalling.idle();
    expect(s.peers[0]?.ops()).toEqual(["setRemoteDescription", "createAnswer", "setLocalDescription"]);
  });

  it("swallows an error from closing the peer connection", async () => {
    const s = build();
    s.offer("o");
    await s.signalling.idle();
    const peer = s.peers[0];
    if (peer === undefined) throw new Error("no peer");
    peer.close = () => {
      throw new Error("already closed");
    };
    expect(() => {
      s.signalling.connectionLost();
    }).not.toThrow();
  });
});
