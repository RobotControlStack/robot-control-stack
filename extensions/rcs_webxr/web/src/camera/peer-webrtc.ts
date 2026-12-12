// The browser's RTCPeerConnection behind `PeerLike` (src/camera/signalling.ts). Thin glue: LAN only (no ICE
// servers), receive-only (the app adds no tracks; the server's send-only transceivers become receive-only
// ones when the offer is applied).

import type { IceCandidateInit, PeerFactory, PeerLike } from "./signalling";

export const RTC_CONFIGURATION: RTCConfiguration = {
  // the PC and the headset are on the same network: host candidates only, no STUN or TURN
  iceServers: [],
  bundlePolicy: "max-bundle",
};

export function webrtcPeerFactory(config: RTCConfiguration = RTC_CONFIGURATION): PeerFactory<MediaStreamTrack> {
  return (handlers) => {
    const pc = new RTCPeerConnection(config);
    pc.onicecandidate = (ev) => {
      const c = ev.candidate;
      handlers.onCandidate(c === null ? null : { candidate: c.candidate, sdpMid: c.sdpMid, sdpMLineIndex: c.sdpMLineIndex });
    };
    pc.ontrack = (ev) => {
      handlers.onTrack(ev.transceiver.mid, ev.track);
    };
    pc.onconnectionstatechange = () => {
      handlers.onState(pc.connectionState);
    };
    const peer: PeerLike = {
      async setRemoteDescription(description) {
        await pc.setRemoteDescription(description);
      },
      async createAnswer() {
        const answer = await pc.createAnswer();
        if (answer.sdp === undefined || answer.sdp === "") throw new Error("createAnswer returned no SDP");
        return answer.sdp;
      },
      async setLocalDescription(description) {
        await pc.setLocalDescription(description);
      },
      async addIceCandidate(candidate: IceCandidateInit | null) {
        // null: the end of the remote candidates (an empty candidate applies to every media section)
        await pc.addIceCandidate(candidate ?? { candidate: "", sdpMid: null, sdpMLineIndex: null });
      },
      close() {
        pc.onicecandidate = null;
        pc.ontrack = null;
        pc.onconnectionstatechange = null;
        pc.close();
      },
    };
    return peer;
  };
}
