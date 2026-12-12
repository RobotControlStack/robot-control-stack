// Camera windows for the video unit tests.

import type { VideoWindow } from "../../../src/protocol/codec";

export function videoWindow(name: string, trackId: string | null, extra: Partial<VideoWindow> = {}): VideoWindow {
  return {
    name,
    width: 640,
    height: 480,
    stereo: false,
    track_id: trackId,
    placement: { pos: [0.9, 0, 0.9], rot: [0, 0, 0, 1], width: 0.4 },
    ...extra,
  };
}
