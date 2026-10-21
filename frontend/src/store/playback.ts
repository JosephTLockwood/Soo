import { create } from "zustand";

export type PlaybackSpeed = 1 | 5 | 25;

interface PlaybackState {
  /** current robot sample index */
  index: number;
  playing: boolean;
  speed: PlaybackSpeed;
}

/** Robot playback lives apart from the main store: it changes every frame while playing. */
export const usePlayback = create<PlaybackState>(() => ({ index: 0, playing: false, speed: 5 }));

export function setPlaybackIndex(index: number) {
  usePlayback.setState({ index: Math.max(0, index) });
}

export function setPlaying(playing: boolean) {
  usePlayback.setState({ playing });
}

export function setSpeed(speed: PlaybackSpeed) {
  usePlayback.setState({ speed });
}

export function resetPlayback() {
  usePlayback.setState({ index: 0, playing: false });
}
