import { create } from "zustand";
import type { SegmentBuffer } from "@/lib/geometry";

interface HoverState {
  id: number | null;
  x: number;
  y: number;
  pickSet: SegmentBuffer | null;
  set: (id: number | null, x: number, y: number) => void;
  setPickSet: (p: SegmentBuffer | null) => void;
}

/** Hover lives outside the main store so pointer moves only re-render the tooltip + highlight. */
export const useHover = create<HoverState>((set, get) => ({
  id: null,
  x: 0,
  y: 0,
  pickSet: null,
  set: (id, x, y) => {
    const s = get();
    if (s.id === id && (id === null || (s.x === x && s.y === y))) return;
    set({ id, x, y });
  },
  setPickSet: (pickSet) => set({ pickSet, id: null }),
}));
