// A session view from the wire into the view the app uses (docs/API.md "Binary view data").
// The response names its large parts by content hash; the bytes are fetched once and kept while
// a view still names them, so a response whose program did not change (a save, a pack change)
// fetches nothing and decodes nothing: the app gets the very same program object back.
import type { KrlModule, PlateView, ProgramView, RobotPreview, RobotView, SessionView, WireProgramView, WireRobotView, WireSessionView } from "./types";
import { collectHashes, decodeEvents, decodeText, MoveTable, OverhangTable, SampleTable, TraceTable, type Buffers, type WireTable, type WireText } from "./tables";

export type FetchBuffer = (hash: string) => Promise<ArrayBuffer>;

export class ViewHydrator {
  /** the buffers the last view named, by hash: bounded by one view */
  private held = new Map<string, ArrayBuffer>();
  private inflight = new Map<string, Promise<ArrayBuffer>>();
  /** what was decoded last per place in the view, by the descriptor it was decoded from */
  private decoded = new Map<string, { key: string; value: unknown }>();
  private program: ProgramView | null = null;

  constructor(private readonly fetchBuffer: FetchBuffer) {}

  /** Hashes held now (tests, diagnostics). */
  heldHashes(): string[] {
    return [...this.held.keys()];
  }

  private load(hash: string): Promise<ArrayBuffer> {
    const have = this.held.get(hash);
    if (have) return Promise.resolve(have);
    let p = this.inflight.get(hash);
    if (!p) {
      p = this.fetchBuffer(hash).finally(() => this.inflight.delete(hash));
      this.inflight.set(hash, p);
    }
    return p;
  }

  private once<T>(slot: string, wire: unknown, make: () => T): T {
    const key = JSON.stringify(wire);
    const last = this.decoded.get(slot);
    if (last && last.key === key) return last.value as T;
    const value = make();
    this.decoded.set(slot, { key, value });
    return value;
  }

  async hydrate(wire: WireSessionView): Promise<SessionView> {
    const wanted = [...collectHashes(wire).keys()];
    const bytes = await Promise.all(wanted.map((h) => this.load(h)));
    const buffers = new Map(wanted.map((h, i) => [h, bytes[i]]));
    this.held = buffers; // what this view does not name is let go
    for (const slot of [...this.decoded.keys()]) if (slot.startsWith("text:") && !buffers.has(slot.slice(5))) this.decoded.delete(slot);

    const samples = (slot: string, r: WireRobotView) => this.once(slot, r.samples, () => SampleTable.decode(r.samples, buffers));
    const out: SessionView = { config: wire.config, program: wire.program ? this.hydrateProgram(wire.program, buffers) : wire.program };
    if (wire.plate !== undefined) {
      const o = wire.plate?.overhang;
      out.plate = wire.plate && ({ ...wire.plate, overhang: o && this.once("overhang", o, () => OverhangTable.decode(o, buffers)) } as PlateView);
    }
    if (wire.robot_preview !== undefined) {
      const p = wire.robot_preview;
      out.robot_preview = p && this.once("preview", p, () => ({ ...p, samples: samples("preview.samples", p) }) as RobotPreview);
    }
    return out;
  }

  private text(t: WireText, buffers: Buffers): string {
    if (typeof t === "string") return t;
    return t.hash ? this.once(`text:${t.hash}`, t.hash, () => decodeText(t, buffers)) : decodeText(t, buffers);
  }

  private hydrateProgram(w: WireProgramView, buffers: Buffers): ProgramView {
    if (this.program && this.program.view_id === w.view_id) return this.program;
    const table = <T>(slot: string, t: WireTable, decode: (t: WireTable, b: Buffers) => T) => this.once(slot, t, () => decode(t, buffers));
    const robot = w.robot && ({ ...w.robot, samples: table("samples", w.robot.samples, SampleTable.decode) } as RobotView);
    const krl = w.krl && {
      ...w.krl,
      modules: w.krl.modules.map((m): KrlModule => ({ ...m, src: this.text(m.src, buffers), dat: this.text(m.dat, buffers) })),
      trace: table("trace", w.krl.trace, TraceTable.decode),
    };
    this.program = {
      ...w,
      text: this.text(w.text, buffers),
      moves: table("moves", w.moves, MoveTable.decode),
      events: table("events", w.events, decodeEvents),
      krl,
      robot,
    };
    return this.program;
  }
}
