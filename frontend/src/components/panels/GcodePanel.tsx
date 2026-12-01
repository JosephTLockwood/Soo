import { useEffect, useMemo, useRef } from "react";
import type { Diagnostic, ProgramView } from "@/api/types";
import { cn } from "@/lib/cn";
import { categoryAt } from "@/lib/geometry";
import { derive, select, useApp } from "@/store/app";
import { SeverityIcon } from "@/components/ui/badges";
import { CodeView, type CodeViewHandle } from "./CodeView";

enum K {
  None = 0,
  Weld = 1,
  Travel = 2,
  Rapid = 3,
  On = 4,
  Off = 5,
}

const KIND_BAR: Record<number, string> = {
  [K.Weld]: "bg-weld",
  [K.Travel]: "bg-travel",
  [K.Rapid]: "bg-rapid/70",
  [K.On]: "bg-on",
  [K.Off]: "bg-off",
};

function lineKinds(p: ProgramView): Uint8Array {
  const out = new Uint8Array(p.line_count + 2);
  for (let i = 0; i < p.moves.length; i++) {
    const line = p.moves.line[i];
    if (out[line]) continue;
    const c = categoryAt(p.moves, i);
    out[line] = c === "weld" ? K.Weld : c === "travel" ? K.Travel : K.Rapid;
  }
  for (const e of p.events) {
    if (e.kind === "deposit_on") out[e.line] = K.On;
    else if (e.kind === "deposit_off") out[e.line] = K.Off;
  }
  return out;
}

const WORD = /([A-Za-z])(\s*[-+]?(?:\d+\.?\d*|\.\d+))|(\s+)|([^\s])/g;

export function GcodeText({ text, markers }: { text: string; markers: { on: string | null; off: string | null } }) {
  let cut = text.length;
  const sc = text.indexOf(";");
  const pa = text.indexOf("(");
  if (sc >= 0) cut = Math.min(cut, sc);
  if (pa >= 0) cut = Math.min(cut, pa);
  const code = text.slice(0, cut);
  const comment = text.slice(cut);
  const parts: React.ReactNode[] = [];
  let m: RegExpExecArray | null;
  let i = 0;
  WORD.lastIndex = 0;
  while ((m = WORD.exec(code))) {
    const k = i++;
    if (m[3]) {
      parts.push(m[3]);
      continue;
    }
    if (m[4]) {
      parts.push(
        <span key={k} className="text-bad underline decoration-dotted">
          {m[4]}
        </span>,
      );
      continue;
    }
    const L = m[1].toUpperCase();
    const word = (L + m[2].trim()).replace(/^M0+(\d)/, "M$1");
    if (L === "G")
      parts.push(
        <span key={k} className="font-semibold text-syn-kw">
          {m[0]}
        </span>,
      );
    else if (L === "M") {
      const isOn = markers.on && word === markers.on;
      const isOff = markers.off && word === markers.off;
      parts.push(
        <span key={k} className={cn("font-semibold", isOn ? "text-on" : isOff ? "text-off" : "text-syn-m")}>
          {m[0]}
        </span>,
      );
    } else if ("XYZIJK".includes(L))
      parts.push(
        <span key={k}>
          <span className="text-muted">{m[1]}</span>
          <span className="text-syn-num">{m[2]}</span>
        </span>,
      );
    else if (L === "F")
      parts.push(
        <span key={k} className="text-syn-f">
          {m[0]}
        </span>,
      );
    else if (L === "N")
      parts.push(
        <span key={k} className="text-faint">
          {m[0]}
        </span>,
      );
    else
      parts.push(
        <span key={k} className="text-warn">
          {m[0]}
        </span>,
      );
  }
  return (
    <>
      {parts}
      {comment && <span className="italic text-faint">{comment}</span>}
    </>
  );
}

function worst(ds: Diagnostic[] | undefined): Diagnostic | undefined {
  if (!ds?.length) return undefined;
  return ds.find((d) => d.severity === "error") ?? ds.find((d) => d.severity === "warning") ?? ds[0];
}

export function useMarkers() {
  const markers = useApp((s) => s.session?.config.sections.find((x) => x.name === "markers"));
  return useMemo(() => {
    const v = markers?.values ?? {};
    const norm = (w: unknown) => (typeof w === "string" && w ? w.toUpperCase().replace(/^M0+(\d)/, "M$1") : null);
    return { on: norm(v.deposit_on), off: norm(v.deposit_off) };
  }, [markers]);
}

export function GcodePanel({ program }: { program: ProgramView }) {
  const d = derive(program);
  const sel = useApp((s) => s.selection);
  const markers = useMarkers();
  const kinds = useMemo(() => lineKinds(program), [program]);
  const ref = useRef<CodeViewHandle>(null);
  const mounted = useRef(false);

  useEffect(() => {
    if (sel.line != null && (sel.origin !== "gcode" || !mounted.current)) {
      const l = sel.line;
      requestAnimationFrame(() => ref.current?.scrollToLine(l));
    }
    mounted.current = true;
  }, [sel.seq, sel.line, sel.origin]);

  const lineCount = Math.max(d.lines.length, 1);
  return (
    <CodeView
      ref={ref}
      ariaLabel={`G-code source of ${program.name}`}
      lineCount={lineCount}
      gutterWidth={78}
      onLineClick={(l) => select(sel.line === l && sel.origin === "gcode" ? null : l, "gcode")}
      rowClass={(l) => {
        if (l === sel.line) return "row-sel";
        const w = worst(d.diagByLine.get(l));
        return w?.severity === "error" ? "row row-err" : w?.severity === "warning" ? "row row-warn" : "row";
      }}
      gutter={(l) => {
        const w = worst(d.diagByLine.get(l));
        const k = kinds[l];
        return (
          <>
            <span className="flex w-4 justify-center">{w && <SeverityIcon severity={w.severity} className="size-3" />}</span>
            <span className={cn("mr-1 h-3.5 w-[3px] rounded-full", KIND_BAR[k] ?? "bg-transparent")} />
          </>
        );
      }}
      renderLine={(l) => {
        const text = d.lines[l - 1] ?? "";
        const ds = d.diagByLine.get(l);
        const w = worst(ds);
        return (
          <>
            <span className="text-fg">
              <GcodeText text={text} markers={markers} />
            </span>
            {w && (
              <span
                className={cn(
                  "ml-6 truncate font-sans text-xs",
                  w.severity === "error" ? "text-bad" : w.severity === "warning" ? "text-warn" : "text-info",
                )}
              >
                {w.code} · {w.message}
                {ds && ds.length > 1 ? `  (+${ds.length - 1} more)` : ""}
              </span>
            )}
          </>
        );
      }}
    />
  );
}
