import { Check, Copy, FileCode2, Link2, Loader2 } from "lucide-react";
import { isPlanning, PlanningNote } from "@/components/PlanningProgress";
import { useEffect, useMemo, useRef, useState } from "react";
import type { ProgramView } from "@/api/types";
import { cn } from "@/lib/cn";
import { tokenizeKrl, type KrlTokenType } from "@/lib/krlHighlight";
import { gcodeLineForKrl, krlLinesForGcode, moduleForGcode } from "@/lib/trace";
import { derive, select, useApp } from "@/store/app";
import { Segmented, Select } from "@/components/ui/controls";
import { IconButton } from "@/components/ui/button";
import { CodeView, type CodeViewHandle } from "./CodeView";
import { PanelEmpty } from "./PanelEmpty";

const TOKEN_CLS: Record<KrlTokenType, string> = {
  kw: "text-syn-kw font-semibold",
  comment: "text-faint italic",
  num: "text-syn-num",
  sys: "text-syn-sys",
  directive: "text-syn-m",
  str: "text-syn-f",
  id: "text-fg",
  punct: "text-muted",
  ws: "",
};

function KrlLine({ text }: { text: string }) {
  const toks = useMemo(() => tokenizeKrl(text), [text]);
  const mock = /MOCK \/ PREVIEW|UNVERIFIED|NOT ROBOT-READY|NOT CHECKED/.test(text) && text.trimStart().startsWith(";");
  return (
    <span className={cn(mock && "rounded-sm bg-warn/10 text-warn [&_*]:!text-warn")}>
      {toks.map((t, i) => (
        <span key={i} className={TOKEN_CLS[t.t]}>
          {t.s}
        </span>
      ))}
    </span>
  );
}

export function KrlPanel({ program }: { program: ProgramView }) {
  const krl = program.krl;
  const d = derive(program);
  const sel = useApp((s) => s.selection);
  const [moduleName, setModuleName] = useState<string>(krl?.modules[0]?.name ?? "");
  const [file, setFile] = useState<"src" | "dat">("src");
  const [copied, setCopied] = useState(false);
  const ref = useRef<CodeViewHandle>(null);
  const order = useMemo(() => krl?.modules.map((m) => m.name) ?? [], [krl]);
  const mod = krl?.modules.find((m) => m.name === moduleName) ?? krl?.modules[0];
  const lines = useMemo(() => (mod ? (file === "src" ? mod.src : mod.dat).split(/\r?\n/) : []), [mod, file]);

  useEffect(() => {
    if (krl && !krl.modules.some((m) => m.name === moduleName)) setModuleName(krl.modules[0]?.name ?? "");
  }, [krl, moduleName]);

  // Follow the selection from 3D / G-code / Problems into the KRL.
  const traced = useMemo(() => (mod && sel.line != null ? new Set(krlLinesForGcode(d.trace, sel.line, mod.name)) : new Set<number>()), [d, sel.line, mod]);
  useEffect(() => {
    if (!krl || sel.line == null || sel.origin === "krl") return;
    const target = moduleForGcode(d.trace, sel.line, order);
    if (target && target !== moduleName) {
      setModuleName(target);
      setFile("src");
      return;
    }
    const ls = mod ? krlLinesForGcode(d.trace, sel.line, mod.name) : [];
    if (ls.length && file === "src") {
      const l = ls[0];
      requestAnimationFrame(() => ref.current?.scrollToLine(l));
    }
  }, [sel.seq, sel.line, moduleName, file]);

  if (isPlanning(program))
    return (
      <PanelEmpty
        icon={<Loader2 className="animate-spin text-accent" />}
        title="KRL is written once the robot is planned"
        body={<PlanningNote what="the torch's turn per move goes into every LIN, so the KRL waits for it" />}
      />
    );
  if (!krl || !mod)
    return (
      <PanelEmpty
        icon={<FileCode2 />}
        title="No KRL generated"
        body={
          program.stage_failed
            ? `Conversion stopped at the ${program.stage_failed} stage. KRL is only generated when config, G-code and plan stages have no errors — see Problems.`
            : "The back end returned no KRL for this program."
        }
      />
    );

  const copy = async () => {
    try {
      await navigator.clipboard.writeText(file === "src" ? mod.src : mod.dat);
      setCopied(true);
      setTimeout(() => setCopied(false), 1400);
    } catch {
      /* clipboard blocked */
    }
  };

  return (
    <div className="flex h-full flex-col">
      <div className="flex h-10 shrink-0 items-center gap-2 border-b border-line px-3">
        {krl.modules.length <= 4 ? (
          <Segmented
            ariaLabel="KRL module"
            size="sm"
            value={mod.name}
            onChange={setModuleName}
            options={krl.modules.map((m) => ({
              value: m.name,
              label: (
                <span className="font-mono">
                  {m.name}
                  {m.role === "main" && krl.modules.length > 1 && <span className="ml-1 font-sans text-2xs text-faint">main</span>}
                </span>
              ),
            }))}
          />
        ) : (
          <Select
            ariaLabel="KRL module"
            mono
            className="h-7 w-[260px]"
            value={mod.name}
            onChange={setModuleName}
            options={krl.modules.map((m, i) => ({ value: m.name, label: m.name, hint: m.role === "main" ? "main" : `part ${i}` }))}
          />
        )}
        <Segmented
          ariaLabel="File"
          size="sm"
          value={file}
          onChange={setFile}
          options={[
            { value: "src", label: <span className="font-mono">.src</span> },
            { value: "dat", label: <span className="font-mono">.dat</span> },
          ]}
        />
        <div className="ml-auto flex items-center gap-3 text-xs text-muted">
          <span className="hidden items-center gap-1 lg:inline-flex">
            <Link2 className="size-3.5" /> Click a motion line to find its G-code
          </span>
          <span className="tnum">{lines.length} lines</span>
          <IconButton label={copied ? "Copied" : `Copy ${mod.name}.${file}`} size="icon-sm" onClick={copy}>
            {copied ? <Check className="text-good" /> : <Copy />}
          </IconButton>
        </div>
      </div>
      <div className="min-h-0 flex-1">
        <CodeView
          ref={ref}
          ariaLabel={`KRL ${mod.name}.${file}`}
          lineCount={lines.length}
          gutterWidth={56}
          onLineClick={(l) => {
            if (file !== "src") return;
            const g = gcodeLineForKrl(d.trace, mod.name, l, lines[l - 1]);
            if (g != null) select(g, "krl");
          }}
          rowClass={(l) => (traced.has(l) && file === "src" ? "row-sel" : "row")}
          gutter={(l) =>
            file === "src" && d.trace.byKrl.get(mod.name)?.has(l) ? <span className="size-1.5 rounded-full bg-select/60" /> : null
          }
          renderLine={(l) => <KrlLine text={lines[l - 1] ?? ""} />}
        />
      </div>
    </div>
  );
}
