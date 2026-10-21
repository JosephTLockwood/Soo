import { Bot, Pause, Play, SkipBack, SkipForward } from "lucide-react";
import type { ProgramView } from "@/api/types";
import { cn } from "@/lib/cn";
import { duration, int, num } from "@/lib/format";
import { limitFraction, nextIssue, robotStatusText } from "@/lib/robot";
import { derive, setView, useApp } from "@/store/app";
import { setPlaybackIndex, setPlaying, setSpeed, usePlayback, type PlaybackSpeed } from "@/store/playback";
import { Segmented, Slider } from "@/components/ui/controls";
import { Tooltip } from "@/components/ui/tooltip";

/** Wrist thresholds from the [robot] section; the back end's defaults when absent. */
function useWristLimits() {
  const robot = useApp((s) => s.session?.config.sections.find((x) => x.name === "robot"));
  const v = robot?.values ?? {};
  const n = (x: unknown, d: number) => (typeof x === "number" && Number.isFinite(x) ? x : d);
  return { sing: n(v.wrist_singularity_deg, 1), warn: n(v.wrist_warning_deg, 5) };
}

export function RobotToggle() {
  const on = useApp((s) => s.view.showRobot);
  return (
    <Tooltip content={on ? "Showing path + robot. Click for path only." : "Showing path only. Click to add the robot."} shortcut="R">
      <button
        aria-pressed={on}
        onClick={() => setView({ showRobot: !on })}
        className={cn(
          "inline-flex h-7 items-center gap-1.5 rounded px-2.5 text-xs font-medium transition-colors hover:bg-hover hover:text-fg",
          on ? "bg-hover text-fg" : "text-muted",
        )}
      >
        <Bot className="size-3.5" />
        Robot
      </button>
    </Tooltip>
  );
}

const SPEEDS: PlaybackSpeed[] = [1, 5, 25];

/** Beads not deposited yet at the playback position: faint or hidden. */
function AheadToggle() {
  const ahead = useApp((s) => s.view.ahead);
  return (
    <div className="flex shrink-0 items-center gap-1.5">
      <span className="text-2xs text-faint">Ahead</span>
      <Segmented<"faint" | "hidden">
        ariaLabel="Beads not deposited yet"
        size="sm"
        value={ahead}
        onChange={(v) => setView({ ahead: v })}
        options={[
          { value: "faint", label: "Faint", tooltip: "Beads still to come are drawn faint" },
          { value: "hidden", label: "Hidden", tooltip: "Show only what is deposited so far" },
        ]}
      />
    </div>
  );
}

export function PlaybackBar({ program }: { program: ProgramView }) {
  const robot = program.robot!;
  const d = derive(program);
  const { index, playing, speed } = usePlayback();
  const n = robot.samples.length;
  const s = robot.samples[Math.min(index, n - 1)];
  const line = s ? program.moves[s.move]?.line : null;
  const t = duration(d.robot.times[index] ?? 0);
  const total = duration(d.robot.times[n - 1] ?? 0);
  const prev = nextIssue(d.robot.issueSamples, index, -1);
  const next = nextIssue(d.robot.issueSamples, index, 1);
  const jump = (i: number | null) => {
    if (i == null) return;
    setPlaying(false);
    setPlaybackIndex(i);
  };
  const btn = "inline-flex size-7 items-center justify-center rounded text-muted hover:bg-hover hover:text-fg disabled:opacity-35 disabled:hover:bg-transparent";
  return (
    <div className="overlay pointer-events-auto flex w-full items-center gap-2 px-2 py-1.5">
      <Tooltip content={playing ? "Pause" : "Play the robot along the path"} shortcut="Space">
        <button
          aria-label={playing ? "Pause" : "Play"}
          onClick={() => {
            if (!playing && index >= n - 1) setPlaybackIndex(0);
            setPlaying(!playing);
          }}
          className="inline-flex size-8 items-center justify-center rounded bg-hover text-fg hover:bg-line-strong"
        >
          {playing ? <Pause className="size-4" /> : <Play className="size-4" />}
        </button>
      </Tooltip>
      <Segmented<string>
        ariaLabel="Playback speed"
        size="sm"
        value={String(speed)}
        onChange={(v) => setSpeed(Number(v) as PlaybackSpeed)}
        options={SPEEDS.map((x) => ({ value: String(x), label: <span className="font-mono">{x}×</span> }))}
      />
      <Tooltip content="Previous robot issue">
        <button aria-label="Previous robot issue" className={btn} disabled={prev == null} onClick={() => jump(prev)}>
          <SkipBack className="size-3.5" />
        </button>
      </Tooltip>
      <Tooltip content="Next robot issue">
        <button aria-label="Next robot issue" className={btn} disabled={next == null} onClick={() => jump(next)}>
          <SkipForward className="size-3.5" />
        </button>
      </Tooltip>
      <div className="relative min-w-[120px] flex-1 px-1">
        {/* issue marks on the track */}
        <div className="pointer-events-none absolute inset-x-1 top-1/2 h-3 -translate-y-1/2">
          {d.robot.issueSamples.map((i, k) => (
            <span
              key={i}
              className={cn("absolute top-0 h-3 w-[2px] -translate-x-1/2 rounded-full", d.robot.issueSeverity[k] === "error" ? "bg-bad" : "bg-warn")}
              style={{ left: `${(i / Math.max(1, n - 1)) * 100}%` }}
            />
          ))}
        </div>
        <Slider
          label="Robot playback position"
          value={Math.min(index, n - 1)}
          min={0}
          max={Math.max(0, n - 1)}
          onValueChange={(v) => {
            setPlaying(false);
            setPlaybackIndex(v);
          }}
        />
      </div>
      <AheadToggle />
      <div className="w-[150px] shrink-0 text-right font-mono text-2xs leading-tight text-muted tnum">
        <div>
          <span className="font-semibold text-fg">{line != null ? `L${line}` : "—"}</span> · {int(index + 1)}/{int(n)}
        </div>
        <div>
          {t.value}
          {t.unit && ` ${t.unit}`} / {total.value}
          {total.unit && ` ${total.unit}`}
        </div>
      </div>
    </div>
  );
}

/** A1–A6 at the current sample, each with its limits as a small bar. Docked above the title block. */
export function JointPanel({ program }: { program: ProgramView }) {
  const robot = program.robot!;
  const index = usePlayback((s) => s.index);
  const wrist = useWristLimits();
  const s = robot.samples[Math.min(index, robot.samples.length - 1)];
  const status = robotStatusText(robot);
  const limits = robot.model?.joint_limits_deg ?? [];
  return (
    <div className="pointer-events-auto w-[372px] border-l border-t border-rule bg-raised text-fg">
      <div className="flex items-center gap-2 border-b border-rule/60 px-2 py-1.5">
        <span className="caps">Robot</span>
        <span className={cn("min-w-0 flex-1 truncate text-2xs", status.tone === "bad" ? "text-bad" : status.tone === "warn" ? "text-warn" : "text-muted")}>
          {status.text}
        </span>
        {s && !s.ok && <span className="shrink-0 rounded bg-bad/15 px-1 font-mono text-2xs font-semibold text-bad">ISSUE HERE</span>}
      </div>
      <div className="grid grid-cols-2 gap-x-4 gap-y-1 px-2 py-1.5">
        {(s?.joints ?? []).map((j, i) => {
          const lim = limits[i];
          const f = limitFraction(j, lim);
          const isA5 = i === 4;
          const a5Tone = isA5 && Math.abs(j) < wrist.sing ? "bad" : isA5 && Math.abs(j) < wrist.warn ? "warn" : null;
          const outside = lim && (j < lim[0] || j > lim[1]);
          return (
            <Tooltip key={i} content={lim ? `A${i + 1} limits ${lim[0]}° … ${lim[1]}°` : `A${i + 1}: limits unknown`} side="top">
              <div className={cn("flex items-center gap-2 rounded px-1", a5Tone === "bad" && "bg-bad/10", a5Tone === "warn" && "bg-warn/10")}>
                <span className="w-5 font-mono text-2xs font-semibold text-muted">A{i + 1}</span>
                <span
                  className={cn(
                    "w-[52px] text-right font-mono text-xs tnum",
                    outside || a5Tone === "bad" ? "text-bad" : a5Tone === "warn" ? "text-warn" : "text-fg",
                  )}
                >
                  {num(j, 1)}°
                </span>
                <span className="relative h-1.5 flex-1 rounded-full bg-line">
                  {isA5 && lim && (
                    // A5 = 0 is the wrist singularity: mark where it sits on the bar
                    <span className="absolute top-[-2px] h-[10px] w-px bg-warn" style={{ left: `${limitFraction(0, lim) * 100}%` }} />
                  )}
                  <span
                    className={cn("absolute top-1/2 size-2 -translate-x-1/2 -translate-y-1/2 rounded-full", outside ? "bg-bad" : "bg-fg")}
                    style={{ left: `${f * 100}%` }}
                  />
                </span>
              </div>
            </Tooltip>
          );
        })}
      </div>
    </div>
  );
}

export function RobotNotice({ program }: { program: ProgramView }) {
  const status = robotStatusText(program.robot);
  return (
    <div className="overlay pointer-events-auto flex items-center gap-2 px-3 py-1.5 text-xs text-muted">
      <Bot className="size-3.5" />
      {status.text}
    </div>
  );
}
