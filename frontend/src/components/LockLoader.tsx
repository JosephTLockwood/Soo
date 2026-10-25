import { useEffect, useRef, useState } from "react";
import { useApp } from "@/store/app";

/**
 * Loading screen while a part is read and sliced: a Great Lakes freighter locking up through the
 * Soo Locks. The boat cycles through the lock while the back end reads and slices; once slicing is
 * done (the request finishes, or the back end has moved on to choosing torch poses and the robot
 * check, which the top bar's progress pill shows), the boat in the lock sails on out of the upper
 * gate and only then does the screen close. The boat through means "sliced".
 *
 * Shown for busy labels that start with "Slicing", after a short delay so quick re-slices don't flash.
 */

const SHOW_AFTER_MS = 350;
const CYCLE_MS = 3400; // one boat through the lock while waiting
const FINISH_SPEED = 2.6; // once loaded, the boat in the lock finishes this much faster
const EXIT_T = 0.86; // the boat has left the upper gate

// Timeline of one lockage, t in [0, 1). At t = 1 the lock is back in its t = 0 state.
const seg = (t: number, a: number, b: number) => Math.min(1, Math.max(0, (t - a) / (b - a)));
const ease = (x: number) => x * x * (3 - 2 * x);
const LOW = 98; // water surface, lower river (St. Marys below the locks)
const HIGH = 66; // water surface, upper river (Lake Superior)

function lockState(t: number) {
  const enter = ease(seg(t, 0.02, 0.3));
  const lowerGate = seg(t, 0.3, 0.36) - seg(t, 0.94, 1); // 0 open, 1 closed
  const fill = ease(seg(t, 0.36, 0.6)) - ease(seg(t, 0.88, 0.96));
  const upperGate = 1 - seg(t, 0.6, 0.66) + seg(t, 0.84, 0.9); // closed except while the boat leaves
  const exit = ease(seg(t, 0.66, EXIT_T));
  const chamber = LOW + (HIGH - LOW) * fill;
  const boatX = t < 0.66 ? -60 + (178 + 60) * enter : 178 + (430 - 178) * exit;
  const boatY = t < 0.66 ? chamber : HIGH;
  return { lowerGate, upperGate, chamber, boatX, boatY: t >= EXIT_T ? HIGH : boatY };
}

function Laker({ x, y }: { x: number; y: number }) {
  // A laker: long low hull, pilothouse forward, engine house and stack aft. Bow points right.
  return (
    <g transform={`translate(${x - 44} ${y - 13})`}>
      <path d="M0 6 L80 6 Q88 6 90 10 L86 17 L4 17 Z" fill="rgb(var(--fg))" />
      <rect x="0" y="12" width="88" height="2" fill="rgb(var(--weld))" opacity="0.85" />
      <rect x="72" y="-2" width="10" height="8" rx="1" fill="rgb(var(--fg))" />
      <rect x="74" y="0" width="6" height="2" fill="rgb(var(--info))" />
      <rect x="2" y="-1" width="14" height="7" rx="1" fill="rgb(var(--fg))" />
      <rect x="6" y="-7" width="4" height="6" fill="rgb(var(--accent))" />
      {[22, 32, 42, 52, 62].map((h) => (
        <rect key={h} x={h} y="4" width="7" height="2" fill="rgb(var(--muted))" />
      ))}
    </g>
  );
}

function Water({ x0, x1, y }: { x0: number; x1: number; y: number }) {
  return (
    <g>
      <rect x={x0} y={y} width={x1 - x0} height={124 - y} fill="rgb(var(--info) / 0.28)" />
      <line x1={x0} x2={x1} y1={y} y2={y} stroke="rgb(var(--info))" strokeWidth="1.5" strokeDasharray="10 7" className="lock-ripple" />
    </g>
  );
}

function Gate({ x, closed }: { x: number; closed: number }) {
  // A lift gate: drops from above into the channel when closed.
  const h = 64 * closed;
  return <rect x={x - 3} y={124 - 64} width="6" height={h} fill="rgb(var(--accent))" rx="1" transform={`translate(0 ${64 - h})`} opacity={0.35 + 0.65 * closed} />;
}

function LockScene({ t }: { t: number }) {
  const s = lockState(t);
  return (
    <svg viewBox="0 0 360 140" className="w-full" role="img" aria-label="A freighter locking up through the Soo Locks">
      {/* the river below and above the lock, and the lock chamber between them */}
      <Water x0={0} x1={124} y={LOW} />
      <Water x0={124} x1={236} y={s.chamber} />
      <Water x0={236} x1={360} y={HIGH} />
      {/* gate piers stand beside the channel: behind the boat */}
      <rect x="118" y="40" width="4" height="84" fill="rgb(var(--rule) / 0.55)" />
      <rect x="238" y="40" width="4" height="84" fill="rgb(var(--rule) / 0.55)" />
      <rect x="112" y="36" width="16" height="4" rx="1" fill="rgb(var(--rule))" />
      <rect x="232" y="36" width="16" height="4" rx="1" fill="rgb(var(--rule))" />
      <Laker x={s.boatX} y={s.boatY} />
      {/* river bed, and the step up to Lake Superior */}
      <rect x="0" y="124" width="360" height="16" fill="rgb(var(--line-strong))" />
      <rect x="236" y="108" width="124" height="16" fill="rgb(var(--line-strong))" />
      <Gate x={126} closed={Math.max(0, Math.min(1, s.lowerGate))} />
      <Gate x={234} closed={Math.max(0, Math.min(1, s.upperGate))} />
      {/* level marks */}
      <text x="8" y={LOW - 6} className="fill-faint font-mono" fontSize="8">ST. MARYS</text>
      <text x="352" y={HIGH - 6} textAnchor="end" className="fill-faint font-mono" fontSize="8">SUPERIOR</text>
    </svg>
  );
}

function prefersReducedMotion() {
  return typeof window !== "undefined" && window.matchMedia?.("(prefers-reduced-motion: reduce)").matches;
}

export function LockLoader() {
  const busy = useApp((s) => s.busy);
  const phase = useApp((s) => s.progress?.phase);
  // hand over to the top bar's progress pill once slicing is done (planning, torch poses, robot check)
  const sliced = phase != null && phase !== "read" && phase !== "slice";
  const slicing = !!busy && busy.startsWith("Slicing") && !sliced;
  const [label, setLabel] = useState<string | null>(null);
  const [visible, setVisible] = useState(false);
  const [t, setT] = useState(0);
  const state = useRef({ t: 0, last: 0, finishing: false, raf: 0 });

  // show after a short delay; remember the label so it stays while the boat finishes
  useEffect(() => {
    if (!slicing) {
      state.current.finishing = true;
      return;
    }
    setLabel(busy);
    state.current.finishing = false;
    if (visible) return;
    const timer = setTimeout(() => {
      state.current = { t: 0, last: performance.now(), finishing: false, raf: 0 };
      setT(0);
      setVisible(true);
    }, SHOW_AFTER_MS);
    return () => clearTimeout(timer);
  }, [slicing, busy, visible]);

  // the animation: loop while loading; once loaded, run the current lockage until the boat is out
  useEffect(() => {
    if (!visible) return;
    if (prefersReducedMotion()) {
      const poll = setInterval(() => state.current.finishing && setVisible(false), 100);
      return () => clearInterval(poll);
    }
    const st = state.current;
    const tick = (now: number) => {
      const dt = now - st.last;
      st.last = now;
      let next = st.t + (dt / CYCLE_MS) * (st.finishing ? FINISH_SPEED : 1);
      if (st.finishing && (next >= EXIT_T || st.t >= EXIT_T)) {
        // a boat that is still waiting below the lock doesn't need to come through: done
        setT(Math.min(next, EXIT_T));
        setVisible(false);
        return;
      }
      if (next >= 1) next -= 1;
      st.t = next;
      setT(next);
      st.raf = requestAnimationFrame(tick);
    };
    st.last = performance.now();
    st.raf = requestAnimationFrame(tick);
    return () => cancelAnimationFrame(st.raf);
  }, [visible]);

  if (!visible) return null;
  const name = label?.replace(/^Slicing\s*/, "").replace(/…$/, "") || null;
  return (
    <div className="fixed inset-0 z-[85] flex animate-fade-in items-center justify-center bg-bg/70 backdrop-blur-[2px]" role="status" aria-live="polite" data-testid="lock-loader">
      <div className="w-[440px] rounded-xl border border-line-strong bg-panel px-6 pb-5 pt-6 shadow-pop">
        <LockScene t={t} />
        <div className="mt-4 text-center">
          <div className="truncate text-sm font-semibold text-fg">{name ? `Slicing ${name}` : "Slicing…"}</div>
          <div className="mt-1 text-xs text-muted">Locking up to Lake Superior · the part is sliced when the laker is through</div>
        </div>
      </div>
    </div>
  );
}
