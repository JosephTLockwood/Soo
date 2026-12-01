import { SlidersHorizontal } from "lucide-react";
import { useEffect, useRef, useState, type ReactNode } from "react";
import type { ConfigView } from "@/api/types";
import { putSettings, useApp } from "@/store/app";
import { Button } from "@/components/ui/button";
import { Field, Input, Select, Switch } from "@/components/ui/controls";
import { SeverityIcon } from "@/components/ui/badges";
import { Dialog, DialogClose, DialogContent } from "@/components/ui/dialog";
import { parseNumber } from "@/components/config/schema";

function Toggle({ checked, onChange, label, children }: { checked: boolean; onChange: (v: boolean) => void; label: string; children: ReactNode }) {
  return (
    <div className="rounded-md border border-line bg-sunken px-3 py-2.5">
      <Switch checked={checked} onCheckedChange={onChange} label={<span className="text-sm">{label}</span>} />
      <p className="mt-1 pl-10 text-xs leading-snug text-faint">{children}</p>
    </div>
  );
}

function Group({ title, children }: { title: string; children: ReactNode }) {
  return (
    <section className="space-y-3">
      <h3 className="caps">{title}</h3>
      {children}
    </section>
  );
}

function SettingsForm({ config }: { config: ConfigView }) {
  const errors = useApp((s) => s.settingsErrors);
  const [tol, setTol] = useState(String(config.gcode.arc_chord_tolerance_mm));
  const [maxm, setMaxm] = useState(String(config.krl.max_motions_per_module));
  const timer = useRef<ReturnType<typeof setTimeout>>();
  const editing = useRef(false);

  useEffect(() => {
    if (editing.current) return;
    setTol(String(config.gcode.arc_chord_tolerance_mm));
    setMaxm(String(config.krl.max_motions_per_module));
  }, [config.gcode.arc_chord_tolerance_mm, config.krl.max_motions_per_module]);

  const debounced = (fn: () => Promise<void>) => {
    editing.current = true;
    clearTimeout(timer.current);
    timer.current = setTimeout(async () => {
      await fn();
      editing.current = false;
    }, 650);
  };
  const tolN = parseNumber(tol);
  const maxN = parseNumber(maxm);

  return (
    <div className="space-y-6">
      <Group title="Reading the G-code">
        <Toggle
          checked={config.gcode.assume_mm_if_no_units}
          onChange={(v) => void putSettings({ gcode: { assume_mm_if_no_units: v } })}
          label="Assume mm when the file has no G20/G21"
        >
          Off (recommended): a file without units is an error.
        </Toggle>
        <div className="grid grid-cols-2 gap-3">
          <Field label="Arc chord tolerance" unit="mm" htmlFor="set-tol" error={tolN === null ? "Not a number" : null}>
            <Input
              id="set-tol"
              value={tol}
              inputMode="decimal"
              className="text-right font-mono tnum"
              invalid={tolN === null}
              onChange={(e) => {
                setTol(e.target.value);
                const v = parseNumber(e.target.value);
                if (typeof v === "number") debounced(() => putSettings({ gcode: { arc_chord_tolerance_mm: v } }));
              }}
            />
          </Field>
          <Field label="Dwell P units" htmlFor="set-dwell">
            <Select
              ariaLabel="Dwell P units"
              value={config.gcode.dwell_p_units}
              onChange={(v) => void putSettings({ gcode: { dwell_p_units: v } })}
              options={[
                { value: "unknown", label: "unknown", hint: "G4 is an error" },
                { value: "s", label: "seconds" },
                { value: "ms", label: "milliseconds" },
              ]}
            />
          </Field>
        </div>
      </Group>
      <Group title="Writing the KRL">
        <Toggle
          checked={config.krl.bead_motion === "spline"}
          onChange={(v) => void putSettings({ krl: { bead_motion: v ? "spline" : "lin" } })}
          label="Write each bead as a spline block"
        >
          Off (default): exact-stop LINs. On: one SPLINE block of straight SLIN segments per bead, no stop at every point. The spline
          syntax is not yet confirmed on the controller.
        </Toggle>
        <Field label="Max motions per KRL module" htmlFor="set-max" error={maxN === null ? "Not a number" : null} hint="Larger programs are split into part modules">
          <Input
            id="set-max"
            value={maxm}
            inputMode="numeric"
            className="text-right font-mono tnum"
            invalid={maxN === null}
            onChange={(e) => {
              setMaxm(e.target.value);
              const v = parseNumber(e.target.value);
              if (typeof v === "number") debounced(() => putSettings({ krl: { max_motions_per_module: v } }));
            }}
          />
        </Field>
        <Toggle
          checked={config.krl.part_halt}
          onChange={(v) => void putSettings({ krl: { part_halt: v } })}
          label="Stop at the start of each part module"
        >
          On (default): a split program HALTs before every part, one Start press each. Off: the parts run on, and a part selected on its
          own starts moving from wherever the arm is.
        </Toggle>
      </Group>
      {errors.length > 0 && (
        <ul role="alert" className="space-y-1 rounded-md border border-bad/40 bg-bad/10 px-2.5 py-2">
          {errors.map((d, i) => (
            <li key={i} className="flex gap-2 text-xs text-fg">
              <SeverityIcon severity={d.severity} className="mt-px size-3" />
              {d.message}
            </li>
          ))}
        </ul>
      )}
    </div>
  );
}

/** The [gcode] and [krl] settings: how a file is read and how the KRL is written, not the cell. */
export function SettingsDialog({ open, onOpenChange }: { open: boolean; onOpenChange: (open: boolean) => void }) {
  const config = useApp((s) => s.session?.config);
  return (
    <Dialog open={open} onOpenChange={onOpenChange}>
      <DialogContent
        title="Conversion settings"
        description="How the G-code is read and the KRL is written. These are not cell values."
        icon={<SlidersHorizontal className="size-5 text-muted" />}
        footer={
          <>
            <span className="mr-auto text-xs text-faint">Changes apply now. Save the config to keep them in its .toml file.</span>
            <DialogClose asChild>
              <Button variant="primary">Done</Button>
            </DialogClose>
          </>
        }
      >
        {config && <SettingsForm config={config} />}
      </DialogContent>
    </Dialog>
  );
}
