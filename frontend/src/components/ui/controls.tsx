import * as Sw from "@radix-ui/react-switch";
import * as Sl from "@radix-ui/react-slider";
import * as TG from "@radix-ui/react-toggle-group";
import * as Sel from "@radix-ui/react-select";
import { Check, ChevronDown } from "lucide-react";
import { forwardRef, type InputHTMLAttributes, type ReactNode, type TextareaHTMLAttributes } from "react";
import { cn } from "@/lib/cn";
import { Tooltip } from "./tooltip";

export const Input = forwardRef<HTMLInputElement, InputHTMLAttributes<HTMLInputElement> & { invalid?: boolean }>(
  function Input({ className, invalid, ...props }, ref) {
    return (
      <input
        ref={ref}
        aria-invalid={invalid || undefined}
        className={cn(
          "h-8 w-full min-w-0 rounded-md border border-line-strong bg-sunken px-2.5 text-sm text-fg placeholder:text-faint",
          "transition-colors hover:border-faint focus:border-focus focus:outline-none focus:ring-2 focus:ring-focus/25",
          "disabled:cursor-not-allowed disabled:opacity-60 read-only:bg-transparent read-only:hover:border-line-strong",
          invalid && "border-bad/80 focus:border-bad focus:ring-bad/25",
          className,
        )}
        {...props}
      />
    );
  },
);

export const Textarea = forwardRef<HTMLTextAreaElement, TextareaHTMLAttributes<HTMLTextAreaElement>>(function Textarea(
  { className, ...props },
  ref,
) {
  return (
    <textarea
      ref={ref}
      className={cn(
        "w-full resize-none rounded-md border border-line-strong bg-sunken px-2.5 py-1.5 text-sm text-fg placeholder:text-faint",
        "hover:border-faint focus:border-focus focus:outline-none focus:ring-2 focus:ring-focus/25 read-only:bg-transparent",
        className,
      )}
      {...props}
    />
  );
});

export function Switch({
  checked,
  onCheckedChange,
  label,
  id,
  disabled,
}: {
  checked: boolean;
  onCheckedChange: (v: boolean) => void;
  label?: ReactNode;
  id?: string;
  disabled?: boolean;
}) {
  return (
    <label className={cn("inline-flex cursor-pointer select-none items-center gap-2 text-sm", disabled && "opacity-50")}>
      <Sw.Root
        id={id}
        checked={checked}
        disabled={disabled}
        onCheckedChange={onCheckedChange}
        className="relative h-[18px] w-8 shrink-0 rounded-full border border-line-strong bg-sunken transition-colors data-[state=checked]:border-accent data-[state=checked]:bg-accent"
      >
        <Sw.Thumb className="block size-3 translate-x-[2px] rounded-full bg-muted shadow transition-transform data-[state=checked]:translate-x-[15px] data-[state=checked]:bg-accent-fg" />
      </Sw.Root>
      {label && <span className="text-fg">{label}</span>}
    </label>
  );
}

export function Slider({
  value,
  min,
  max,
  step = 1,
  onValueChange,
  className,
  label,
}: {
  value: number;
  min: number;
  max: number;
  step?: number;
  onValueChange: (v: number) => void;
  className?: string;
  label: string;
}) {
  return (
    <Sl.Root
      value={[value]}
      min={min}
      max={max}
      step={step}
      onValueChange={(v) => onValueChange(v[0])}
      className={cn("relative flex h-5 touch-none select-none items-center", className)}
      aria-label={label}
    >
      <Sl.Track className="relative h-1 grow overflow-hidden rounded-full bg-line-strong">
        <Sl.Range className="absolute h-full bg-muted" />
      </Sl.Track>
      <Sl.Thumb
        aria-label={label}
        className="block size-3.5 rounded-full border-2 border-fg bg-panel focus:outline-none focus-visible:ring-2 focus-visible:ring-focus"
      />
    </Sl.Root>
  );
}

export interface SegOption<T extends string> {
  value: T;
  label: ReactNode;
  tooltip?: string;
  className?: string;
}

/** Single-choice segmented control (Radix toggle group). */
export function Segmented<T extends string>({
  value,
  onChange,
  options,
  size = "md",
  className,
  ariaLabel,
}: {
  value: T;
  onChange: (v: T) => void;
  options: SegOption<T>[];
  size?: "sm" | "md";
  className?: string;
  ariaLabel: string;
}) {
  return (
    <TG.Root
      type="single"
      value={value}
      aria-label={ariaLabel}
      onValueChange={(v) => v && onChange(v as T)}
      className={cn("inline-flex rounded-md border border-line-strong bg-sunken p-0.5", className)}
    >
      {options.map((o) => {
        const item = (
          <TG.Item
            key={o.value}
            value={o.value}
            className={cn(
              "inline-flex flex-1 items-center justify-center gap-1.5 rounded-[4px] font-medium text-muted transition-colors hover:text-fg [&_svg]:size-3.5",
              size === "sm" ? "h-6 px-2 text-xs" : "h-7 px-2.5 text-sm",
              "data-[state=on]:bg-raised data-[state=on]:text-fg data-[state=on]:shadow-[0_0_0_1px_rgb(var(--line-strong))]",
              o.className,
            )}
          >
            {o.label}
          </TG.Item>
        );
        // The tooltip trigger sets its own data-state, so it wraps the item instead of merging into it.
        return o.tooltip ? (
          <Tooltip key={o.value} content={o.tooltip}>
            <span className="flex flex-1">{item}</span>
          </Tooltip>
        ) : (
          item
        );
      })}
    </TG.Root>
  );
}

export function Select<T extends string>({
  value,
  onChange,
  options,
  className,
  ariaLabel,
  disabled,
  mono,
}: {
  value: T;
  onChange: (v: T) => void;
  options: { value: T; label: ReactNode; hint?: string }[];
  className?: string;
  ariaLabel: string;
  disabled?: boolean;
  mono?: boolean;
}) {
  return (
    <Sel.Root value={value} onValueChange={(v) => onChange(v as T)} disabled={disabled}>
      <Sel.Trigger
        aria-label={ariaLabel}
        className={cn(
          "inline-flex h-8 w-full items-center justify-between gap-2 rounded-md border border-line-strong bg-sunken px-2.5 text-sm text-fg hover:border-faint focus:border-focus focus:outline-none focus:ring-2 focus:ring-focus/25 disabled:opacity-60",
          mono && "font-mono",
          className,
        )}
      >
        <Sel.Value />
        <Sel.Icon>
          <ChevronDown className="size-3.5 text-muted" />
        </Sel.Icon>
      </Sel.Trigger>
      <Sel.Portal>
        <Sel.Content
          position="popper"
          sideOffset={4}
          className="z-[70] min-w-[var(--radix-select-trigger-width)] animate-fade-in overflow-hidden rounded-md border border-line-strong bg-raised p-1 shadow-pop"
        >
          <Sel.Viewport>
            {options.map((o) => (
              <Sel.Item
                key={o.value}
                value={o.value}
                className={cn(
                  "relative flex cursor-default select-none items-center gap-2 rounded px-2 py-1.5 pl-7 text-sm text-fg outline-none data-[highlighted]:bg-hover",
                  mono && "font-mono",
                )}
              >
                <Sel.ItemIndicator className="absolute left-2">
                  <Check className="size-3.5 text-fg" />
                </Sel.ItemIndicator>
                <Sel.ItemText>{o.label}</Sel.ItemText>
                {o.hint && <span className="ml-auto pl-3 font-sans text-xs text-muted">{o.hint}</span>}
              </Sel.Item>
            ))}
          </Sel.Viewport>
        </Sel.Content>
      </Sel.Portal>
    </Sel.Root>
  );
}

export function Field({
  label,
  unit,
  hint,
  error,
  children,
  className,
  htmlFor,
}: {
  label: ReactNode;
  unit?: string;
  hint?: ReactNode;
  error?: string | null;
  children: ReactNode;
  className?: string;
  htmlFor?: string;
}) {
  return (
    <div className={cn("min-w-0", className)}>
      <label htmlFor={htmlFor} className="mb-1 flex items-baseline justify-between gap-2 text-xs text-muted">
        <span className="truncate font-medium">{label}</span>
        {unit && <span className="font-mono text-2xs text-faint">{unit}</span>}
      </label>
      {children}
      {error ? (
        <p className="mt-1 text-2xs text-bad">{error}</p>
      ) : hint ? (
        <p className="mt-1 font-mono text-2xs text-faint tnum">{hint}</p>
      ) : null}
    </div>
  );
}
