import { forwardRef, type ButtonHTMLAttributes, type ReactNode } from "react";
import { cva, type VariantProps } from "class-variance-authority";
import { cn } from "@/lib/cn";
import { Tooltip } from "./tooltip";

const buttonVariants = cva(
  "inline-flex select-none items-center justify-center gap-1.5 whitespace-nowrap rounded-md font-medium transition-colors disabled:pointer-events-none disabled:opacity-45 [&_svg]:shrink-0",
  {
    variants: {
      variant: {
        primary: "bg-accent font-semibold text-accent-fg hover:bg-accent/90",
        secondary: "border border-line-strong bg-raised text-fg hover:bg-hover",
        ghost: "text-muted hover:bg-hover hover:text-fg",
        danger: "bg-bad text-white hover:bg-bad/90",
        outline: "border border-line text-fg hover:bg-hover",
      },
      size: {
        sm: "h-7 px-2.5 text-xs [&_svg]:size-3.5",
        md: "h-8 px-3 text-sm [&_svg]:size-4",
        lg: "h-9 px-4 text-sm [&_svg]:size-4",
        icon: "size-8 [&_svg]:size-4",
        "icon-sm": "size-7 [&_svg]:size-3.5",
      },
    },
    defaultVariants: { variant: "secondary", size: "md" },
  },
);

export interface ButtonProps extends ButtonHTMLAttributes<HTMLButtonElement>, VariantProps<typeof buttonVariants> {}

export const Button = forwardRef<HTMLButtonElement, ButtonProps>(function Button(
  { className, variant, size, type = "button", ...props },
  ref,
) {
  return <button ref={ref} type={type} className={cn(buttonVariants({ variant, size }), className)} {...props} />;
});

/** Icon-only button; the label is both the tooltip and the accessible name. */
export const IconButton = forwardRef<
  HTMLButtonElement,
  ButtonProps & { label: string; shortcut?: string; children: ReactNode; side?: "top" | "bottom" | "left" | "right" }
>(function IconButton({ label, shortcut, side = "bottom", variant = "ghost", size = "icon", ...props }, ref) {
  return (
    <Tooltip content={label} shortcut={shortcut} side={side}>
      <Button ref={ref} aria-label={label} variant={variant} size={size} {...props} />
    </Tooltip>
  );
});
