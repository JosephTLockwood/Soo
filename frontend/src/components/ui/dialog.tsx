import * as D from "@radix-ui/react-dialog";
import { X } from "lucide-react";
import type { ReactNode } from "react";
import { cn } from "@/lib/cn";

export const Dialog = D.Root;
export const DialogClose = D.Close;

export function DialogContent({
  title,
  description,
  icon,
  children,
  footer,
  className,
  onEscapeKeyDown,
}: {
  title: ReactNode;
  description?: ReactNode;
  icon?: ReactNode;
  children?: ReactNode;
  footer?: ReactNode;
  className?: string;
  onEscapeKeyDown?: (e: KeyboardEvent) => void;
}) {
  return (
    <D.Portal>
      <D.Overlay className="fixed inset-0 z-50 animate-fade-in bg-black/50" />
      <D.Content
        onEscapeKeyDown={onEscapeKeyDown}
        className={cn(
          "fixed left-1/2 top-1/2 z-50 flex max-h-[88vh] w-[520px] -translate-x-1/2 -translate-y-1/2 animate-zoom-in flex-col rounded-xl border border-line-strong bg-panel shadow-pop focus:outline-none",
          className,
        )}
      >
        <div className="flex items-start gap-3 border-b border-line px-5 pb-4 pt-4">
          {icon && <div className="mt-0.5 shrink-0">{icon}</div>}
          <div className="min-w-0 flex-1">
            <D.Title className="text-[15px] font-semibold leading-6 text-fg">{title}</D.Title>
            {description ? (
              <D.Description className="mt-0.5 text-sm text-muted">{description}</D.Description>
            ) : (
              <D.Description className="sr-only">{typeof title === "string" ? title : "Dialog"}</D.Description>
            )}
          </div>
          <D.Close
            className="-mr-1 -mt-0.5 rounded-md p-1.5 text-muted hover:bg-hover hover:text-fg"
            aria-label="Close"
          >
            <X className="size-4" />
          </D.Close>
        </div>
        <div className="min-h-0 flex-1 overflow-y-auto px-5 py-4 scrollbar-thin">{children}</div>
        {footer && <div className="flex items-center justify-end gap-2 border-t border-line bg-raised/50 px-5 py-3 rounded-b-xl">{footer}</div>}
      </D.Content>
    </D.Portal>
  );
}
