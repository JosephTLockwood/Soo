import { useVirtualizer } from "@tanstack/react-virtual";
import { forwardRef, useImperativeHandle, useRef, type ReactNode } from "react";
import { cn } from "@/lib/cn";

export const ROW_H = 20;

export interface CodeViewHandle {
  scrollToLine: (line: number) => void;
}

/**
 * Virtualised monospace source view. Rows are 1-based line numbers; only visible rows render,
 * so 100k-line files stay smooth.
 */
export const CodeView = forwardRef<
  CodeViewHandle,
  {
    lineCount: number;
    renderLine: (line: number) => ReactNode;
    gutter?: (line: number) => ReactNode;
    rowClass?: (line: number) => string | undefined;
    onLineClick?: (line: number) => void;
    gutterWidth?: number;
    ariaLabel: string;
  }
>(function CodeView({ lineCount, renderLine, gutter, rowClass, onLineClick, gutterWidth = 64, ariaLabel }, ref) {
  const parent = useRef<HTMLDivElement>(null);
  const v = useVirtualizer({
    count: lineCount,
    getScrollElement: () => parent.current,
    estimateSize: () => ROW_H,
    overscan: 24,
  });
  useImperativeHandle(ref, () => ({
    scrollToLine: (line: number) => {
      if (line >= 1 && line <= lineCount) v.scrollToIndex(line - 1, { align: "center" });
    },
  }));
  return (
    <div
      ref={parent}
      role="list"
      aria-label={ariaLabel}
      className="relative h-full overflow-auto bg-sunken font-mono text-[12px] leading-5 scrollbar-thin"
    >
      <div style={{ height: v.getTotalSize(), minWidth: "100%" }} className="relative w-max">
        {v.getVirtualItems().map((item) => {
          const line = item.index + 1;
          return (
            <div
              key={item.key}
              role="listitem"
              onClick={onLineClick ? () => onLineClick(line) : undefined}
              className={cn(
                "absolute left-0 flex w-full min-w-max items-stretch whitespace-pre",
                onLineClick && "cursor-pointer",
                rowClass?.(line) ?? "row",
              )}
              style={{ top: item.start, height: ROW_H }}
            >
              <div
                className="sticky left-0 z-[1] flex shrink-0 items-center justify-end gap-1 border-r border-line bg-inherit pr-2 text-faint"
                style={{ width: gutterWidth }}
              >
                {gutter?.(line)}
                <span className="tnum">{line}</span>
              </div>
              <div className="flex items-center pl-3 pr-6">{renderLine(line)}</div>
            </div>
          );
        })}
      </div>
    </div>
  );
});
