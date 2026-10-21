import type { ReactNode } from "react";

export function PanelEmpty({ icon, title, body, action }: { icon: ReactNode; title: string; body?: ReactNode; action?: ReactNode }) {
  return (
    <div className="flex h-full items-center justify-center p-6">
      <div className="max-w-md text-center">
        <div className="mx-auto mb-3 flex size-10 items-center justify-center rounded-lg border border-line bg-raised text-muted [&_svg]:size-5">
          {icon}
        </div>
        <div className="text-sm font-semibold text-fg">{title}</div>
        {body && <div className="mt-1 text-sm text-muted">{body}</div>}
        {action && <div className="mt-3">{action}</div>}
      </div>
    </div>
  );
}
