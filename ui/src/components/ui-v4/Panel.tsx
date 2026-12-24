import type { ReactNode } from 'react';

interface PanelProps {
  title?: ReactNode;
  subtitle?: ReactNode;
  actions?: ReactNode;
  className?: string;
  bodyClassName?: string;
  children: ReactNode;
}

export function Panel({ title, subtitle, actions, className = '', bodyClassName = 'p-4', children }: PanelProps) {
  return (
    <section className={`v4-panel flex flex-col overflow-hidden ${className}`}>
      {title || actions ? (
        <header className="shrink-0 px-4 py-3 border-b border-v4-border/80 bg-v4-surface-2/[0.85] flex items-start justify-between gap-3">
          <div>
            {title ? (
              <h3 className="text-sm font-semibold tracking-wide text-[color:var(--v4-text-1)]">{title}</h3>
            ) : null}
            {subtitle ? (
              <p className="text-xs mt-0.5 text-[color:var(--v4-text-3)]">{subtitle}</p>
            ) : null}
          </div>
          {actions ? <div className="shrink-0">{actions}</div> : null}
        </header>
      ) : null}
      <div className={bodyClassName}>{children}</div>
    </section>
  );
}
