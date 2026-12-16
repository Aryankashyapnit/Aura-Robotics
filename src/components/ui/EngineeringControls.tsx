import type { ReactNode } from 'react';

export function SectionHeader({
  title,
  right,
}: {
  title: string;
  right?: ReactNode;
}) {
  return (
    <div className="flex items-center justify-between border-b border-[#292F36] pb-1.5 mb-2">
      <span className="font-mono text-[10px] font-semibold tracking-[0.08em] uppercase text-[#929BA5]">
        {title}
      </span>
      {right}
    </div>
  );
}

export function StatRow({
  label,
  value,
  accent,
}: {
  label: string;
  value: string;
  accent?: 'green' | 'amber' | 'red' | 'default';
}) {
  const color =
    accent === 'green'
      ? 'text-[#76E34D]'
      : accent === 'amber'
        ? 'text-[#F5B942]'
        : accent === 'red'
          ? 'text-[#EF5350]'
          : 'text-[#F2F4F5]';
  return (
    <div className="flex items-center justify-between py-0.5 text-[11px]">
      <span className="text-[#929BA5]">{label}</span>
      <span className={`font-mono ${color}`}>{value}</span>
    </div>
  );
}

export function ActionButton({
  children,
  onClick,
  variant = 'secondary',
  disabled = false,
  className = '',
  title,
  type = 'button',
  'data-testid': testId,
}: {
  children: ReactNode;
  onClick?: () => void;
  variant?: 'primary' | 'secondary' | 'danger' | 'ghost';
  disabled?: boolean;
  className?: string;
  title?: string;
  type?: 'button' | 'submit';
  'data-testid'?: string;
}) {
  const styles = {
    primary:
      'bg-[#76E34D] text-[#090B0D] font-semibold hover:bg-[#87EA61] border border-[#76E34D]',
    secondary:
      'bg-[#171B20] text-[#F2F4F5] hover:bg-[#20262D] border border-[#292F36]',
    danger:
      'bg-[#EF5350]/15 text-[#EF5350] hover:bg-[#EF5350]/25 border border-[#EF5350]/60',
    ghost:
      'bg-transparent text-[#929BA5] hover:text-[#F2F4F5] hover:bg-[#171B20] border border-transparent',
  }[variant];

  return (
    <button
      type={type}
      onClick={onClick}
      disabled={disabled}
      title={title}
      data-testid={testId}
      className={`inline-flex items-center justify-center gap-1.5 rounded px-2.5 py-1 text-[11px] transition-colors disabled:opacity-45 disabled:cursor-not-allowed ${styles} ${className}`}
    >
      {children}
    </button>
  );
}

export function CompactSlider({
  label,
  value,
  min,
  max,
  step = 0.01,
  unit = '',
  onChange,
  precision = 2,
  ariaLabel,
  testId,
}: {
  label: string;
  value: number;
  min: number;
  max: number;
  step?: number;
  unit?: string;
  onChange: (val: number) => void;
  precision?: number;
  ariaLabel?: string;
  testId?: string;
}) {
  return (
    <div className="space-y-1">
      <div className="flex items-center justify-between gap-2 text-[11px]">
        <span className="truncate text-[#929BA5]">{label}</span>
        <div className="flex items-center gap-1">
          <input
            type="number"
            aria-label={ariaLabel ?? `${label} numeric input`}
            data-testid={testId ? `${testId}-number` : undefined}
            value={Number(value.toFixed(precision))}
            min={min}
            max={max}
            step={step}
            onChange={(e) => {
              const parsed = Number.parseFloat(e.target.value);
              if (!Number.isNaN(parsed)) {
                onChange(Math.max(min, Math.min(max, parsed)));
              }
            }}
            className="no-spinners w-[68px] rounded border border-[#292F36] bg-[#090B0D] px-1.5 py-0.5 text-right font-mono text-[11px] text-[#F2F4F5]"
          />
          {unit && <span className="font-mono text-[10px] text-[#929BA5]">{unit}</span>}
        </div>
      </div>
      <input
        type="range"
        aria-label={ariaLabel ?? label}
        data-testid={testId}
        min={min}
        max={max}
        step={step}
        value={value}
        onChange={(e) => onChange(Number.parseFloat(e.target.value))}
        className="aura-slider w-full"
      />
    </div>
  );
}
