"use client";

import { useEffect, useRef, useState } from "react";
import { ChevronDown } from "lucide-react";

export interface HoverPickerOption {
  value: string;
  label: string;
}

/** Render a small picker that reports the option under the pointer before it is chosen. */
export function HoverPicker({ label, value, options, placeholder, disabled, onChange, onHover }: { label: string; value: string; options: HoverPickerOption[]; placeholder: string; disabled?: boolean; onChange: (value: string) => void; onHover: (value: string | null) => void }) {
  const [open, setOpen] = useState(false);
  const picker = useRef<HTMLDivElement>(null);
  const selected = options.find((option) => option.value === value);
  const close = () => { setOpen(false); onHover(null); };
  useEffect(() => {
    const closeOutsidePicker = (event: PointerEvent) => { if (picker.current && !picker.current.contains(event.target as Node)) close(); };
    if (open) window.addEventListener("pointerdown", closeOutsidePicker);
    return () => window.removeEventListener("pointerdown", closeOutsidePicker);
  }, [open, onHover]);
  return <div className="field-stack hover-picker" ref={picker}><span>{label}</span><button type="button" className="picker-trigger" disabled={disabled} aria-expanded={open} onClick={() => setOpen((current) => !current)} onKeyDown={(event) => { if (event.key === "Escape") close(); }}><span>{selected?.label ?? placeholder}</span><ChevronDown size={14} /></button>{open && <div className="picker-options" role="listbox" onMouseLeave={() => onHover(null)}>{options.length ? options.map((option) => <button type="button" role="option" aria-selected={option.value === value} key={option.value} onMouseEnter={() => onHover(option.value)} onFocus={() => onHover(option.value)} onClick={() => { onChange(option.value); close(); }}>{option.label}</button>) : <small>No available options</small>}</div>}</div>;
}
