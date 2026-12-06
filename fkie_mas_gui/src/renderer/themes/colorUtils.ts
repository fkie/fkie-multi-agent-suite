const HEX_RE = /^#([0-9a-f]{6})(?:[0-9a-f]{2})?$/i;

/** Returns "#rrggbbaa". An existing alpha channel of the input is replaced. */
export function withAlpha(hex: string, alpha: number): string {
  const match = HEX_RE.exec(hex);
  if (!match) return hex;
  const a = Math.round(Math.min(1, Math.max(0, alpha)) * 255);
  return `#${match[1]}${a.toString(16).padStart(2, "0")}`;
}

/** Returns "rgba(r, g, b, a)". An existing alpha channel of the input is ignored. */
export function toRgba(hex: string, alpha: number): string {
  const match = HEX_RE.exec(hex);
  if (!match) return hex;
  const n = Number.parseInt(match[1], 16);
  return `rgba(${(n >> 16) & 255}, ${(n >> 8) & 255}, ${n & 255}, ${alpha})`;
}
