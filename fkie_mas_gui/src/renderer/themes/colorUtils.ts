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

/**
 * Blends an overlay color with the given alpha on top of an opaque base color.
 * Returns an opaque "#rrggbb" string. Falls back to the base color on invalid input.
 */
export function blend(baseHex: string, overlayHex: string, alpha: number): string {
  const base = HEX_RE.exec(baseHex);
  const overlay = HEX_RE.exec(overlayHex);

  if (!base || !overlay || !Number.isFinite(alpha)) {
    console.warn(`blend: invalid input (base=${baseHex}, overlay=${overlayHex}, alpha=${alpha})`);
    return baseHex;
  }

  // Clamp alpha to [0, 1]
  const a = Math.min(1, Math.max(0, alpha));
  const b = Number.parseInt(base[1], 16);
  const o = Number.parseInt(overlay[1], 16);

  // Mix a single channel selected by bit shift
  const mix = (shift: number): string => {
    const value = Math.round(((o >> shift) & 255) * a + ((b >> shift) & 255) * (1 - a));
    return value.toString(16).padStart(2, "0");
  };

  return `#${mix(16)}${mix(8)}${mix(0)}`;
}
