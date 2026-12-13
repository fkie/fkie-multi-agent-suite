import { blend } from "./colorUtils";
import { isRonStruct, isRonVariant, parseRon, RonParseError, RonStruct, RonValue } from "./parseRon";

/* ======================== Types =========================== */
// NOTE: "type" aliases (not interfaces) keep these assignable to JSONValue.

export const APP_THEME_VERSION = 1;
export const MAX_THEME_FILE_SIZE = 256 * 1024; // characters
export const NEUTRAL_COUNT = 11;
/** Exponent of the neutral scale. Values > 1 keep the first steps close to the background. */
const NEUTRAL_CURVE = 1.5;

/** Creates neutral_0 (background) ... neutral_10 (text) with a non-linear blend. */
export function buildNeutralScale(background: string, text: string): string[] {
  return Array.from({ length: NEUTRAL_COUNT }, (_, i) =>
    blend(background, text, (i / (NEUTRAL_COUNT - 1)) ** NEUTRAL_CURVE)
  );
}

/**
 * Returns the last segment of a path (supports "/" and "\").
 * If a suffix is given, it is stripped from the name.
 * Otherwise the last extension (".xxx") is stripped.
 */
export function basename(path: string, suffix?: string): string {
  if (typeof path !== "string") {
    console.warn(`basename: invalid input (${String(path)})`);
    return "";
  }

  // Remove trailing separators, then take everything after the last separator
  const trimmed = path.replace(/[\\/]+$/, "");
  const idx = Math.max(trimmed.lastIndexOf("/"), trimmed.lastIndexOf("\\"));
  const name = trimmed.slice(idx + 1);

  // Explicit suffix: strip it only if it is not the whole name
  if (suffix !== undefined) {
    return suffix && name !== suffix && name.endsWith(suffix) ? name.slice(0, -suffix.length) : name;
  }

  // No suffix: strip the last extension; a dot at position 0 (dotfile) is not an extension
  const dot = name.lastIndexOf(".");
  return dot > 0 ? name.slice(0, dot) : name;
}

export type ThemeMode = "dark" | "light";

export type AppThemeHues = {
  red: string;
  green: string;
  yellow: string;
  blue: string;
  orange: string;
  purple: string;
  pink: string;
};

export type AppThemeColors = {
  background: string;
  surface: string;
  surfaceAlt: string;
  text: string;
  accent: string;
  success: string;
  warning: string;
  error: string;
  windowHint: string;
  neutralTint: string;
  /** neutral_0 ... neutral_10 */
  neutral: string[];
  hues: AppThemeHues;
};

export type AppThemeRadii = { xs: number; s: number; m: number; l: number };
export type AppThemeSpacing = { xxxs: number; xxs: number; xs: number; s: number; m: number; l: number };

export type AppTheme = {
  /** Slug of the name, used as DB key. */
  id: string;
  name: string;
  mode: ThemeMode;
  builtin: boolean;
  version: number;
  colors: AppThemeColors;
  radii: AppThemeRadii;
  spacing: AppThemeSpacing;
};

export class ThemeValidationError extends Error {
  constructor(message: string) {
    super(message);
    this.name = "ThemeValidationError";
  }
}

/* ======================== Constants =========================== */

const MODE_BY_VARIANT = new Map<string, ThemeMode>([
  ["Dark", "dark"],
  ["HighContrastDark", "dark"],
  ["Light", "light"],
  ["HighContrastLight", "light"],
]);

const COLOR_KEYS = [
  "background",
  "surface",
  "surfaceAlt",
  "text",
  "accent",
  "success",
  "warning",
  "error",
  "windowHint",
  "neutralTint",
] as const;
const HUE_KEYS = ["red", "green", "yellow", "blue", "orange", "purple", "pink"] as const;
const RADIUS_KEYS = ["xs", "s", "m", "l"] as const;
const SPACING_KEYS = ["xxxs", "xxs", "xs", "s", "m", "l"] as const;

export const DEFAULT_RADII: Readonly<AppThemeRadii> = Object.freeze({ xs: 4, s: 5, m: 10, l: 16 });
export const DEFAULT_SPACING: Readonly<AppThemeSpacing> = Object.freeze({
  xxxs: 4,
  xxs: 8,
  xs: 12,
  s: 16,
  m: 24,
  l: 32,
});

const MAX_LENGTH_VALUE = 1000;
const MAX_NAME_LENGTH = 100;
const CHANNEL_EPSILON = 1e-4;
const HEX_COLOR_RE = /^#[0-9a-f]{6}(?:[0-9a-f]{2})?$/i;
const ID_RE = /^[a-z0-9]+(?:-[a-z0-9]+)*$/;

/* ======================== Helpers =========================== */

function reject(path: string, message: string): never {
  throw new ThemeValidationError(`${path}: ${message}`);
}

export function slugify(name: string): string {
  const slug = name
    .normalize("NFKD")
    .replace(/[\u0300-\u036f]/g, "")
    .toLowerCase()
    .replace(/[^a-z0-9]+/g, "-")
    .replace(/^-+|-+$/g, "");
  return slug || "theme";
}

/* ======================== COSMIC (RON) reading =========================== */

function toByte(value: RonValue | undefined, path: string): number {
  if (typeof value !== "number" || !Number.isFinite(value) || value < -CHANNEL_EPSILON || value > 1 + CHANNEL_EPSILON) {
    return reject(path, "expected a number between 0 and 1");
  }
  return Math.min(255, Math.max(0, Math.round(value * 255)));
}

function readColor(value: RonValue | undefined, path: string): string {
  if (!isRonStruct(value)) return reject(path, "expected a color struct (red, green, blue, alpha)");
  const r = toByte(value.red, `${path}.red`);
  const g = toByte(value.green, `${path}.green`);
  const b = toByte(value.blue, `${path}.blue`);
  const a = value.alpha === undefined ? 255 : toByte(value.alpha, `${path}.alpha`);
  const hex = (n: number): string => n.toString(16).padStart(2, "0");
  return `#${hex(r)}${hex(g)}${hex(b)}${a < 255 ? hex(a) : ""}`;
}

function requireColor(source: RonStruct, key: string, scope: string): string {
  return readColor(source[key], `${scope}.${key}`);
}

/** Reads an optional (Some/None) color. Returns undefined if absent or None. */
function optionalColor(source: RonStruct, key: string): string | undefined {
  const value = source[key];
  if (value === undefined || value === null) return undefined;
  return readColor(value, key);
}

function firstColor(source: RonStruct, keys: string[], fallback: string): string {
  for (const key of keys) {
    const value = source[key];
    if (value !== undefined && value !== null) return readColor(value, `palette.${key}`);
  }
  return fallback;
}

function optionalStruct(value: RonValue | undefined, path: string): RonStruct | undefined {
  if (value === undefined || value === null) return undefined;
  if (!isRonStruct(value)) return reject(path, "expected a struct");
  return value;
}

/** Reads a non-negative number. Tuples (e.g. corner radii) use their first element. */
function readLength(container: RonStruct | undefined, key: string, scope: string, fallback: number): number {
  const value = container?.[key];
  if (value === undefined || value === null) return fallback;
  const n = Array.isArray(value) ? value[0] : value;
  if (typeof n !== "number" || !Number.isFinite(n) || n < 0 || n > MAX_LENGTH_VALUE) {
    return reject(`${scope}.${key}`, "expected a non-negative number");
  }
  return n;
}

/* ======================== COSMIC -> AppTheme =========================== */

/** Returns a slug that is not part of the reserved ids (appends -2, -3, ...). */
function uniqueId(base: string, reserved: ReadonlySet<string>): string {
  if (!reserved.has(base)) return base;
  let i = 2;
  while (reserved.has(`${base}-${i}`)) i++;
  return `${base}-${i}`;
}

export function cosmicToAppTheme(fileName: string, root: RonValue, reservedIds: ReadonlySet<string>): AppTheme {
  if (!isRonStruct(root)) return reject("root", "expected a struct");

  const paletteValue = root.palette;
  if (!isRonVariant(paletteValue)) return reject("palette", "expected Dark(...) or Light(...)");
  const mode = MODE_BY_VARIANT.get(paletteValue.$variant);
  if (!mode) return reject("palette", `unsupported palette variant '${paletteValue.$variant}'`);
  const pal = paletteValue.$value;
  if (!isRonStruct(pal)) return reject("palette", "expected palette fields");

  const name = (
    typeof pal.name === "string" && !pal.name.startsWith("cosmic-") ? pal.name.trim() : basename(fileName)
  ).slice(0, MAX_NAME_LENGTH);
  if (!name) return reject("palette.name", "expected a non-empty string");

  const fileNeutral: string[] = [];
  for (let i = 0; i < NEUTRAL_COUNT; i++) fileNeutral.push(requireColor(pal, `neutral_${i}`, "palette"));

  const red = requireColor(pal, "red", "palette");
  const green = requireColor(pal, "green", "palette");
  const yellow = requireColor(pal, "yellow", "palette");
  const blue = requireColor(pal, "blue", "palette");
  const hues: AppThemeHues = {
    red,
    green,
    yellow,
    blue,
    orange: firstColor(pal, ["accent_orange", "ext_orange", "bright_orange"], yellow),
    purple: firstColor(pal, ["accent_purple", "ext_purple"], blue),
    pink: firstColor(pal, ["accent_pink", "ext_pink"], red),
  };

  const accent = optionalColor(root, "accent") ?? firstColor(pal, ["accent_blue"], blue);
  const light = mode === "light";
  const bgFromFile = optionalColor(root, "bg_color");
  const text = optionalColor(root, "text_tint") ?? fileNeutral[10];
  const background = bgFromFile ?? (light ? fileNeutral[0] : fileNeutral[2]);

  // A custom background does not match the pure gray neutrals -> derive the scale like built-in themes
  const neutral = bgFromFile ? buildNeutralScale(background, text) : fileNeutral;
  // Dark fallbacks use the file neutrals, light fallbacks are blended from background/text
  const surface =
    optionalColor(root, "primary_container_bg") ?? (light ? blend(background, text, 0.04) : fileNeutral[3]);
  const surfaceAlt =
    optionalColor(root, "secondary_container_bg") ?? (light ? blend(background, text, 0.08) : fileNeutral[4]);

  const colors: AppThemeColors = {
    background,
    surface,
    surfaceAlt,
    text,
    accent,
    success: optionalColor(root, "success") ?? green,
    warning: optionalColor(root, "warning") ?? yellow,
    error: optionalColor(root, "destructive") ?? red,
    windowHint: optionalColor(root, "window_hint") ?? accent,
    neutralTint: optionalColor(root, "neutral_tint") ?? neutral[7],
    neutral,
    hues,
  };

  const corner = optionalStruct(root.corner_radii, "corner_radii");
  const spacing = optionalStruct(root.spacing, "spacing");

  return {
    id: uniqueId(slugify(name), reservedIds),
    name,
    mode,
    builtin: false,
    version: APP_THEME_VERSION,
    colors,
    radii: {
      xs: readLength(corner, "radius_xs", "corner_radii", DEFAULT_RADII.xs),
      s: readLength(corner, "radius_s", "corner_radii", DEFAULT_RADII.s),
      m: readLength(corner, "radius_m", "corner_radii", DEFAULT_RADII.m),
      l: readLength(corner, "radius_l", "corner_radii", DEFAULT_RADII.l),
    },
    spacing: {
      xxxs: readLength(spacing, "space_xxxs", "spacing", DEFAULT_SPACING.xxxs),
      xxs: readLength(spacing, "space_xxs", "spacing", DEFAULT_SPACING.xxs),
      xs: readLength(spacing, "space_xs", "spacing", DEFAULT_SPACING.xs),
      s: readLength(spacing, "space_s", "spacing", DEFAULT_SPACING.s),
      m: readLength(spacing, "space_m", "spacing", DEFAULT_SPACING.m),
      l: readLength(spacing, "space_l", "spacing", DEFAULT_SPACING.l),
    },
  };
}

/**
 * Parse the text of a COSMIC theme file (.ron) into an AppTheme.
 * @throws ThemeValidationError if the file is invalid (theme must be rejected).
 */
export function parseCosmicTheme(fileName: string, text: string, reservedIds: ReadonlySet<string>): AppTheme {
  if (text.length > MAX_THEME_FILE_SIZE) {
    throw new ThemeValidationError(`file: too large (max ${MAX_THEME_FILE_SIZE} characters)`);
  }
  let root: RonValue;
  try {
    root = parseRon(text);
  } catch (error) {
    if (error instanceof RonParseError) throw new ThemeValidationError(`Invalid RON: ${error.message}`);
    throw error;
  }
  return cosmicToAppTheme(fileName, root, reservedIds);
}

/* ======================== Validation of stored / imported JSON =========================== */

function asRecord(value: unknown, path: string): Record<string, unknown> {
  if (typeof value !== "object" || value === null || Array.isArray(value)) return reject(path, "expected an object");
  return value as Record<string, unknown>;
}

function asHex(value: unknown, path: string): string {
  if (typeof value !== "string" || !HEX_COLOR_RE.test(value)) {
    return reject(path, "expected a hex color (#rrggbb or #rrggbbaa)");
  }
  return value.toLowerCase();
}

function asLength(value: unknown, path: string): number {
  if (typeof value !== "number" || !Number.isFinite(value) || value < 0 || value > MAX_LENGTH_VALUE) {
    return reject(path, "expected a non-negative number");
  }
  return value;
}

function pick<K extends string, V>(
  source: Record<string, unknown>,
  keys: readonly K[],
  path: string,
  read: (value: unknown, path: string) => V
): Record<K, V> {
  const out = {} as Record<K, V>;
  for (const key of keys) out[key] = read(source[key], `${path}.${key}`);
  return out;
}

/**
 * Validate an unknown value (DB record, JSON import) and return a sanitized AppTheme.
 * Unknown fields are dropped.
 * @throws ThemeValidationError
 */
export function validateAppTheme(raw: unknown, builtinIds: ReadonlySet<string>): AppTheme {
  const t = asRecord(raw, "theme");
  if (t.version !== APP_THEME_VERSION) return reject("theme.version", `expected ${APP_THEME_VERSION}`);
  if (t.mode !== "dark" && t.mode !== "light") return reject("theme.mode", "expected 'dark' or 'light'");
  if (typeof t.id !== "string" || !ID_RE.test(t.id)) return reject("theme.id", "expected a slug");
  // Trim first, then check the length (the trimmed value is stored)
  const name = typeof t.name === "string" ? t.name.trim() : "";
  if (!name || name.length > MAX_NAME_LENGTH) return reject("theme.name", "expected a non-empty string");

  const c = asRecord(t.colors, "colors");
  if (!Array.isArray(c.neutral) || c.neutral.length !== NEUTRAL_COUNT) {
    return reject("colors.neutral", `expected ${NEUTRAL_COUNT} colors`);
  }

  return {
    id: t.id,
    name,
    mode: t.mode,
    // Only ids known to the application may be flagged as built-in
    builtin: t.builtin === true && builtinIds.has(t.id),
    version: APP_THEME_VERSION,
    colors: {
      ...pick(c, COLOR_KEYS, "colors", asHex),
      neutral: c.neutral.map((v, i) => asHex(v, `colors.neutral[${i}]`)),
      hues: pick(asRecord(c.hues, "colors.hues"), HUE_KEYS, "colors.hues", asHex),
    },
    radii: pick(asRecord(t.radii, "radii"), RADIUS_KEYS, "radii", asLength),
    spacing: pick(asRecord(t.spacing, "spacing"), SPACING_KEYS, "spacing", asLength),
  };
}
