import { Theme } from "@mui/material";
import { GroupLifecycleStatus } from "@/renderer/models";
import { DiagnosticLevel } from "@/renderer/models/Diagnostics";
import { InfoStateLevel } from "@/types";

export function getStatusColor(theme: Theme, level: string): string {
  switch (level) {
    case "success":
    case "warning":
    case "error":
    case "info":
      return theme.palette[level].main;

    case "warn":
      return theme.palette.warning.main;

    default:
      return theme.palette.neutral[7]; // debug
  }
}

export function getStatusColors(theme: Theme) {
  return {
    success: theme.palette.success.main,
    warning: theme.palette.warning.main,
    error: theme.palette.error.main,
    info: theme.palette.info.main,
    neutral: theme.palette.neutral[6],
    debug: theme.palette.neutral[7],
  };
}

export function getLevelColors(theme: Theme) {
  const colors = getStatusColors(theme);

  return Object.fromEntries(Object.entries(colors).map(([key, color]) => [key, { color }]));
}

export function getLevelColorsWbg(theme: Theme) {
  const colors = getStatusColors(theme);

  return Object.fromEntries(
    Object.entries(colors).map(([key, color]) => [
      key,
      {
        backgroundColor: color,
        color: theme.palette.getContrastText(color),
      },
    ])
  );
}

function getDiagnosticLevelColor(theme: Theme, level: DiagnosticLevel | InfoStateLevel): string {
  switch (level) {
    case DiagnosticLevel.OK:
    case InfoStateLevel.SUCCESS:
      return theme.palette.success.main;

    case DiagnosticLevel.WARN:
    case InfoStateLevel.WARN:
      return theme.palette.warning.main;

    case DiagnosticLevel.ERROR:
    case InfoStateLevel.ERROR:
      return theme.palette.error.main;

    case DiagnosticLevel.STALE:
    case InfoStateLevel.INFO:
      return theme.palette.info.main;

    default:
      return theme.palette.warning.main;
  }
}

export function getDiagnosticColor(lvl: DiagnosticLevel, theme: Theme): string {
  return getDiagnosticLevelColor(theme, lvl);
}

export function getInfoStateColor(lvl: InfoStateLevel, theme: Theme): string {
  return getDiagnosticLevelColor(theme, lvl);
}

export function getDiagnosticStyle(lvl: DiagnosticLevel, theme: Theme) {
  const color = getDiagnosticColor(lvl, theme);

  return {
    backgroundColor: color,
    color: theme.palette.getContrastText(color),
  };
}

export function getColorFromLifecycle(state: string | number, theme: Theme): string {
  switch (state) {
    case "unconfigured":
    case GroupLifecycleStatus.NOT_CONFIGURED:
      return theme.palette.info.main;

    case "inactive":
    case GroupLifecycleStatus.INACTIVE:
      return theme.palette.text.primary;

    case "active":
    case GroupLifecycleStatus.ACTIVE:
      return theme.palette.success.main;

    case "finalized":
    case GroupLifecycleStatus.FINALIZED:
      return theme.palette.text.disabled;

    default:
      return theme.palette.warning.main;
  }
}

export const HostColors = [
  "#191f45",
  "#1f4788",
  "#5a4f74",
  "#317589",
  "#4d8fac",
  "#86aba5",
  "#a5ba93",
  "#749f8d",
  "#6b9362",
  "#407a52",
  "#006442",
  "#203838",
  "#52593b",
  "#5b8930",
  "#7a942e",
  "#bda928",
  "#ceb579",
  "#e8dfae",
  "#fce655",
  "#ffb61e",
  "#e08a1e",
  "#bb8141",
  "#785e49",
  "#4c3d30",
  "#824b35",
  "#ca6924",
  "#ff8936",
  "#ffa565",
  "#ff7952",
  "#ed4236",
  "#b14a30",
  "#672422",
  "#913228",
  "#c3272b",
  "#f8674f",
  "#fa7b62",
  "#ffb3a7",
  "#f47983",
  "#f2666c",
  "#db5a6b",
  "#c93756",
  "#763568",
  "#755d5b",
  "#8d608c",
  "#bb7796",
];

export function colorFromHostname(hostname: string): string {
  if (!hostname) return HostColors[0];

  // FNV-1a Hash
  let hash = 0x811c9dc5; // 2166136261
  for (let i = 0; i < hostname.length; i++) {
    hash ^= hostname.charCodeAt(i);
    hash = Math.imul(hash, 0x01000193); // 16777619
  }

  const index = Math.abs(hash) % HostColors.length;
  return HostColors[index];
}

export const TagColors = [
  // 'red', // Reserve for errors
  "cool-gray",
  "grey",
  "green",
  "teal",
  "outline",
  "cyan",
  "high-contrast",
  "magenta",
  "purple",
];

export function getTagColor(text: string): string {
  // generate hashCode from text
  let hash = 0;
  for (let i = 0; i < text.length; i++) {
    hash = (hash << 5) - hash + text.charCodeAt(i);
    hash |= 0; // Convert to 32bit integer
  }
  // determine a color (map 31 unsigned bits to color list)
  return TagColors[Math.floor(((hash >>> 0) / 0x100000000) * TagColors.length)];
}

export function averageColor(colors: string[], theme: Theme): string {
  let totalR = 0;
  let totalG = 0;
  let totalB = 0;
  let totalA = 0;
  let validCount = 0;

  for (const color of colors) {
    const rgbaMatch = color.match(/rgba?\s*\(\s*([0-9.]+)[,\s]+([0-9.]+)[,\s]+([0-9.]+)(?:[,\s/]+([0-9.]+))?\s*\)/);

    const hexMatch = color.match(/^#([0-9a-fA-F]{6})$/);

    if (rgbaMatch) {
      const [, r, g, b, a] = rgbaMatch;
      totalR += Number.parseFloat(r);
      totalG += Number.parseFloat(g);
      totalB += Number.parseFloat(b);
      totalA += a !== undefined ? Number.parseFloat(a) : 1;
      validCount++;
    } else if (hexMatch) {
      const hex = hexMatch[1];
      const r = Number.parseInt(hex.substring(0, 2), 16);
      const g = Number.parseInt(hex.substring(2, 4), 16);
      const b = Number.parseInt(hex.substring(4, 6), 16);
      totalR += r;
      totalG += g;
      totalB += b;
      totalA += 1; // default alpha for hex
      validCount++;
    } else {
      console.warn(`⚠️ Invalid color skipped: ${color}`);
    }
  }

  if (validCount === 0) {
    return theme.palette.success.main; // fallback (green)
  }

  const avgR = Math.round(totalR / validCount);
  const avgG = Math.round(totalG / validCount);
  const avgB = Math.round(totalB / validCount);
  const avgA = Number.parseFloat((totalA / validCount).toFixed(3));

  return `rgba(${avgR}, ${avgG}, ${avgB}, ${avgA})`;
}
