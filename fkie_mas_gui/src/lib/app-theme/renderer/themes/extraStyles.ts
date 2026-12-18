import type { CSSObject, Theme } from "@mui/material/styles";

/** Builds global CSS rules (selector -> style) from the final MUI theme. */
export type ThemeStyleBuilder = (theme: Theme) => Record<string, CSSObject>;

const builders = new Map<string, ThemeStyleBuilder>();

/** Registers styles of the host application. The key makes the call idempotent (HMR, several windows). */
export function registerThemeStyles(key: string, builder: ThemeStyleBuilder): void {
  builders.set(key, builder);
}

/** Merged styles of all registered builders. */
export function buildRegisteredStyles(theme: Theme): Record<string, CSSObject> {
  const result: Record<string, CSSObject> = {};
  for (const builder of builders.values()) Object.assign(result, builder(theme));
  return result;
}
