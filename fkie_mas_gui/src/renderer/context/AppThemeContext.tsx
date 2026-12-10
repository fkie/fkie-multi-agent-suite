import React, { createContext, useCallback, useContext, useMemo } from "react";
import { useAppStateContext } from "@/renderer/hooks/useAppStateContext";
import { useSetting } from "@/renderer/hooks/useSetting";
import { BUILTIN_THEME_IDS, BUILTIN_THEMES, MAS_DARK_THEME, MAS_LIGHT_THEME } from "@/renderer/themes/builtinThemes";
import { AppTheme, ThemeValidationError, validateAppTheme } from "@/renderer/themes/cosmicTheme";
import { JSONValue } from "@/types";
import { usePrefersDark } from "../hooks/usePrefersDark";

/* ======================== Constants =========================== */

/** AppState namespace that stores the user themes (key = theme id). */
export const THEME_NAMESPACE = "themes";

/* ======================== Types =========================== */

export interface IAppThemeContext {
  /** Built-in themes first, then user themes sorted by name. */
  themes: AppTheme[];
  /** The effective theme (never undefined). */
  activeTheme: AppTheme;
  /** Stored selection. Empty string = automatic (prefers-color-scheme). */
  activeThemeId: string;
  setActiveThemeId: (id: string) => void;
  /**
   * Validate and store a user theme.
   * @throws ThemeValidationError if invalid or if the id collides with a built-in theme.
   */
  addTheme: (theme: AppTheme) => "added" | "replaced" | "unchanged";
  /** @throws ThemeValidationError for built-in themes. */
  removeTheme: (id: string) => void;
}

/* ======================== Helpers =========================== */

function parseUserThemes(entries: Record<string, JSONValue>): AppTheme[] {
  const result: AppTheme[] = [];
  for (const [key, raw] of Object.entries(entries)) {
    try {
      const theme = validateAppTheme(raw, BUILTIN_THEME_IDS);
      if (theme.id !== key) throw new ThemeValidationError(`theme.id: does not match key '${key}'`);
      // Built-in themes always win over stored ones
      if (BUILTIN_THEME_IDS.has(theme.id)) continue;
      result.push({ ...theme, builtin: false });
    } catch (error) {
      console.warn(`[AppThemeContext] Ignoring invalid theme '${key}':`, error);
    }
  }
  return result.sort((a, b) => a.name.localeCompare(b.name));
}

/* ======================== Provider =========================== */

export const AppThemeContext = createContext<IAppThemeContext | null>(null);

export function AppThemeProvider({ children }: { children: React.ReactNode }): React.ReactElement {
  const appState = useAppStateContext();
  const [activeThemeId, setActiveThemeId] = useSetting<string>("activeTheme");
  const prefersDark = usePrefersDark();

  // Serialize to get a stable memo key: unrelated AppState changes must not
  // create new theme objects (this would rebuild the MUI theme).
  const { getNamespace, set, remove } = appState;
  const rawJson = JSON.stringify(getNamespace(THEME_NAMESPACE) ?? {});

  const themes = useMemo<AppTheme[]>(
    () => [...BUILTIN_THEMES, ...parseUserThemes(JSON.parse(rawJson) as Record<string, JSONValue>)],
    [rawJson]
  );

  const activeTheme = useMemo<AppTheme>(() => {
    const selected = activeThemeId ? themes.find((t) => t.id === activeThemeId) : undefined;
    if (selected) return selected;
    // Automatic (or selected theme no longer exists)
    return prefersDark ? MAS_DARK_THEME : MAS_LIGHT_THEME;
  }, [themes, activeThemeId, prefersDark]);

  const addTheme = useCallback(
    (theme: AppTheme): "added" | "replaced" | "unchanged" => {
      const valid = validateAppTheme(theme, BUILTIN_THEME_IDS);
      if (BUILTIN_THEME_IDS.has(valid.id)) {
        throw new ThemeValidationError(`theme.id: '${valid.id}' is reserved for a built-in theme`);
      }
      const candidate: AppTheme = { ...valid, builtin: false };
      const existing = themes.find((t) => t.id === candidate.id);
      // both objects come from validateAppTheme(), so the key order is identical
      if (existing && JSON.stringify(existing) === JSON.stringify(candidate)) return "unchanged";
      set(THEME_NAMESPACE, candidate.id, candidate);
      return existing ? "replaced" : "added";
    },
    [themes, set]
  );

  const removeTheme = useCallback(
    (id: string): void => {
      if (BUILTIN_THEME_IDS.has(id)) throw new ThemeValidationError("Built-in themes cannot be removed");
      if (id === activeThemeId) setActiveThemeId("");
      remove(THEME_NAMESPACE, id);
    },
    [activeThemeId, setActiveThemeId, remove]
  );

  const ctx = useMemo<IAppThemeContext>(
    () => ({ themes, activeTheme, activeThemeId, setActiveThemeId, addTheme, removeTheme }),
    [themes, activeTheme, activeThemeId, setActiveThemeId, addTheme, removeTheme]
  );

  return <AppThemeContext.Provider value={ctx}>{children}</AppThemeContext.Provider>;
}

export default AppThemeProvider;

export function useAppThemeContext(): IAppThemeContext {
  const ctx = useContext(AppThemeContext);
  if (!ctx) throw new Error("useAppThemeContext must be used inside AppThemeProvider");
  return ctx;
}
