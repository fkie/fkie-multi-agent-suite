import React, { createContext, useCallback, useContext, useMemo } from "react";
import { usePrefersDark } from "../hooks/usePrefersDark";
import { AppTheme, ThemeValidationError, validateAppTheme } from "../themes/cosmicTheme";

export interface IAppThemeContext {
  /** Built-in themes first, then user themes sorted by name. */
  themes: AppTheme[];
  /** The effective theme (never undefined). */
  activeTheme: AppTheme;
  /** Stored selection. Empty string = automatic (prefers-color-scheme). */
  activeThemeId: string;
  setActiveThemeId: (id: string) => void;
  /** @throws ThemeValidationError if invalid or if the id collides with a built-in theme. */
  addTheme: (theme: AppTheme) => "added" | "replaced" | "unchanged";
  /** @throws ThemeValidationError for built-in themes. */
  removeTheme: (id: string) => void;
  /** Ids that are reserved for built-in themes (rejected on import) */
  builtinThemeIds: ReadonlySet<string>;
  /** Used if a (broken) theme cannot be built */
  fallbackTheme: AppTheme;
}

export interface AppThemeProviderProps {
  children: React.ReactNode;
  /** Must be a stable reference (module constant). */
  builtinThemes: AppTheme[];
  /** Used for "automatic" (prefers-color-scheme) and as fallback */
  autoDark: AppTheme;
  autoLight: AppTheme;
  /** Stored selection, "" = automatic */
  activeThemeId: string;
  onActiveThemeIdChange: (id: string) => void;
  /** Stored user themes (key = theme id), validated here */
  userThemes: Record<string, unknown>;
  onSaveTheme: (theme: AppTheme) => void;
  onRemoveTheme: (id: string) => void;
}

function parseUserThemes(entries: Record<string, unknown>, builtinIds: ReadonlySet<string>): AppTheme[] {
  const result: AppTheme[] = [];
  for (const [key, raw] of Object.entries(entries)) {
    try {
      const theme = validateAppTheme(raw, builtinIds);
      if (theme.id !== key) throw new ThemeValidationError(`theme.id: does not match key '${key}'`);
      // Built-in themes always win over stored ones
      if (builtinIds.has(theme.id)) continue;
      result.push({ ...theme, builtin: false });
    } catch (error) {
      console.warn(`[AppThemeContext] Ignoring invalid theme '${key}':`, error);
    }
  }
  return result.sort((a, b) => a.name.localeCompare(b.name));
}

export const AppThemeContext = createContext<IAppThemeContext | null>(null);

export function AppThemeProvider({
  children,
  builtinThemes,
  autoDark,
  autoLight,
  activeThemeId,
  onActiveThemeIdChange,
  userThemes,
  onSaveTheme,
  onRemoveTheme,
}: AppThemeProviderProps): React.ReactElement {
  const prefersDark = usePrefersDark();
  const builtinIds = useMemo<ReadonlySet<string>>(() => new Set(builtinThemes.map((t) => t.id)), [builtinThemes]);

  // Serialize to get a stable memo key: unrelated state changes must not
  // create new theme objects (this would rebuild the MUI theme).
  const rawJson = JSON.stringify(userThemes ?? {});

  const themes = useMemo<AppTheme[]>(
    () => [...builtinThemes, ...parseUserThemes(JSON.parse(rawJson) as Record<string, unknown>, builtinIds)],
    [builtinThemes, builtinIds, rawJson]
  );

  const activeTheme = useMemo<AppTheme>(() => {
    const selected = activeThemeId ? themes.find((t) => t.id === activeThemeId) : undefined;
    if (selected) return selected;
    // Automatic (or selected theme no longer exists)
    return prefersDark ? autoDark : autoLight;
  }, [themes, activeThemeId, prefersDark, autoDark, autoLight]);

  const addTheme = useCallback(
    (theme: AppTheme): "added" | "replaced" | "unchanged" => {
      const valid = validateAppTheme(theme, builtinIds);
      if (builtinIds.has(valid.id)) {
        throw new ThemeValidationError(`theme.id: '${valid.id}' is reserved for a built-in theme`);
      }
      const candidate: AppTheme = { ...valid, builtin: false };
      const existing = themes.find((t) => t.id === candidate.id);
      // both objects come from validateAppTheme(), so the key order is identical
      if (existing && JSON.stringify(existing) === JSON.stringify(candidate)) return "unchanged";
      onSaveTheme(candidate);
      return existing ? "replaced" : "added";
    },
    [themes, builtinIds, onSaveTheme]
  );

  const removeTheme = useCallback(
    (id: string): void => {
      if (builtinIds.has(id)) throw new ThemeValidationError("Built-in themes cannot be removed");
      if (id === activeThemeId) onActiveThemeIdChange("");
      onRemoveTheme(id);
    },
    [builtinIds, activeThemeId, onActiveThemeIdChange, onRemoveTheme]
  );

  const ctx = useMemo<IAppThemeContext>(
    () => ({
      themes,
      activeTheme,
      activeThemeId,
      setActiveThemeId: onActiveThemeIdChange,
      addTheme,
      removeTheme,
      builtinThemeIds: builtinIds,
      fallbackTheme: autoDark,
    }),
    [themes, activeTheme, activeThemeId, onActiveThemeIdChange, addTheme, removeTheme, builtinIds, autoDark]
  );

  return <AppThemeContext.Provider value={ctx}>{children}</AppThemeContext.Provider>;
}

export function useAppThemeContext(): IAppThemeContext {
  const ctx = useContext(AppThemeContext);
  if (!ctx) throw new Error("useAppThemeContext must be used inside AppThemeProvider");
  return ctx;
}
