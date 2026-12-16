import { useAppStateContext, useSetting } from "@app-settings/renderer";
import { AppTheme, AppThemeProvider as BaseProvider } from "@app-theme/renderer";
import React, { useCallback } from "react";
import { BUILTIN_THEMES, MAS_DARK_THEME, MAS_LIGHT_THEME } from "@/renderer/themes/builtinThemes";

export { AppThemeContext, type IAppThemeContext, useAppThemeContext } from "@app-theme/renderer";

/** AppState namespace that stores the user themes (key = theme id). */
export const THEME_NAMESPACE = "themes";

export function AppThemeProvider({ children }: { children: React.ReactNode }): React.ReactElement {
  const { getNamespace, set, remove } = useAppStateContext();
  const [activeThemeId, setActiveThemeId] = useSetting<string>("activeTheme");

  const onSave = useCallback((theme: AppTheme) => set(THEME_NAMESPACE, theme.id, theme), [set]);
  const onRemove = useCallback((id: string) => remove(THEME_NAMESPACE, id), [remove]);

  return (
    <BaseProvider
      builtinThemes={BUILTIN_THEMES}
      autoDark={MAS_DARK_THEME}
      autoLight={MAS_LIGHT_THEME}
      activeThemeId={activeThemeId}
      onActiveThemeIdChange={setActiveThemeId}
      userThemes={getNamespace(THEME_NAMESPACE)}
      onSaveTheme={onSave}
      onRemoveTheme={onRemove}
    >
      {children}
    </BaseProvider>
  );
}

export default AppThemeProvider;
