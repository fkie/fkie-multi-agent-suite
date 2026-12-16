import { useEffect, useRef } from "react";
import { type ThemeLogger } from "../config";
import { useThemeImporter } from "../hooks/useThemeImporter";

/** Scans the theme folder once on app start. Renders nothing. */
export function ThemeFolderScan({ logger, themeFolder }: { logger: ThemeLogger; themeFolder: string }): null {
  const { scanFolder } = useThemeImporter({ logger, themeFolder });
  const started = useRef(false);

  useEffect(() => {
    if (started.current) return; // guards against the StrictMode double effect
    started.current = true;
    void scanFolder(false);
  }, [scanFolder]);

  return null;
}
