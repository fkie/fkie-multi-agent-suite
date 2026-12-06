import { useEffect, useRef } from "react";
import { useThemeImporter } from "@/renderer/hooks/useThemeImporter";

/** Scans the theme folder once on app start. Renders nothing. */
export default function ThemeFolderScan(): null {
  const { scanFolder } = useThemeImporter();
  const started = useRef(false);

  useEffect(() => {
    if (started.current) return; // guards against the StrictMode double effect
    started.current = true;
    void scanFolder(false);
  }, [scanFolder]);

  return null;
}
