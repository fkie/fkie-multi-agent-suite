import { useSetting } from "@app-settings/renderer";
import { ThemeSettingsFolder as BaseFolder } from "@app-theme/renderer";
import React from "react";
import { useLoggingActions } from "@/renderer/context/LoggingContext";

export default function ThemeSettingsFolder(): React.JSX.Element {
  const logger = useLoggingActions();
  const [folder, setFolder] = useSetting<string>("themeFolder", { debounce: true, debounceMs: 500 });
  return <BaseFolder folder={folder} onFolderChange={setFolder} logger={logger} />;
}
