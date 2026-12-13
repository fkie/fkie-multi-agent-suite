import { useLoggingActions } from "@app-logger/renderer";
import { useSetting } from "@app-settings/renderer";
import { ThemeFolderScan as BaseScan } from "@app-theme/renderer";

export default function ThemeFolderScan(): null {
  const logger = useLoggingActions();
  const [themeFolder] = useSetting<string>("themeFolder");
  return BaseScan({ logger, themeFolder });
}
