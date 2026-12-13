import { useSetting } from "@app-settings/renderer";
import { ThemeFolderScan as BaseScan } from "@app-theme/renderer";
import { useLoggingActions } from "@/renderer/context/LoggingContext";

export default function ThemeFolderScan(): null {
  const logger = useLoggingActions();
  const [themeFolder] = useSetting<string>("themeFolder");
  return BaseScan({ logger, themeFolder });
}
