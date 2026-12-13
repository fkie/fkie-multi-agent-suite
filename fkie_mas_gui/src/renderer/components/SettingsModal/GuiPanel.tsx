import { SettingsPanel, useSetting } from "@app-settings/renderer";
import { useLoggingActions } from "@/renderer/context/LoggingContext";
import { SETTINGS_WIDGETS } from "./settingsWidgets";

const PRESERVE_ON_RESET = ["themes"]; // module constant: stable reference

export default function GuiPanel(): React.JSX.Element {
  const logger = useLoggingActions();
  const [buttonLocation] = useSetting<string>("buttonLocation");
  return (
    <SettingsPanel
      widgets={SETTINGS_WIDGETS}
      logger={logger}
      buttonLocation={buttonLocation}
      preserveOnReset={PRESERVE_ON_RESET}
    />
  );
}
