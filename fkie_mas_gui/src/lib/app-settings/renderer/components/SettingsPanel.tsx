import React from "react";
import { BackupControls, type PanelLogger } from "./BackupControls";
import { SettingsParamList } from "./SettingsParamList";
import type { SettingsWidget } from "./widgets";

export interface SettingsPanelProps {
  widgets?: SettingsWidget[];
  logger: PanelLogger;
  /** "LEFT" or "RIGHT": location of the export/import/reset buttons, anything else hides them */
  buttonLocation: string;
  /** Group for params without `group` */
  defaultGroup?: string;
  /** Namespaces that are not preselected in the reset dialog */
  preserveOnReset?: string[];
}

/** Search bar, backup buttons and the grouped parameter list. */
export function SettingsPanel({
  widgets,
  logger,
  buttonLocation,
  defaultGroup,
  preserveOnReset,
}: SettingsPanelProps): React.JSX.Element {
  const location = buttonLocation === "LEFT" ? "left" : buttonLocation === "RIGHT" ? "right" : undefined;
  return (
    <SettingsParamList
      widgets={widgets}
      defaultGroup={defaultGroup}
      toolbar={location ? <BackupControls logger={logger} preserveOnReset={preserveOnReset} /> : undefined}
      toolbarLocation={location}
    />
  );
}
