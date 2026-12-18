import React from "react";
import { BackupControls, type PanelLogger } from "./BackupControls";
import { SettingsParamList } from "./SettingsParamList";
import type { SettingsWidget } from "./widgets";

export interface SettingsPanelProps {
  widgets?: SettingsWidget[];
  /** Show the parameters of this plugin instead of the global ones */
  pluginId?: string;
  logger: PanelLogger;
  includedGroups?: string[];
  excludedGroups?: string[];
  /** Elements rendered in front of the field of a param (key = param name) */
  prepend?: Record<string, React.ReactNode>;
  /** External filter text. If set, the search bar is hidden. */
  filterParams?: string;
  /** "LEFT" or "RIGHT": location of the export/import/reset buttons, anything else hides them */
  buttonLocation: string;
  /** Group for params without `group` */
  defaultGroup?: string;
  /** Namespaces that are not preselected in the reset dialog */
  preserveOnReset?: string[];
  /** Show a single group as flat list without accordion */
  flatIfSingleGroup?: boolean;
  /** Overrides the displayed group names (key = original group name, value = display label) */
  groupLabels?: Record<string, string>;
}

/** Search bar, backup buttons and the grouped parameter list. */
export function SettingsPanel({
  widgets,
  pluginId,
  logger,
  includedGroups,
  excludedGroups,
  prepend,
  filterParams,
  buttonLocation,
  defaultGroup,
  preserveOnReset,
  flatIfSingleGroup,
  groupLabels,
}: SettingsPanelProps): React.JSX.Element {
  const location = buttonLocation === "LEFT" ? "left" : buttonLocation === "RIGHT" ? "right" : undefined;
  return (
    <SettingsParamList
      widgets={widgets}
      pluginId={pluginId}
      defaultGroup={defaultGroup}
      includedGroups={includedGroups}
      excludedGroups={excludedGroups}
      prepend={prepend}
      filterParams={filterParams}
      flatIfSingleGroup={flatIfSingleGroup}
      groupLabels={groupLabels}
      toolbar={location ? <BackupControls logger={logger} preserveOnReset={preserveOnReset} /> : undefined}
      toolbarLocation={location}
    />
  );
}
