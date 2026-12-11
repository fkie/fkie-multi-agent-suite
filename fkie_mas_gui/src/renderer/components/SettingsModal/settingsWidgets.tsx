import React from "react";
import { ISettingsParam } from "@/renderer/context/SettingsContext";
import FontSizeWidget from "./FontSizeWidget";
import { SettingsWidgetProps } from "./SettingsFields";
import SettingsMatrix, { MatrixDef } from "./SettingsMatrix";
import ThemeSettings from "./ThemeSettings";
import ThemeSettingsFolder from "./ThemeSettingsFolder";

export interface SettingsWidget {
  id: string;
  /** The widget decides which params it renders */
  claims: (name: string, param: ISettingsParam) => boolean;
  /** Additional search terms; a match shows all params of the widget */
  keywords?: string[];
  component: React.ComponentType<SettingsWidgetProps>;
}

/* ======================== Helpers =========================== */

function claimKeys(keys: string[]): SettingsWidget["claims"] {
  const set = new Set(keys);
  return (name) => set.has(name);
}

/** Widget factory: claimed keys are derived from the matrix cells */
function createMatrixWidget(id: string, def: MatrixDef, keywords?: string[]): SettingsWidget {
  const keys = def.rows.flatMap((row) => Object.values(row.cells));
  return {
    id,
    claims: claimKeys(keys),
    keywords,
    component: (props) => <SettingsMatrix def={def} {...props} />,
  };
}

/* ======================== Widgets =========================== */

const windowBehaviorMatrix: MatrixDef = {
  description: "Where tools are opened and whether they open in a separate window.",
  rowHeader: "Tool",
  columns: [
    { id: "location", label: "Location" },
    { id: "external", label: "External" },
  ],
  rows: [
    { id: "editor", label: "Editor", cells: { location: "editorOpenLocation", external: "editorOpenExternal" } },
    { id: "log", label: "Log", cells: { external: "logOpenExternal" } },
    { id: "screen", label: "Screen", cells: { external: "screenOpenExternal" } },
    {
      id: "publisher",
      label: "Publisher",
      cells: { location: "publisherOpenLocation", external: "publisherOpenExternal" },
    },
    {
      id: "subscriber",
      label: "Subscriber",
      cells: { location: "subscriberOpenLocation", external: "subscriberOpenExternal" },
    },
    { id: "service", label: "Service", cells: { external: "serviceOpenExternal" } },
    { id: "nodeLogger", label: "Node logger", cells: { location: "nodeLoggerOpenLocation" } },
    { id: "nodeParam", label: "Node parameter", cells: { location: "nodeParamOpenLocation" } },
  ],
};

/** The theme components read their state from their own contexts and ignore the props */
function ThemeWidget(): React.JSX.Element {
  return (
    <>
      <ThemeSettings />
      <ThemeSettingsFolder />
    </>
  );
}

/** Order matters: the first widget that claims a param wins */
export const SETTINGS_WIDGETS: SettingsWidget[] = [
  {
    id: "theme",
    claims: claimKeys(["activeTheme", "themeFolder"]),
    keywords: ["theme", "colors", "cosmic", "ron"],
    component: ThemeWidget,
  },
  createMatrixWidget("windowBehavior", windowBehaviorMatrix, ["window", "tab", "popout", "external"]),
  {
    id: "fontSize",
    claims: claimKeys(["fontSize", "fontSizeTerminal"]),
    keywords: ["font", "text", "size"], // optional: extra search terms
    component: FontSizeWidget,
  },
];

/** Returns the widget responsible for a param (undefined = standard rendering) */
export function findWidget(name: string, param: ISettingsParam): SettingsWidget | undefined {
  return SETTINGS_WIDGETS.find((widget) => widget.claims(name, param));
}
