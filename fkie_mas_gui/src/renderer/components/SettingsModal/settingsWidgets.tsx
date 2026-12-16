import { claimKeys, createMatrixWidget, MatrixDef, type SettingsWidget, SliderWidget } from "@app-settings/renderer";
import React from "react";

import ThemeSettings from "./ThemeSettings";
import ThemeSettingsFolder from "./ThemeSettingsFolder";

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
    component: SliderWidget,
  },
];
