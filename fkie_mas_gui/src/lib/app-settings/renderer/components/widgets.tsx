// renderer/components/widgets.tsx
import React from "react";
import type { ISettingsParam } from "../context/SettingsContext";
import type { SettingsWidgetProps } from "./SettingsFields";
import SettingsMatrix, { MatrixDef } from "./SettingsMatrix";

export interface SettingsWidget {
  id: string;
  claims: (name: string, param: ISettingsParam) => boolean;
  keywords?: string[];
  component: React.ComponentType<SettingsWidgetProps>;
}

export function claimKeys(keys: string[]): SettingsWidget["claims"] {
  const set = new Set(keys);
  return (name) => set.has(name);
}

export function createMatrixWidget(id: string, def: MatrixDef, keywords?: string[]): SettingsWidget {
  const keys = def.rows.flatMap((row) => Object.values(row.cells));
  return {
    id,
    claims: claimKeys(keys),
    keywords,
    component: (props) => <SettingsMatrix def={def} {...props} />,
  };
}

/** First widget that claims the param wins (undefined = standard rendering) */
export function findWidget(widgets: SettingsWidget[], name: string, param: ISettingsParam): SettingsWidget | undefined {
  return widgets.find((widget) => widget.claims(name, param));
}
