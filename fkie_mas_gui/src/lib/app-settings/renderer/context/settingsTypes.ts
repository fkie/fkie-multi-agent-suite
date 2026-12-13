import type { JSONValue } from "../../shared";

/** Scope of a get/set call inside a callback: undefined = own scope, null = global, string = plugin id */
export type SettingScope = string | null | undefined;

export interface ISettingsParam {
  label?: string;
  default: JSONValue;
  /** "string" | "number" | "numberX" | "slider" | "boolean" | "string[]" | "number[]" | "boolean[]" | "button" | "none" */
  type: string;
  placeholder?: string;
  options?: string | JSONValue[];
  freeSolo?: boolean;
  readOnly?: boolean;
  description?: string;
  group?: string;
  min?: number;
  max?: number;
  /** Step of a "slider" or "number" */
  step?: number;
  /** Additional search terms for the filter (useful for custom widgets) */
  keywords?: string[];
  cb?: (
    get: (attribute: string, scope?: SettingScope) => JSONValue | undefined,
    set: (attribute: string, value: JSONValue, scope?: SettingScope) => void
  ) => void;
  validate?: (value: JSONValue) => JSONValue;
  isValid?: (value: JSONValue) => boolean;
}

export type SettingsDefinitions = Record<string, ISettingsParam>;
export type PluginParams = Record<string, SettingsDefinitions>;
export type SettingListItem = { name: string; param: ISettingsParam };
