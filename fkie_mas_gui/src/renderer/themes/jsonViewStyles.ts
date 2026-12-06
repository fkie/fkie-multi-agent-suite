import type { CSSObject } from "@mui/material/styles";
import { AppTheme } from "./cosmicTheme";

/** Single place to adjust the colors of react18-json-view. */
export function jsonViewColors(
  theme: AppTheme
): Record<"property" | "index" | "number" | "string" | "boolean" | "null", string> {
  const h = theme.colors.hues;
  return { property: h.yellow, index: h.blue, number: h.blue, string: h.green, boolean: h.red, null: h.red };
}

/** Styles for react18-json-view (placed inside the CssBaseline body overrides). */
export function buildJsonViewStyles(theme: AppTheme): Record<string, CSSObject> {
  const colors = jsonViewColors(theme);
  const error = theme.colors.error;
  const hoverSelector = ":is(.json-view:hover, .json-view--pair:hover)";

  return {
    ".json-view": { display: "block", color: theme.colors.text, textAlign: "left", fontSize: "0.8em" },
    ".json-view .json-view--property": { color: colors.property },
    ".json-view .json-view--index": { color: colors.index },
    ".json-view .json-view--number": { color: colors.number },
    ".json-view .json-view--string": { color: colors.string },
    ".json-view .json-view--boolean": { color: colors.boolean },
    ".json-view .json-view--null": { color: colors.null },

    ".json-view .jv-indent": { paddingLeft: "1em" },
    ".json-view .jv-chevron": {
      display: "inline-block",
      verticalAlign: "-20%",
      cursor: "pointer",
      opacity: 0.4,
      width: "1em",
      height: "1em",
    },
    ":is(.json-view .jv-chevron:hover, .json-view .jv-size:hover + .jv-chevron)": { opacity: 0.8 },
    ".json-view .jv-size": {
      cursor: "pointer",
      opacity: 0.4,
      fontSize: "0.875em",
      fontStyle: "italic",
      marginLeft: "0.5em",
      verticalAlign: "-5%",
      lineHeight: 1,
    },
    ".json-view :is(.json-view--copy, .json-view--edit), .json-view .json-view--link svg": {
      display: "none",
      width: "1em",
      height: "1em",
      marginLeft: "0.25em",
      cursor: "pointer",
    },
    ".json-view .json-view--input": {
      width: "120px",
      marginLeft: "0.25em",
      borderRadius: "4px",
      border: "1px solid currentColor",
      padding: "0px 4px",
      fontSize: "87.5%",
      lineHeight: 1.25,
      background: "transparent",
    },
    ".json-view .json-view--deleting": {
      outline: `1px solid ${error}`,
      backgroundColor: `toRgba(error, 0.07)`,
      textDecorationLine: "line-through",
    },
    [`${hoverSelector} > :is(.json-view--copy, .json-view--edit), ${hoverSelector} > .json-view--link svg`]: {
      display: "inline-block",
    },
    ".json-view .jv-button": {
      background: "transparent",
      outline: "none",
      border: "none",
      cursor: "pointer",
      color: "inherit",
    },
    ".json-view .cursor-pointer": { cursor: "pointer" },
    ".json-view svg": { verticalAlign: "-10%" },
    ".jv-size-chevron ~ svg": { verticalAlign: "-16%" },
  };
}
