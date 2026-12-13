import * as MonacoReact from "@monaco-editor/react";
import type { Theme } from "@mui/material/styles";
import { editor } from "monaco-editor";
import { withAlpha } from "@/lib/app-theme/renderer";

/** Single theme name: it is redefined whenever the MUI theme changes. */
export const MONACO_THEME_NAME = "vs-ros";

export function buildMonacoTheme(theme: Theme): editor.IStandaloneThemeData {
  const { palette } = theme;
  const h = palette.hues;
  const n = palette.neutral;
  // Monaco needs plain hex colors: palette values are hex, not CSS variables
  const text = palette.text.primary;
  const bg = palette.background.default;
  return {
    base: palette.mode === "dark" ? "vs-dark" : "vs",
    inherit: true,
    colors: {
      "editor.background": bg,
      "editor.foreground": text,
      "editorGutter.background": bg,
      "editorLineNumber.foreground": n[6],
      "editorLineNumber.activeForeground": text,
      "editor.lineHighlightBackground": withAlpha(text, 0.06),
      "editor.selectionBackground": withAlpha(palette.primary.main, 0.35),
      "editorCursor.foreground": palette.primary.main,
      "editorWidget.background": palette.background.paper,
      "editorWidget.border": n[4],
      "editorSuggestWidget.background": palette.background.paper,
      "editorSuggestWidget.selectedBackground": n[4],
      "scrollbarSlider.background": withAlpha(n[7], 0.4),
    },
    rules: [
      { token: "delimiter.start", foreground: h.green, fontStyle: "bold" },
      { token: "delimiter.end", foreground: h.green, fontStyle: "bold" },
      { token: "tag", foreground: h.green, fontStyle: "bold" },
      { token: "tag.unknown", foreground: h.orange, fontStyle: "bold" },
      { token: "attribute.name", foreground: h.yellow },
      { token: "attribute.value", foreground: h.red },
      { token: "subst.key", foreground: h.green, fontStyle: "bold" },
      { token: "subst.arg", foreground: h.orange, fontStyle: "bold" },
      { token: "comment", foreground: n[7], fontStyle: "italic" },
      { token: "error-token", foreground: palette.error.main, fontStyle: "bold underline" },
    ],
  };
}

export function applyMonacoTheme(monaco: MonacoReact.Monaco, theme: Theme): void {
  monaco.editor.defineTheme(MONACO_THEME_NAME, buildMonacoTheme(theme));
  monaco.editor.setTheme(MONACO_THEME_NAME);
}
