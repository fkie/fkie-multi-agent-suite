import { useLoggingActions } from "@app-logger/renderer";
import { ThemeSettings as BaseThemeSettings } from "@app-theme/renderer";
import React from "react";

export default function ThemeSettings(): React.JSX.Element {
  return <BaseThemeSettings logger={useLoggingActions()} />;
}
