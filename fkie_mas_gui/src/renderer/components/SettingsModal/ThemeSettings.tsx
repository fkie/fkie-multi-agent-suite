import { ThemeSettings as BaseThemeSettings } from "@app-theme/renderer";
import React from "react";
import { useLoggingActions } from "@/renderer/context/LoggingContext";

export default function ThemeSettings(): React.JSX.Element {
  return <BaseThemeSettings logger={useLoggingActions()} />;
}
