import { TitleBar as BaseTitleBar } from "@app-window/renderer";
import React from "react";
import { useDocumentTitle } from "@/renderer/hooks/useDocumentTitle";
import { getChromeColor } from "@/renderer/themes/buildMuiTheme";
import type { TWindowState } from "@/types";

export default function TitleBar({ state, icon }: { state: TWindowState; icon: string }): React.JSX.Element {
  const title = useDocumentTitle();
  return (
    <BaseTitleBar
      state={state}
      icon={icon}
      title={title}
      getBackground={(theme) => getChromeColor(theme, theme.palette.background.paper)}
    />
  );
}
