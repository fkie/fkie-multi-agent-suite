import { useSnackbar } from "notistack";
import { useContext, useEffect } from "react";

import { SettingsContext } from "@/renderer/context/SettingsContext";
import { useSetting } from "@/renderer/hooks/useSetting";
import { useWindowState } from "@/renderer/hooks/useWindowState";

/** Syncs the transparency setting to the main process and informs about a required restart. */
export default function WindowPrefsSync(): null {
  const ready = useContext(SettingsContext)?.isReady ?? false;
  const [wantFrameless] = useSetting<boolean>("windowFrameless");
  const activeFrame = useWindowState()?.frame;
  const { enqueueSnackbar } = useSnackbar();

  useEffect(() => {
    if (!ready) return;
    window.windowControls?.setFrame(!wantFrameless).catch((error) => {
      console.error("Failed to store window frame preference", error);
    });
  }, [ready, wantFrameless]);

  useEffect(() => {
    if (!ready || activeFrame === undefined || activeFrame === !wantFrameless) return;
    enqueueSnackbar("Restart the application to apply the window frame setting.", {
      variant: "info",
      preventDuplicate: true,
    });
  }, [ready, activeFrame, wantFrameless, enqueueSnackbar]);

  return null;
}
