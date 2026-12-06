import { createContext, useEffect, useMemo, useState } from "react";

import { useAlwaysCurrentRef } from "@/renderer/hooks/useAlwaysCurrentRef";
import { useMonacoContext } from "@/renderer/hooks/useMonacoContext";
import { useRosContext } from "@/renderer/hooks/useRosContext";
import { disposeMonacoRuntime, initMonacoRuntime } from "../monaco/setup";
import { applyMonacoTheme } from "../themes/monacoTheme";
import { useAppThemeContext } from "./AppThemeContext";
import { IMonacoContext } from "./MonacoContext";
import { IRosContext } from "./RosContext";

export interface IMonacoInitContext {
  monacoCtx: IMonacoContext;
  initialized: boolean;
}

export const MonacoInitContext = createContext<IMonacoInitContext | null>(null);

// -------------------- MonacoProvider --------------------
export function MonacoInitProvider({ children }: { children: React.ReactNode }) {
  const monacoCtx = useMonacoContext();
  const rosCtx = useRosContext();
  const { activeTheme } = useAppThemeContext();

  const [initialized, setInitialized] = useState(false);
  const rosCtxRef = useAlwaysCurrentRef<IRosContext>(rosCtx);
  const monacoCtxRef = useAlwaysCurrentRef<IMonacoContext>(monacoCtx);

  useEffect(() => {
    const res = initMonacoRuntime(monacoCtxRef, rosCtxRef);
    setInitialized(res);
  }, [monacoCtx, monacoCtx.monaco, monacoCtxRef, rosCtxRef]);

  useEffect(() => {
    if (!monacoCtx.monaco) return;
    // Define and activate the editor theme for the active AppTheme
    applyMonacoTheme(monacoCtx.monaco, activeTheme);
  }, [monacoCtx.monaco, activeTheme]);

  useEffect(() => {
    return () => {
      console.log("Destroy global monaco disposables");
      // remove all disposables if MonacoInitProvider will be destroyed
      disposeMonacoRuntime();
    };
  }, []);

  // -------------------- Context Value --------------------
  const contextValue: IMonacoInitContext = useMemo(
    () => ({
      monacoCtx,
      initialized,
    }),
    [monacoCtx, initialized]
  );

  return <MonacoInitContext.Provider value={contextValue}>{children}</MonacoInitContext.Provider>;
}
