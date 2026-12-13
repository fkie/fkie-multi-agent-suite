import { LoggingProvider as BaseLoggingProvider, LoggingLevel } from "@app-logger/renderer";
import React from "react";
import { useSetting } from "@/lib/app-settings/renderer";
import { emitStateError, emitStateInfo, emitStateSuccess, emitStateWarn } from "@/renderer/components/layout/events";

// This text should appear every time a "bug" is found (Things that the user can not control/configure)
export const DEFAULT_BUG_TEXT = "A bug occurred, please consider report it as an issue on our github repository";

// module function: stable reference
function emitStateMessage(level: LoggingLevel, message: string): void {
  switch (level) {
    case LoggingLevel.SUCCESS:
      emitStateSuccess(message);
      break;
    case LoggingLevel.WARN:
      emitStateWarn(message);
      break;
    case LoggingLevel.ERROR:
      emitStateError(message);
      break;
    case LoggingLevel.INFO:
      emitStateInfo(message);
      break;
    default:
      break;
  }
}

export function LoggingProvider({ children }: { children: React.ReactNode }): React.ReactElement {
  const [debugByUri] = useSetting<string[]>("debugByUri");
  const [printToConsole] = useSetting<boolean>("logPrintToConsole");

  return (
    <BaseLoggingProvider
      debugUris={debugByUri}
      printToConsole={Boolean(printToConsole)}
      onStateMessage={emitStateMessage}
    >
      {children}
    </BaseLoggingProvider>
  );
}
