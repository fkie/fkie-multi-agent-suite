import {
  TAutoUpdateManager,
  TCommandExecutor,
  TCommandLine,
  TDialogManagerApi,
  TEditorManager,
  TPublishManager,
  TRosInfo,
  TServiceManager,
  TShutdownManager,
  TSubscriberManager,
  TSystemInfo,
  TTerminalManager,
  TWindowControlsApi,
} from "@/types";

declare global {
  interface Window {
    APP_VERSION?: string;
    dialogManager?: TDialogManagerApi;
    editorManager?: TEditorManager;
    publishManager?: TPublishManager;
    serviceManager?: TServiceManager;
    rosInfo?: TRosInfo;
    systemInfo?: TSystemInfo;
    shutdownManager?: TShutdownManager;
    subscriberManager?: TSubscriberManager;
    terminalManager?: TTerminalManager;
    autoUpdate?: TAutoUpdateManager;
    commandExecutor?: TCommandExecutor;
    commandLine?: TCommandLine;
    ttydApi?: { fetchToken: (url: string) => string };
    windowControls?: TWindowControlsApi;
  }
}
