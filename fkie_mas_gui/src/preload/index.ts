// import { electronAPI } from "@electron-toolkit/preload";

import { contextBridge, type IpcRendererEvent, ipcRenderer } from "electron";
import { ConnectConfig } from "ssh2";
import {
  AuCheckingForUpdateCallback,
  AuDownloadProgressCallback,
  AutoUpdateManagerEvents,
  AutoUpdateUnsubscribe,
  AuUpdateAvailableCallback,
  AuUpdateDownloadedCallback,
  AuUpdateErrorCallback,
  CommandExecutorEvents,
  CommandLineEvents,
  DialogManagerEvents,
  EditorCloseCallback,
  EditorManagerEvents,
  FileRangeCallback,
  PublishCloseCallback,
  PublishManagerEvents,
  ServiceCloseCallback,
  ServiceManagerEvents,
  ShutdownManagerEvents,
  StorageChangeEvent,
  StorageEvents,
  StoreName,
  StoreRecord,
  SubscriberCloseCallback,
  SubscriberManagerEvents,
  TAutoUpdateManager,
  TCommandExecutor,
  TCommandLine,
  TDialogManagerApi,
  TEditorConfig,
  TEditorManager,
  TerminalCloseCallback,
  TerminalManagerEvents,
  TerminateCallback,
  TFileRange,
  TLaunchArg,
  TParameterRequest,
  TPublisherConfig,
  TPublishManager,
  TRosInfo,
  TServiceManager,
  TShutdownManager,
  TStorageApi,
  TSubscriberConfig,
  TSubscriberManager,
  TSystemInfo,
  TTerminalManager,
  TWindowControlsApi,
  WindowControlEvents,
} from "../types";
import { TServiceConfig } from "../types/ServiceManager";
import { TTerminalConfig } from "../types/TerminalManager";

// Custom APIs for renderer
// const api = {};

/**
 * Subscribe to an IPC channel and return a function that removes exactly this listener.
 * The wrapper is kept in a closure, so removeListener() gets the same reference as on().
 */
function subscribe<T>(channel: string, callback: (value: T) => void): AutoUpdateUnsubscribe {
  const listener = (_event: IpcRendererEvent, value: T): void => {
    callback(value);
  };
  ipcRenderer.on(channel, listener);
  return (): void => {
    ipcRenderer.removeListener(channel, listener);
  };
}

// Use `contextBridge` APIs to expose Electron APIs to
// renderer only if context isolation is enabled, otherwise
// just add to the DOM global.
if (process.contextIsolated) {
  try {
    // contextBridge.exposeInMainWorld("electron", electronAPI);
    // contextBridge.exposeInMainWorld("api", api);

    // Expose protected methods that allow the renderer process to use
    // the ipcRenderer without exposing the entire object

    contextBridge.exposeInMainWorld("ttydApi", {
      fetchToken: (url: string): Promise<string> => ipcRenderer.invoke("ttyd:fetchToken", url),
    });

    contextBridge.exposeInMainWorld("autoUpdate", {
      checkForUpdate: () => {
        return ipcRenderer.invoke(AutoUpdateManagerEvents.checkForUpdate);
      },
      quitAndInstall: () => {
        return ipcRenderer.invoke(AutoUpdateManagerEvents.quitAndInstall);
      },
      setChannel: (channelType: "prerelease" | "release") => {
        return ipcRenderer.invoke(AutoUpdateManagerEvents.setChannel, channelType);
      },
      isAppImage: () => {
        return ipcRenderer.invoke(AutoUpdateManagerEvents.isAppImage);
      },

      onCheckingForUpdate: (callback: AuCheckingForUpdateCallback): AutoUpdateUnsubscribe =>
        subscribe(AutoUpdateManagerEvents.onCheckingForUpdate, callback),
      onUpdateAvailable: (callback: AuUpdateAvailableCallback): AutoUpdateUnsubscribe =>
        subscribe(AutoUpdateManagerEvents.onUpdateAvailable, callback),
      onUpdateNotAvailable: (callback: AuUpdateAvailableCallback): AutoUpdateUnsubscribe =>
        subscribe(AutoUpdateManagerEvents.onUpdateNotAvailable, callback),
      onDownloadProgress: (callback: AuDownloadProgressCallback): AutoUpdateUnsubscribe =>
        subscribe(AutoUpdateManagerEvents.onDownloadProgress, callback),
      onUpdateDownloaded: (callback: AuUpdateDownloadedCallback): AutoUpdateUnsubscribe =>
        subscribe(AutoUpdateManagerEvents.onUpdateDownloaded, callback),
      onUpdateError: (callback: AuUpdateErrorCallback): AutoUpdateUnsubscribe =>
        subscribe(AutoUpdateManagerEvents.onUpdateError, callback),
    } as TAutoUpdateManager);

    // Register Command Executor
    contextBridge.exposeInMainWorld("commandExecutor", {
      exec: (credential: ConnectConfig, command: string) =>
        ipcRenderer.invoke(CommandExecutorEvents.exec, credential, command),

      execTerminal: (credential: ConnectConfig, title: string, command: string) =>
        ipcRenderer.invoke(CommandExecutorEvents.execTerminal, credential, title, command),
    } as TCommandExecutor);

    // Register Command Line
    contextBridge.exposeInMainWorld("commandLine", {
      getArgument: (name: string) => ipcRenderer.invoke(CommandLineEvents.getArgument, name),
    } as TCommandLine);

    // Register ROS Info
    contextBridge.exposeInMainWorld("rosInfo", {
      getInfo: () => ipcRenderer.invoke("rosInfo:getInfo"),
    } as TRosInfo);

    // Register System Info
    contextBridge.exposeInMainWorld("systemInfo", {
      getInfo: () => ipcRenderer.invoke("systemInfo:getInfo"),
    } as TSystemInfo);

    // register shutdown interface
    contextBridge.exposeInMainWorld("shutdownManager", {
      emitCloseAppRequest: () => ipcRenderer.invoke(ShutdownManagerEvents.emitCloseAppRequest),
      onCloseAppRequest: (callback: TerminateCallback) =>
        ipcRenderer.on(ShutdownManagerEvents.onCloseAppRequest, () => callback()),
      cancelCloseTimeout: () => ipcRenderer.invoke(ShutdownManagerEvents.cancelCloseTimeout),
      quitGui: () => ipcRenderer.invoke(ShutdownManagerEvents.quitGui),
    } as TShutdownManager);

    // register editor interface
    contextBridge.exposeInMainWorld("editorManager", {
      open: (props: TEditorConfig) => {
        return ipcRenderer.invoke(EditorManagerEvents.open, props);
      },
      close: (id: string) => {
        return ipcRenderer.invoke(EditorManagerEvents.close, id);
      },
      changed: (id: string, path: string, changed: boolean) => {
        return ipcRenderer.invoke(EditorManagerEvents.changed, id, path, changed);
      },
      emitFileRange: (
        id: string,
        path: string,
        fileRange: TFileRange,
        launchArgs: TLaunchArg[],
        selectParameter: TParameterRequest
      ) => {
        return ipcRenderer.invoke(EditorManagerEvents.emitFileRange, id, path, fileRange, launchArgs, selectParameter);
      },
      has: (id: string) => {
        return ipcRenderer.invoke(EditorManagerEvents.has, id);
      },
      onFileRange: (callback: FileRangeCallback) =>
        ipcRenderer.on(
          EditorManagerEvents.onFileRange,
          (_event, id, launchFile, fileRange, launchArgs, selectParameter) => {
            callback(id, launchFile, fileRange, launchArgs, selectParameter);
          }
        ),
      onClose: (callback: EditorCloseCallback) =>
        ipcRenderer.on(EditorManagerEvents.onClose, (_event, id) => {
          return callback(id);
        }),
    } as TEditorManager);

    contextBridge.exposeInMainWorld("publishManager", {
      // publisher interface
      start: (props: TPublisherConfig) => {
        return ipcRenderer.invoke(PublishManagerEvents.start, props);
      },
      close: (id: string) => {
        return ipcRenderer.invoke(PublishManagerEvents.close, id);
      },
      has: (id: string) => {
        return ipcRenderer.invoke(PublishManagerEvents.has, id);
      },
      onClose: (callback: PublishCloseCallback) =>
        ipcRenderer.on(PublishManagerEvents.onClose, (_event, id) => {
          return callback(id);
        }),
    } as TPublishManager);

    contextBridge.exposeInMainWorld("subscriberManager", {
      // subscriber interface
      open: (props: TSubscriberConfig) => {
        return ipcRenderer.invoke(SubscriberManagerEvents.open, props);
      },
      close: (id: string) => {
        return ipcRenderer.invoke(SubscriberManagerEvents.close, id);
      },
      has: (id: string) => {
        return ipcRenderer.invoke(SubscriberManagerEvents.has, id);
      },
      onClose: (callback: SubscriberCloseCallback) =>
        ipcRenderer.on(SubscriberManagerEvents.onClose, (_event, id) => {
          return callback(id);
        }),
    } as TSubscriberManager);

    contextBridge.exposeInMainWorld("serviceManager", {
      // service interface
      start: (props: TServiceConfig) => {
        return ipcRenderer.invoke(ServiceManagerEvents.start, props);
      },
      close: (id: string) => {
        return ipcRenderer.invoke(ServiceManagerEvents.close, id);
      },
      has: (id: string) => {
        return ipcRenderer.invoke(ServiceManagerEvents.has, id);
      },
      onClose: (callback: ServiceCloseCallback) =>
        ipcRenderer.on(ServiceManagerEvents.onClose, (_event, id) => {
          return callback(id);
        }),
    } as TServiceManager);

    contextBridge.exposeInMainWorld("terminalManager", {
      // terminal interface
      open: (props: TTerminalConfig) => {
        return ipcRenderer.invoke(TerminalManagerEvents.open, props);
      },
      close: (id: string) => {
        return ipcRenderer.invoke(TerminalManagerEvents.close, id);
      },
      has: (id: string) => {
        return ipcRenderer.invoke(TerminalManagerEvents.has, id);
      },
      onClose: (callback: TerminalCloseCallback) =>
        ipcRenderer.on(TerminalManagerEvents.onClose, (_event, id) => {
          return callback(id);
        }),
    } as TTerminalManager);

    contextBridge.exposeInMainWorld("dialogManager", {
      openFile: (defaultPath: string) => {
        return ipcRenderer.invoke(DialogManagerEvents.openFile, defaultPath);
      },
      openDirectory: (defaultPath: string) => {
        return ipcRenderer.invoke(DialogManagerEvents.openDirectory, defaultPath);
      },
      readTextFile: (filePath: string) => {
        return ipcRenderer.invoke(DialogManagerEvents.readTextFile, filePath);
      },
      listDirectory: (dirPath: string, extension: string) => {
        return ipcRenderer.invoke(DialogManagerEvents.listDirectory, dirPath, extension);
      },
    } satisfies TDialogManagerApi);

    contextBridge.exposeInMainWorld("windowControls", {
      getState: () => ipcRenderer.invoke(WindowControlEvents.getState),
      minimize: () => ipcRenderer.invoke(WindowControlEvents.minimize),
      toggleMaximize: () => ipcRenderer.invoke(WindowControlEvents.toggleMaximize),
      close: () => ipcRenderer.invoke(WindowControlEvents.close),
      setAlwaysOnTop: (flag: boolean) => ipcRenderer.invoke(WindowControlEvents.setAlwaysOnTop, flag),
      setFrame: (flag: boolean) => ipcRenderer.invoke(WindowControlEvents.setFrame, flag),
      onStateChanged: (cb: (state: unknown) => void) => {
        const listener = (_e: unknown, state: unknown): void => cb(state);
        ipcRenderer.on(WindowControlEvents.stateChanged, listener);
        return (): void => {
          ipcRenderer.removeListener(WindowControlEvents.stateChanged, listener);
        };
      },
    } as TWindowControlsApi);
    contextBridge.exposeInMainWorld("storageApi", {
      getAll: (store: StoreName) => ipcRenderer.invoke(StorageEvents.getAll, store),
      putMany: (store: StoreName, records: StoreRecord[], originId: string) =>
        ipcRenderer.invoke(StorageEvents.putMany, store, records, originId),
      deleteMany: (store: StoreName, keys: string[], originId: string) =>
        ipcRenderer.invoke(StorageEvents.deleteMany, store, keys, originId),
      deleteByNamespace: (namespace: string, originId: string) =>
        ipcRenderer.invoke(StorageEvents.deleteByNamespace, namespace, originId),
      clear: (store: StoreName, originId: string) => ipcRenderer.invoke(StorageEvents.clear, store, originId),
      onChanged: (callback: (event: StorageChangeEvent) => void) => subscribe(StorageEvents.onChanged, callback),
    } satisfies TStorageApi);
  } catch (error) {
    console.error(error);
  }
} else {
  // window.electron = electronAPI;
  // window.api = api;
}
