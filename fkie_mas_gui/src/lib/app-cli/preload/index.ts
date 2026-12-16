import { contextBridge, ipcRenderer } from "electron";
import { CommandLineEvents, type TCommandLine } from "../shared";

/** Expose window.commandLine. Call inside the contextIsolated branch. */
export function exposeCommandLine(): void {
  const api = {
    getArgument: (name: string) => ipcRenderer.invoke(CommandLineEvents.getArgument, name),
  } satisfies TCommandLine;

  contextBridge.exposeInMainWorld("commandLine", api);
}
