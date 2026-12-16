import type { AppWindowOptions } from "@app-window/main";
import type { BrowserWindow } from "electron";
import { windows } from "./windows";

export type TAppWindowOptions = Omit<AppWindowOptions, "startMinimized">;

export function createAppWindow(options: TAppWindowOptions): BrowserWindow {
  return windows.createWindow({ ...options, startMinimized: Boolean(process.env.START_MINIMIZED) });
}
