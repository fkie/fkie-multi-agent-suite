export const WindowControlEvents = {
  minimize: "window:minimize",
  toggleMaximize: "window:toggle-maximize",
  close: "window:close",
  setAlwaysOnTop: "window:set-always-on-top",
  setFrame: "window:set-frame",
  stateChanged: "window:state-changed",
  getState: "window:get-state",
};

export type TWindowState = {
  frame: boolean;
  maximized: boolean;
  alwaysOnTop: boolean;
};

export type TWindowControlsApi = {
  getState: () => Promise<TWindowState | null>;
  minimize: () => Promise<void>;
  toggleMaximize: () => Promise<void>;
  close: () => Promise<void>;
  setAlwaysOnTop: (flag: boolean) => Promise<void>;
  setFrame: (flag: boolean) => Promise<void>;
  onStateChanged: (cb: (state: TWindowState) => void) => () => void;
};
